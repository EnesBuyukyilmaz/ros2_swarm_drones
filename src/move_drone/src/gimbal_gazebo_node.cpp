#include <rclcpp/rclcpp.hpp>
#include <px4_msgs/msg/vehicle_attitude.hpp>
#include <px4_msgs/msg/gimbal_device_attitude_status.hpp>
#include <std_msgs/msg/float64.hpp>

#include <cmath>

using namespace std::chrono_literals;
using VehicleAttitude            = px4_msgs::msg::VehicleAttitude;
using GimbalDeviceAttitudeStatus = px4_msgs::msg::GimbalDeviceAttitudeStatus;
using Float64                    = std_msgs::msg::Float64;

// ------------------------------------------------------------------ //
//  Yardımcılar
// ------------------------------------------------------------------ //

struct Euler { float roll, pitch, yaw; };

// PX4 VehicleAttitude q=[w,x,y,z] NED → Euler (rad)
static Euler quatToEuler(float w, float x, float y, float z)
{
    Euler e{};
    e.roll  = std::atan2(2.f*(w*x + y*z), 1.f - 2.f*(x*x + y*y));
    float sinp = 2.f*(w*y - z*x);
    e.pitch = (std::abs(sinp) >= 1.f)
              ? std::copysign(static_cast<float>(M_PI_2), sinp)
              : std::asin(sinp);
    e.yaw   = std::atan2(2.f*(w*z + x*y), 1.f - 2.f*(y*y + z*z));
    return e;
}

static float wrapToPi(float a)
{
    return std::fmod(a + M_PI, 2.f * M_PI) - M_PI;
}

static float limitStep(float target, float prev, float maxStep)
{
    float delta = target - prev;
    if      (delta >  maxStep) return prev + maxStep;
    else if (delta < -maxStep) return prev - maxStep;
    return target;
}

// ------------------------------------------------------------------ //
//  Node
// ------------------------------------------------------------------ //

class GimbalGazeboNode : public rclcpp::Node
{
public:
    GimbalGazeboNode() : Node("gimbal_gazebo_node")
    {
        // ---------- parametreler ----------
        this->declare_parameter("vehicle_attitude_topic", "/uav_1/fmu/out/vehicle_attitude");
        this->declare_parameter("gimbal_status_topic",    "/uav_1/fmu/out/gimbal_device_attitude_status");
        this->declare_parameter("roll_cmd_topic",  "/model/x500_gimbal_0/command/gimbal_roll");
        this->declare_parameter("pitch_cmd_topic", "/model/x500_gimbal_0/command/gimbal_pitch");
        this->declare_parameter("yaw_cmd_topic",   "/model/x500_gimbal_0/command/gimbal_yaw");

        // Kameranın hedef pitch açısı (nadiral = -90°)
        this->declare_parameter("target_pitch_deg",  -90.0);
        // Sabit yaw komutu (0 = drone ile aynı yön)
        this->declare_parameter("fixed_yaw_deg",       0.0);

        this->declare_parameter("lpf_alpha",           0.15); // düşük geçiren filtre
        this->declare_parameter("deadband_deg",         0.5); // bu kadar küçük açıları yoksay
        this->declare_parameter("max_cmd_step_deg",     5.0); // adım başı max değişim
        this->declare_parameter("control_hz",          15.0);
        this->declare_parameter("publish_yaw",         false);

        const auto att_topic   = this->get_parameter("vehicle_attitude_topic").as_string();
        const auto roll_topic  = this->get_parameter("roll_cmd_topic").as_string();
        const auto pitch_topic = this->get_parameter("pitch_cmd_topic").as_string();
        const auto yaw_topic   = this->get_parameter("yaw_cmd_topic").as_string();

        target_pitch_rad_ = static_cast<float>(
            this->get_parameter("target_pitch_deg").as_double() * M_PI / 180.0);
        fixed_yaw_rad_    = static_cast<float>(
            this->get_parameter("fixed_yaw_deg").as_double() * M_PI / 180.0);
        lpf_alpha_        = static_cast<float>(this->get_parameter("lpf_alpha").as_double());
        deadband_rad_     = static_cast<float>(
            this->get_parameter("deadband_deg").as_double() * M_PI / 180.0);
        max_step_rad_     = static_cast<float>(
            this->get_parameter("max_cmd_step_deg").as_double() * M_PI / 180.0);
        control_hz_       = this->get_parameter("control_hz").as_double();
        publish_yaw_      = this->get_parameter("publish_yaw").as_bool();

        // ---------- PX4 QoS ----------
        auto px4_qos = rclcpp::QoS(rclcpp::KeepLast(1))
            .reliability(rclcpp::ReliabilityPolicy::BestEffort)
            .durability(rclcpp::DurabilityPolicy::TransientLocal);

        // ---------- publisher'lar ----------
        roll_pub_  = this->create_publisher<Float64>(roll_topic,  10);
        pitch_pub_ = this->create_publisher<Float64>(pitch_topic, 10);
        yaw_pub_   = this->create_publisher<Float64>(yaw_topic,   10);

        // ---------- subscriber'lar ----------
        att_sub_ = this->create_subscription<VehicleAttitude>(
            att_topic, px4_qos,
            [this](const VehicleAttitude::SharedPtr msg) {
                attitudeCallback(msg);
            });

        status_sub_ = this->create_subscription<GimbalDeviceAttitudeStatus>(
            this->get_parameter("gimbal_status_topic").as_string(), px4_qos,
            [this](const GimbalDeviceAttitudeStatus::SharedPtr msg) {
                statusCallback(msg);
            });

        // ---------- kontrol döngüsü ----------
        const auto period = std::chrono::duration<double>(1.0 / control_hz_);
        cmd_timer_ = this->create_wall_timer(
            std::chrono::duration_cast<std::chrono::nanoseconds>(period),
            [this]() { controlLoop(); });

        RCLCPP_INFO(get_logger(), "=== Gimbal Gazebo Node ===");
        RCLCPP_INFO(get_logger(), "Attitude  : %s", att_topic.c_str());
        RCLCPP_INFO(get_logger(), "Roll  cmd : %s", roll_topic.c_str());
        RCLCPP_INFO(get_logger(), "Pitch cmd : %s", pitch_topic.c_str());
        RCLCPP_INFO(get_logger(), "Yaw   cmd : %s", yaw_topic.c_str());
        RCLCPP_INFO(get_logger(), "Hedef pitch: %.1f°", target_pitch_rad_ * 180.f / M_PI);
    }

private:
    // ---------------------------------------------------------------- //
    //  Callback: araç tutumu → LPF ile filtrele
    // ---------------------------------------------------------------- //
    void attitudeCallback(const VehicleAttitude::SharedPtr msg)
    {
        auto e = quatToEuler(msg->q[0], msg->q[1], msg->q[2], msg->q[3]);

        if (!att_valid_) {
            filtered_roll_  = e.roll;
            filtered_pitch_ = e.pitch;
            att_valid_ = true;
            return;
        }

        // Düşük geçiren filtre — Euler üzerinde (gimbal lock yok, pitch≠±90° için)
        filtered_roll_  = lpf_alpha_ * e.roll  + (1.f - lpf_alpha_) * filtered_roll_;
        filtered_pitch_ = lpf_alpha_ * e.pitch + (1.f - lpf_alpha_) * filtered_pitch_;
    }

    // ---------------------------------------------------------------- //
    //  Callback: gimbal geri bildirimi (log)
    // ---------------------------------------------------------------- //
    void statusCallback(const GimbalDeviceAttitudeStatus::SharedPtr msg)
    {
        auto e = quatToEuler(msg->q[0], msg->q[1], msg->q[2], msg->q[3]);
        constexpr float R2D = 180.f / M_PI;
        RCLCPP_INFO_THROTTLE(get_logger(), *get_clock(), 2000,
            "[Gimbal Feedback] Roll:%.1f°  Pitch:%.1f°  Yaw:%.1f°",
            e.roll*R2D, e.pitch*R2D, e.yaw*R2D);
    }

    // ---------------------------------------------------------------- //
    //  Kontrol döngüsü (15 Hz)
    //
    //  Strateji — Euler bazlı, gimbal lock yok:
    //
    //  Araç NED frame'de roll ve pitch yapıyor.
    //  Kameranın yere dik kalması için:
    //    roll_cmd  = -drone_roll           (drone sağa yatarsa gimbal sola)
    //    pitch_cmd = target_pitch - drone_pitch  (nadiral + pitch kompanzasyonu)
    //    yaw_cmd   = sabit (0 veya istenilen değer)
    //
    //  Bu yaklaşım Python scriptiyle aynı mantık — sadece C++ ve SLERP yerine
    //  Euler LPF kullanılıyor. Gimbal lock riski yok çünkü sadece araç
    //  roll/pitch'i işleniyor (bunlar nadiren ±90°'ye ulaşır).
    // ---------------------------------------------------------------- //
    void controlLoop()
    {
        if (!att_valid_) {
            RCLCPP_WARN_THROTTLE(get_logger(), *get_clock(), 3000,
                "Araç tutumu henüz alınamadı, bekleniyor...");
            return;
        }

        // --- Deadband: çok küçük açıları sıfırla ---
        float roll_in  = (std::abs(filtered_roll_)  < deadband_rad_) ? 0.f : filtered_roll_;
        float pitch_in = (std::abs(filtered_pitch_) < deadband_rad_) ? 0.f : filtered_pitch_;

        // --- Hedef komut ---
        //   roll_cmd  = -drone_roll
        //   pitch_cmd = target_pitch + (-drone_pitch)
        float target_roll  = wrapToPi(-roll_in);
        float target_pitch = wrapToPi(target_pitch_rad_ - pitch_in);

        // --- Adım limiti: ani sıçramaları önle ---
        float roll_cmd  = limitStep(target_roll,  last_roll_cmd_,  max_step_rad_);
        float pitch_cmd = limitStep(target_pitch, last_pitch_cmd_, max_step_rad_);

        last_roll_cmd_  = roll_cmd;
        last_pitch_cmd_ = pitch_cmd;

        // --- Yayınla ---
        Float64 roll_msg, pitch_msg, yaw_msg;
        roll_msg.data  = static_cast<double>(roll_cmd);
        pitch_msg.data = static_cast<double>(pitch_cmd);
        yaw_msg.data   = static_cast<double>(fixed_yaw_rad_);

        roll_pub_->publish(roll_msg);
        pitch_pub_->publish(pitch_msg);
        if (publish_yaw_) yaw_pub_->publish(yaw_msg);

        // --- Log (saniyede 1 kez) ---
        constexpr float R2D = 180.f / M_PI;
        RCLCPP_INFO_THROTTLE(get_logger(), *get_clock(), 1000,
            "[Araç] Roll:%.1f° Pitch:%.1f° | "
            "[Gimbal Cmd] Roll:%.1f° Pitch:%.1f°",
            filtered_roll_*R2D, filtered_pitch_*R2D,
            roll_cmd*R2D,       pitch_cmd*R2D);
    }

    // ---------------------------------------------------------------- //
    //  Üyeler
    // ---------------------------------------------------------------- //
    rclcpp::Publisher<Float64>::SharedPtr                       roll_pub_;
    rclcpp::Publisher<Float64>::SharedPtr                       pitch_pub_;
    rclcpp::Publisher<Float64>::SharedPtr                       yaw_pub_;
    rclcpp::Subscription<VehicleAttitude>::SharedPtr            att_sub_;
    rclcpp::Subscription<GimbalDeviceAttitudeStatus>::SharedPtr status_sub_;
    rclcpp::TimerBase::SharedPtr                                cmd_timer_;

    // Filtrelenmiş araç açıları
    float filtered_roll_  = 0.f;
    float filtered_pitch_ = 0.f;
    bool  att_valid_      = false;

    // Son gönderilen komutlar (step limiti için)
    float last_roll_cmd_  = 0.f;
    float last_pitch_cmd_ = 0.f;

    // Parametreler
    float  target_pitch_rad_ = -static_cast<float>(M_PI_2); // -90°
    float  fixed_yaw_rad_    = 0.f;
    float  lpf_alpha_        = 0.15f;
    float  deadband_rad_     = 0.0087f;  // ~0.5°
    float  max_step_rad_     = 0.0873f;  // ~5°
    double control_hz_       = 15.0;
    bool   publish_yaw_      = false;
};

// ------------------------------------------------------------------ //
//  main
// ------------------------------------------------------------------ //
int main(int argc, char * argv[])
{
    rclcpp::init(argc, argv);
    rclcpp::spin(std::make_shared<GimbalGazeboNode>());
    rclcpp::shutdown();
    return 0;
}