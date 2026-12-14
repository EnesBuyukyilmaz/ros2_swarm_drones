#include <rclcpp/rclcpp.hpp>
#include <px4_msgs/msg/gimbal_manager_set_attitude.hpp>
#include <px4_msgs/msg/gimbal_device_attitude_status.hpp>
#include <px4_msgs/msg/gimbal_manager_status.hpp>

#include <cmath>
#include <array>

using namespace std::chrono_literals;
using GimbalManagerSetAttitude  = px4_msgs::msg::GimbalManagerSetAttitude;
using GimbalDeviceAttitudeStatus = px4_msgs::msg::GimbalDeviceAttitudeStatus;
using GimbalManagerStatus       = px4_msgs::msg::GimbalManagerStatus;

// ------------------------------------------------------------------ //
//  Yardımcı fonksiyonlar
// ------------------------------------------------------------------ //

std::array<float, 4> eulerToQuaternion(float roll, float pitch, float yaw)
{
    float cr = std::cos(roll  / 2.f);
    float sr = std::sin(roll  / 2.f);
    float cp = std::cos(pitch / 2.f);
    float sp = std::sin(pitch / 2.f);
    float cy = std::cos(yaw   / 2.f);
    float sy = std::sin(yaw   / 2.f);

    float w = cr * cp * cy + sr * sp * sy;
    float x = sr * cp * cy - cr * sp * sy;
    float y = cr * sp * cy + sr * cp * sy;
    float z = cr * cp * sy - sr * sp * cy;

    return {w, x, y, z};
}

struct EulerAngles { float roll, pitch, yaw; };

EulerAngles quaternionToEuler(float w, float x, float y, float z)
{
    EulerAngles e{};

    float sinr_cosp = 2.f * (w * x + y * z);
    float cosr_cosp = 1.f - 2.f * (x * x + y * y);
    e.roll = std::atan2(sinr_cosp, cosr_cosp);

    float sinp = 2.f * (w * y - z * x);
    e.pitch = (std::abs(sinp) >= 1.f)
              ? std::copysign(M_PI_2, sinp)
              : std::asin(sinp);

    float siny_cosp = 2.f * (w * z + x * y);
    float cosy_cosp = 1.f - 2.f * (y * y + z * z);
    e.yaw = std::atan2(siny_cosp, cosy_cosp);

    return e;
}

// ------------------------------------------------------------------ //
//  Node
// ------------------------------------------------------------------ //

class GimbalControlNode : public rclcpp::Node
{
public:
    // Gimbal Manager Flags
    static constexpr uint32_t FLAG_RETRACT            = 1u << 0;
    static constexpr uint32_t FLAG_NEUTRAL             = 1u << 1;
    static constexpr uint32_t FLAG_ROLL_LOCK           = 1u << 2;
    static constexpr uint32_t FLAG_PITCH_LOCK          = 1u << 3;
    static constexpr uint32_t FLAG_YAW_LOCK            = 1u << 4;
    static constexpr uint32_t FLAG_YAW_IN_VEHICLE_FRAME = 1u << 5;

    GimbalControlNode() : Node("gimbal_control_node")
    {
        // PX4 QoS profili
        auto qos = rclcpp::QoS(rclcpp::KeepLast(1))
                       .reliability(rclcpp::ReliabilityPolicy::BestEffort)
                       .durability(rclcpp::DurabilityPolicy::TransientLocal);

        // Publisher: gimbal komut gönder
        gimbal_cmd_pub_ = this->create_publisher<GimbalManagerSetAttitude>(
            "/uav_1/fmu/in/gimbal_manager_set_attitude", 10);

        // Subscriber: gimbal açısını oku
        gimbal_status_sub_ = this->create_subscription<GimbalDeviceAttitudeStatus>(
            "/uav_1/fmu/out/gimbal_device_attitude_status", qos,
            [this](const GimbalDeviceAttitudeStatus::SharedPtr msg) {
                gimbalAttitudeCallback(msg);
            });

        // Subscriber: gimbal manager durumu
        gimbal_manager_sub_ = this->create_subscription<GimbalManagerStatus>(
            "/uav_1/fmu/out/gimbal_manager_status", qos,
            [this](const GimbalManagerStatus::SharedPtr msg) {
                gimbalManagerCallback(msg);
            });

        // 10 Hz komut gönderme
        cmd_timer_ = this->create_wall_timer(100ms,
            [this]() { sendGimbalCommand(); });

        // Demo: her 5 saniyede farklı açı
        demo_timer_ = this->create_wall_timer(5000ms,
            [this]() { demoSequence(); });

        // Başlangıç hedefi: 30° aşağı
        target_pitch_deg_ = -90.f;

        RCLCPP_INFO(get_logger(), "Gimbal kontrol node başlatıldı");
        RCLCPP_INFO(get_logger(), "Komut : /fmu/in/gimbal_manager_set_attitude");
        RCLCPP_INFO(get_logger(), "Durum : /fmu/out/gimbal_device_attitude_status");
    }

    // ---------------------------------------------------------------- //
    //  Public API
    // ---------------------------------------------------------------- //

    void setGimbalAngle(float roll_deg, float pitch_deg, float yaw_deg)
    {
        target_roll_deg_  = roll_deg;
        target_pitch_deg_ = pitch_deg;
        target_yaw_deg_   = yaw_deg;

        RCLCPP_INFO(get_logger(),
            "Yeni hedef → Roll: %.1f°  Pitch: %.1f°  Yaw: %.1f°",
            roll_deg, pitch_deg, yaw_deg);
    }

    void lookDown()    { setGimbalAngle(0.f, -90.f,  0.f); }
    void lookForward() { setGimbalAngle(0.f,   0.f,  0.f); }

    void setNeutral()
    {
        target_roll_deg_ = target_pitch_deg_ = target_yaw_deg_ = 0.f;

        GimbalManagerSetAttitude msg{};
        msg.timestamp        = now().nanoseconds() / 1000ULL;
        msg.gimbal_device_id = 0;
        msg.q                = {1.f, 0.f, 0.f, 0.f};
        msg.angular_velocity_x = std::numeric_limits<float>::quiet_NaN();
        msg.angular_velocity_y = std::numeric_limits<float>::quiet_NaN();
        msg.angular_velocity_z = std::numeric_limits<float>::quiet_NaN();
        msg.flags            = FLAG_NEUTRAL;
        gimbal_cmd_pub_->publish(msg);

        RCLCPP_INFO(get_logger(), "Gimbal nötr pozisyona alındı");
    }

private:
    // ---------------------------------------------------------------- //
    //  Callback'ler
    // ---------------------------------------------------------------- //

    void gimbalAttitudeCallback(const GimbalDeviceAttitudeStatus::SharedPtr msg)
    {
        auto e = quaternionToEuler(msg->q[0], msg->q[1], msg->q[2], msg->q[3]);

        current_roll_deg_  = e.roll  * (180.f / M_PI);
        current_pitch_deg_ = e.pitch * (180.f / M_PI);
        current_yaw_deg_   = e.yaw   * (180.f / M_PI);

        // Saniyede 1 kez logla
        RCLCPP_INFO_THROTTLE(get_logger(), *get_clock(), 1000,
            "Gimbal durumu → Roll: %.1f°  Pitch: %.1f°  Yaw: %.1f°",
            current_roll_deg_, current_pitch_deg_, current_yaw_deg_);
    }

    void gimbalManagerCallback(const GimbalManagerStatus::SharedPtr msg)
    {
        RCLCPP_INFO_THROTTLE(get_logger(), *get_clock(), 5000,
            "Gimbal Manager → Device ID: %d", msg->gimbal_device_id);
    }

    // ---------------------------------------------------------------- //
    //  Komut gönderme (10 Hz)
    // ---------------------------------------------------------------- //

    void sendGimbalCommand()
    {
        auto q = eulerToQuaternion(
            target_roll_deg_  * (M_PI / 180.f),
            target_pitch_deg_ * (M_PI / 180.f),
            target_yaw_deg_   * (M_PI / 180.f));

        GimbalManagerSetAttitude msg{};
        msg.timestamp        = now().nanoseconds() / 1000ULL;
        msg.gimbal_device_id = 1;  // 0 = tüm gimballar
        msg.q                = {q[0], q[1], q[2], q[3]};
        msg.angular_velocity_x = std::numeric_limits<float>::quiet_NaN();
        msg.angular_velocity_y = std::numeric_limits<float>::quiet_NaN();
        msg.angular_velocity_z = std::numeric_limits<float>::quiet_NaN();
        msg.flags = 28;

        gimbal_cmd_pub_->publish(msg);
    }

    // ---------------------------------------------------------------- //
    //  Demo sekansı
    // ---------------------------------------------------------------- //

    void demoSequence()
    {
        struct Step { float roll, pitch, yaw; const char* label; };
        static const Step steps[] = {
            // {  0.f,    0.f,   0.f, "Öne bak"              },
            // {  0.f,  -30.f,   0.f, "30° aşağı"            },
            // {  0.f,  -60.f,   0.f, "60° aşağı"            },
            {  0.f,  -90.f,   0.f, "Tam aşağı (nadiral)"  },
            // {  0.f,  -45.f,  45.f, "Sağa 45°, aşağı 45°" },
            // {  0.f,  -45.f, -45.f, "Sola 45°, aşağı 45°" },
            // {  0.f,    0.f,   0.f, "Öne bak (başa dön)"   },
        };
        static constexpr int N = sizeof(steps) / sizeof(steps[0]);

        const auto& s = steps[demo_step_ % N];
        RCLCPP_INFO(get_logger(), "Demo adım %d: %s", demo_step_, s.label);
        setGimbalAngle(s.roll, s.pitch, s.yaw);
        ++demo_step_;
    }

    // ---------------------------------------------------------------- //
    //  Üyeler
    // ---------------------------------------------------------------- //

    rclcpp::Publisher<GimbalManagerSetAttitude>::SharedPtr    gimbal_cmd_pub_;
    rclcpp::Subscription<GimbalDeviceAttitudeStatus>::SharedPtr gimbal_status_sub_;
    rclcpp::Subscription<GimbalManagerStatus>::SharedPtr      gimbal_manager_sub_;
    rclcpp::TimerBase::SharedPtr cmd_timer_;
    rclcpp::TimerBase::SharedPtr demo_timer_;

    float target_roll_deg_  = 0.f;
    float target_pitch_deg_ = 0.f;
    float target_yaw_deg_   = 0.f;

    float current_roll_deg_  = 0.f;
    float current_pitch_deg_ = 0.f;
    float current_yaw_deg_   = 0.f;

    int demo_step_ = 0;
};

// ------------------------------------------------------------------ //
//  main
// ------------------------------------------------------------------ //

int main(int argc, char * argv[])
{
    rclcpp::init(argc, argv);
    rclcpp::spin(std::make_shared<GimbalControlNode>());
    rclcpp::shutdown();
    return 0;
}