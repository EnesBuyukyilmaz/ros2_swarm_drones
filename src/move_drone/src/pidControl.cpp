
#include <iostream>
#include <memory>
#include <cmath>

#include <rclcpp/rclcpp.hpp>

#include <px4_msgs/msg/offboard_control_mode.hpp>
#include <px4_msgs/msg/vehicle_command.hpp>
#include <px4_msgs/msg/trajectory_setpoint.hpp>
#include <px4_msgs/msg/vehicle_attitude_setpoint.hpp>
#include <px4_msgs/msg/vehicle_local_position.hpp>

#include <nav_msgs/msg/odometry.hpp>

#include <apriltag_msgs/msg/april_tag_detection_array.hpp>
#include <chrono>

#include <std_msgs/msg/bool.hpp>

#include "tf2_ros/transform_listener.h"
#include "tf2_ros/buffer.h"
#include "tf2/LinearMath/Quaternion.h"
#include "tf2/LinearMath/Matrix3x3.h"
#include "geometry_msgs/msg/transform_stamped.hpp"

#include <algorithm>

using namespace std::chrono_literals;

// -----------------------------------------------------------------------
// Tip tanımları
// -----------------------------------------------------------------------

enum SetpointState { POSITION, VELOCITY };

// İniş durum makinesi
enum LandingState {
    TRACKING,       // normal takip
    PRE_LAND,       // hata < eşik, 1 saniye sayıyor
    DESCENDING,     // yatay takibe devam ederken sabit hızla alçalıyor
    LANDING,        // 15 cm'e inince LAND komutu gönderildi
    DISARMED        // disarm komutu gönderildi
};

struct Position {
    double x, y, z;
    double position[3];
};

struct VehicleLocalPosition {
    Position position;
    double heading;
    double vx = 0.0, vy = 0.0, vz = 0.0;  // PX4 yerel hız (world NED, m/s)
};

// UGV (yer aracı) hız bilgisi — /a200_0000/odom mesajından doldurulur
struct UgvOdom {
    double linear_x = 0.0, linear_y = 0.0, linear_z = 0.0;     // doğrusal hız (m/s)
    double angular_x = 0.0, angular_y = 0.0, angular_z = 0.0;  // açısal hız (rad/s)
};

double look_ahead_distance = 0.5;
double targetDistance      = 0.5;

tf2::Vector3 convertEnuToNedPosition(double enu_x, double enu_y, double enu_z) {
    return tf2::Vector3(enu_y, enu_x, -enu_z);
}

tf2::Vector3 convertNedToEnuPosition(double ned_x, double ned_y, double ned_z) {
    return tf2::Vector3(ned_y, ned_x, -ned_z);
}

tf2::Vector3 findNewGoal(Position base) {
    tf2::Vector3 directionVector(base.x, base.y, base.z);
    if (directionVector.length() > 1.0) {
        directionVector = (-directionVector.normalize());
    } else {
        directionVector = -directionVector;
    }
    return directionVector;
}

class PIDControl : public rclcpp::Node {
public:
    PIDControl() : Node("pid_control") {
        rmw_qos_profile_t qos_profile = rmw_qos_profile_sensor_data;
        auto qos = rclcpp::QoS(
            rclcpp::QoSInitialization(qos_profile.history, 5), qos_profile);

        positionSetpointPublisher = this->create_publisher<px4_msgs::msg::TrajectorySetpoint>(
            "/uav_1/fmu/in/trajectory_setpoint", 10);
        offboardVelocityModePublisher = this->create_publisher<std_msgs::msg::Bool>(
            "/offboardVelocity", 10);

        // VehicleCommand publisher — iniş ve disarm için
        vehicleCommandPublisher = this->create_publisher<px4_msgs::msg::VehicleCommand>(
            "/uav_1/fmu/in/vehicle_command", 10);

        // ---------- parametreler ----------
        this->declare_parameter("k_p",                  0.5);
        this->declare_parameter("k_i",                  0.5);
        this->declare_parameter("k_d",                  0.0);
        this->declare_parameter("k_aw",                 1.0);
        this->declare_parameter("integral_limit",       5.0);
        this->declare_parameter("target_distance",      0.50);
        this->declare_parameter("max_velocity",         2.0);
        this->declare_parameter("max_setpoint_step",    2.0);
        this->declare_parameter("look_ahead_distance",  0.50);

        // İniş parametreleri
        this->declare_parameter("land_error_threshold", 0.4);   // metre — bu altında iniş sayacı başlar
        this->declare_parameter("land_hold_time",       1.0);   // saniye — eşiğin altında kalma süresi
        this->declare_parameter("land_final_height",    0.15);  // metre — bu yüksekliğe inince LAND gönderilir
        this->declare_parameter("land_descend_speed",   0.3);   // m/s — alçalma fazı dikey hızı (NED +z)

        getParamatersChange();

        localPositionSubcriber = this->create_subscription<px4_msgs::msg::VehicleLocalPosition>(
            "/uav_1/fmu/out/vehicle_local_position_v1", qos,
            std::bind(&PIDControl::getvehicleLocalPosition, this, std::placeholders::_1));

        apriltagDetectionsSubscriber = this->create_subscription<
            apriltag_msgs::msg::AprilTagDetectionArray>(
            "/x500/detections", qos,
            std::bind(&PIDControl::getDetectionsArray, this, std::placeholders::_1));

        // UGV (yer aracı) odometri aboneliği
        ugvOdomSubscriber = this->create_subscription<nav_msgs::msg::Odometry>(
            "/a200_0000/odom", 10,
            std::bind(&PIDControl::getUgvOdom, this, std::placeholders::_1));

        tf_buffer_   = std::make_unique<tf2_ros::Buffer>(this->get_clock());
        tf_listener_ = std::make_shared<tf2_ros::TransformListener>(*tf_buffer_);

        timer_  = this->create_wall_timer(50ms, std::bind(&PIDControl::calculateError, this));
        timer_2 = this->create_wall_timer(1s,   std::bind(&PIDControl::getParamatersChange, this));

        lastTime = this->get_clock()->now();
    }

    // -----------------------------------------------------------------------
    // Parametre okuma
    // -----------------------------------------------------------------------
    void getParamatersChange() {
        double new_ki = this->get_parameter("k_i").get_parameter_value().get<double>();

        if (std::abs(new_ki - k_i) > 1e-9) {
            vel_integralAccum = 0.0;
            pos_integralAccum = 0.0;
            RCLCPP_INFO(get_logger(),
                "k_i değişti (%.3f → %.3f), integral sıfırlandı", k_i, new_ki);
        }

        k_p                 = this->get_parameter("k_p").get_parameter_value().get<double>();
        k_i                 = new_ki;
        k_d                 = this->get_parameter("k_d").get_parameter_value().get<double>();
        k_aw                = this->get_parameter("k_aw").get_parameter_value().get<double>();
        integralLimit       = this->get_parameter("integral_limit").get_parameter_value().get<double>();
        targetDistance      = this->get_parameter("target_distance").get_parameter_value().get<double>();
        maxVelocity         = this->get_parameter("max_velocity").get_parameter_value().get<double>();
        maxSetpointStep     = this->get_parameter("max_setpoint_step").get_parameter_value().get<double>();
        look_ahead_distance = this->get_parameter("look_ahead_distance").get_parameter_value().get<double>();
        landErrorThreshold  = this->get_parameter("land_error_threshold").get_parameter_value().get<double>();
        landHoldTime        = this->get_parameter("land_hold_time").get_parameter_value().get<double>();
        landFinalHeight     = this->get_parameter("land_final_height").get_parameter_value().get<double>();
        landDescendSpeed    = this->get_parameter("land_descend_speed").get_parameter_value().get<double>();
    }

    // -----------------------------------------------------------------------
    // İniş durum makinesi
    //
    //  TRACKING   → hata < eşik   → PRE_LAND   (sayaç başlar)
    //  PRE_LAND   → hata >= eşik  → TRACKING   (sayaç sıfırlanır)
    //  PRE_LAND   → 1 sn doldu    → DESCENDING (yatay takip + sabit hızla alçalma başlar)
    //  DESCENDING → 15 cm'e indi  → LANDING    (MAV_CMD_NAV_LAND gönderilir)
    //  LANDING    → ~3 sn sonra   → DISARMED   (MAV_CMD_COMPONENT_ARM_DISARM gönderilir)
    // -----------------------------------------------------------------------
    void updateLandingStateMachine(double current_error)
    {
        if (landingState == DISARMED) return;

        auto now = this->get_clock()->now();

        switch (landingState) {

        case TRACKING:
            if (current_error < landErrorThreshold) {
                landingState     = PRE_LAND;
                preLandStartTime = now;
                RCLCPP_INFO(get_logger(),
                    "[İNİŞ] Hata eşiğin altında (%.3fm < %.3fm), sayaç başladı.",
                    current_error, landErrorThreshold);
            }
            break;

        case PRE_LAND:
            if (current_error >= landErrorThreshold) {
                // Eşiği aştı — sayacı sıfırla, takibe dön
                landingState = TRACKING;
                RCLCPP_WARN(get_logger(),
                    "[İNİŞ] Hata eşiği aştı (%.3fm), sayaç sıfırlandı.", current_error);
            } else {
                double elapsed = (now - preLandStartTime).seconds();
                RCLCPP_INFO_THROTTLE(get_logger(), *get_clock(), 200,
                    "[İNİŞ] PRE_LAND: %.2f / %.2f sn", elapsed, landHoldTime);

                if (elapsed >= landHoldTime) {
                    // LAND göndermek yerine alçalma fazına geç
                    landingState       = DESCENDING;
                    descentStartZ      = vehicleLocalPosition.position.z;
                    descentStartHeight = droneHeightAboveTag;
                    RCLCPP_WARN(get_logger(),
                        "[İNİŞ] Alçalma fazı başladı. Pad üstü yükseklik: %.2f m",
                        descentStartHeight);
                }
            }
            break;

        case DESCENDING: {
            // Yatay takip devam ederken sabit hızla alçal (dikey hız velocity döngüsünde
            // uygulanır). Pad üstü güncel yükseklik = başlangıç yüksekliği - inilen mesafe.
            // NED z aşağı pozitif olduğundan inilen mesafe = (z_now - z_start).
            double currentHeight =
                descentStartHeight - (vehicleLocalPosition.position.z - descentStartZ);
            RCLCPP_INFO_THROTTLE(get_logger(), *get_clock(), 200,
                "[İNİŞ] DESCENDING: yükseklik %.2f / hedef %.2f m",
                currentHeight, landFinalHeight);
            if (currentHeight <= landFinalHeight) {
                landingState  = LANDING;
                landStartTime = now;
                sendLandCommand();
            }
            break;
        }

        case LANDING: {
            // İniş komutundan 3 saniye sonra disarm gönder
            double elapsed = (now - landStartTime).seconds();
            if (elapsed >= 3.0) {
                landingState = DISARMED;
                sendDisarmCommand();
            }
            break;
        }

        case DISARMED:
            break;
        }
    }

    // -----------------------------------------------------------------------
    // MAV_CMD_NAV_LAND — PX4'e iniş komutu
    // -----------------------------------------------------------------------
    void sendLandCommand()
    {
        px4_msgs::msg::VehicleCommand cmd{};
        cmd.timestamp       = this->get_clock()->now().nanoseconds() / 1000ULL;
        cmd.command         = px4_msgs::msg::VehicleCommand::VEHICLE_CMD_NAV_LAND;
        cmd.target_system   = 1;
        cmd.target_component = 1;
        cmd.source_system   = 1;
        cmd.source_component = 1;
        cmd.from_external   = true;
        vehicleCommandPublisher->publish(cmd);

        RCLCPP_WARN(get_logger(), "[İNİŞ] LAND komutu gönderildi!");
    }

    // -----------------------------------------------------------------------
    // MAV_CMD_COMPONENT_ARM_DISARM — PX4'e disarm komutu
    // -----------------------------------------------------------------------
    void sendDisarmCommand()
    {
        px4_msgs::msg::VehicleCommand cmd{};
        cmd.timestamp        = this->get_clock()->now().nanoseconds() / 1000ULL;
        cmd.command          = px4_msgs::msg::VehicleCommand::VEHICLE_CMD_COMPONENT_ARM_DISARM;
        cmd.param1           = 0.0f;   // 0 = disarm
        cmd.target_system    = 1;
        cmd.target_component = 1;
        cmd.source_system    = 1;
        cmd.source_component = 1;
        cmd.from_external    = true;
        vehicleCommandPublisher->publish(cmd);

        RCLCPP_WARN(get_logger(), "[İNİŞ] DISARM komutu gönderildi!");
    }

    // -----------------------------------------------------------------------
    // Ana kontrol döngüsü
    // -----------------------------------------------------------------------
    void calculateError() {
        px4_msgs::msg::TrajectorySetpoint msg{};
        std_msgs::msg::Bool msgBool{};

        if (!ready) return;

        // İniş veya disarm olduysa setpoint gönderme
        if (landingState == LANDING || landingState == DISARMED) {
            updateLandingStateMachine(error);
            return;
        }

        auto now = this->get_clock()->now();
        double dt = (now - lastTime).seconds();
        lastTime  = now;

        if (dt <= 0.0 || dt > 1.0) return;

        // ===================================================================
        // VELOCITY MODU
        // ===================================================================
        // ===================================================================
        // VELOCITY MODU — position moduyla aynı koordinat mantığı
        // ===================================================================
        if (setpointState == VELOCITY) {

            tf2::Vector3 tagDirectionVector;

            if (tagRead) {
                // Position moduyla aynı: ENU frame'deki tag vektörü
                tagDirectionVector = tf2::Vector3(tagPosition.x, tagPosition.y, tagPosition.z);
                tagRead = false;
            } else {
                // Tag kayboldu → position moduyla aynı tahmin mantığı
                tf2::Vector3 dronePositionNow = convertNedToEnuPosition(
                    vehicleLocalPosition.position.x,
                    vehicleLocalPosition.position.y,
                    vehicleLocalPosition.position.z);
                tf2::Vector3 droneMovement = -dronePositionNow + dronePositionWhenTagRead;
                tagDirectionVector = lastKnownTagEnu + droneMovement;
            }
            prevError = error;
            error  = tagDirectionVector.length();

            // İniş durum makinesi güncelle
            updateLandingStateMachine(error);
            if (landingState == LANDING || landingState == DISARMED) return;

            // Sıfıra yakınsa dur
            if (error < 1e-9) {
                msg.velocity[0] = msg.velocity[1] = msg.velocity[2] = 0.0f;
                msg.position[0] = msg.position[1] = msg.position[2] =
                    std::numeric_limits<float>::quiet_NaN();
                positionSetpointPublisher->publish(msg);
                return;
            }

            // Normalize et (ENU birim vektör)
            tf2::Vector3 unitDir = tagDirectionVector.normalize();

            // --- P ---
            velocityControl = k_p * error;

            // --- I (conditional integration) ---
            bool vel_at_upper  = (velocityControl >= maxVelocity);
            bool vel_at_lower  = (velocityControl <= 0.0);
            bool error_growing = (error > prevError);

            if (!((vel_at_upper && error_growing) || (vel_at_lower && !error_growing))) {
                vel_integralAccum += k_i * (error + prevError) * (dt / 2.0);
            }
            vel_integralAccum = std::clamp(vel_integralAccum, -integralLimit, integralLimit);
            velocityControl += vel_integralAccum;

            // --- D ---
            velocityControl += k_d * (prevError - error) / dt;

            // --- Saturasyon + anti-windup ---
            double raw_vel = velocityControl;
            double sat_vel = std::clamp(velocityControl, 0.0, maxVelocity);
            if (k_aw > 1e-9 && k_i > 1e-9) {
                vel_integralAccum += (sat_vel - raw_vel) / k_aw * dt;
                vel_integralAccum  = std::clamp(vel_integralAccum, -integralLimit, integralLimit);
            }
            velocityControl = sat_vel;

            // PID çıkışını ENU yön vektörüne uygula
            tf2::Vector3 velocityEnu = unitDir * velocityControl;

            // --- UGV (hareketli platform) hız ileri-beslemesi (feed-forward) ---
            // ugvVelDroneEnu, UGV hızının drone body ENU frame'indeki halidir
            // (UGV body ENU hızı tagPositionYaw ile döndürülerek elde edildi).
            // PID çıkışı velocityEnu de aynı frame'de (drone body ENU). İkisini
            // burada toplarsak, aşağıdaki mevcut dönüşüm (convertEnuToNedPosition
            // + heading rotasyonu) toplamı world NED frame'ine taşır — yani
            // platformun world frame'indeki hızı x ve y'ye ileri-besleme olarak
            // eklenmiş olur. Sadece yatay (x, y) bileşenleri ekleniyor.

            tf2::Vector3 velocityUgNed = convertEnuToNedPosition(ugvVelDroneEnu.linear_x, ugvVelDroneEnu.linear_y, ugvVelDroneEnu.linear_z);

            // ENU → NED dönüşümü (position moduyla aynı)
            tf2::Vector3 velocityNed = convertEnuToNedPosition(
                velocityEnu.x(), velocityEnu.y(), velocityEnu.z());
                
            velocityNed+= velocityUgNed;
            double heading = vehicleLocalPosition.heading;

            double cos_h = std::cos(heading);
            double sin_h = std::sin(heading);
            // Yalnızca x-y düzleminde yaw rotasyonu (z değişmez)
            double vx_rotated =  cos_h * velocityNed.x() - sin_h * velocityNed.y();
            double vy_rotated = sin_h * velocityNed.x() + cos_h * velocityNed.y();

            velocityNed = tf2::Vector3(vx_rotated, vy_rotated, velocityNed.z());

            // --- Çıktı: önce PID NED, sonra UGV NED, sonra ikisinin toplamı ---
            RCLCPP_INFO(get_logger(), "[velocityNed]    (%.3f, %.3f, %.3f)",
                velocityNed.x(), velocityNed.y(), velocityNed.z());
            RCLCPP_INFO(get_logger(), "[velocityUgNed]  (%.3f, %.3f, %.3f)",
                velocityUgNed.x(), velocityUgNed.y(), velocityUgNed.z());
            tf2::Vector3 velocityToplamNed = velocityNed + velocityUgNed;
            RCLCPP_INFO(get_logger(), "[toplam NED]     (%.3f, %.3f, %.3f)",
                velocityToplamNed.x(), velocityToplamNed.y(), velocityToplamNed.z());
            // Dronun PX4'ten gelen mevcut (ölçülen) hızı — world NED
            RCLCPP_INFO(get_logger(), "[drone hız NED]  (%.3f, %.3f, %.3f)",
                vehicleLocalPosition.vx, vehicleLocalPosition.vy, vehicleLocalPosition.vz);

            // // maxVelocity kapama (orantılı)
            // double maxComponent = std::max({
            //     std::abs(velocityNed.x()),
            //     std::abs(velocityNed.y()),
            //     std::abs(velocityNed.z())
            // });
            // if (maxComponent > maxVelocity) {
            //     velocityNed *= (maxVelocity / maxComponent);
            // }

            // Alçalma fazı: yatay takip (x, y) aynen devam eder, dikey hız sabit
            // alçalma hızına sabitlenir. 15 cm'e inince state machine LAND gönderir.
            if (landingState == DESCENDING) {
                velocityNed.setZ(landDescendSpeed);  // NED: +z aşağı
            }

            msg.velocity[0] = static_cast<float>(velocityNed.x());
            msg.velocity[1] = static_cast<float>(velocityNed.y());
            msg.velocity[2] = static_cast<float>(velocityNed.z());
            msg.yaw = static_cast<float>(vehicleLocalPosition.heading); 
            msg.position[0] = msg.position[1] = msg.position[2] =
                std::numeric_limits<float>::quiet_NaN();

            // Offboard modu sinyali
            msgBool.data = true;
            this->offboardVelocityModePublisher->publish(msgBool);

            
            if (waitOneSecCounter > 20) {
                RCLCPP_INFO(this->get_logger(),
                    "[VEL] error=%.3f vel=%.3f | NED=(%.2f, %.2f, %.2f)",
                    error, velocityControl,
                    velocityNed.x(), velocityNed.y(), velocityNed.z());
                std::cout << "[VEL PID] P=" << k_p*error
                        << " I=" << vel_integralAccum
                        << " D=" << k_d*(prevError-error)/dt
                        << " raw=" << raw_vel
                        << " sat=" << sat_vel << std::endl;
            } else {
                waitOneSecCounter++;
            }

            positionSetpointPublisher->publish(msg);
            return;
        } else {

            tf2::Vector3 tagDirectionVector;

            if (tagRead) {
                tagDirectionVector = tf2::Vector3(tagPosition.x, tagPosition.y, tagPosition.z);
                tagRead = false;

                std::cout << "[DEBUG] Tag görünüyor, direkt tagPosition kullanılıyor."
                          << " x=" << tagDirectionVector.x()
                          << " y=" << tagDirectionVector.y()
                          << " z=" << tagDirectionVector.z() << std::endl;
            } else {
                tf2::Vector3 dronePositionNow = convertNedToEnuPosition(
                    vehicleLocalPosition.position.x,
                    vehicleLocalPosition.position.y,
                    vehicleLocalPosition.position.z);

                tf2::Vector3 droneMovement = -dronePositionNow + dronePositionWhenTagRead;
                tagDirectionVector = lastKnownTagEnu + droneMovement;

                std::cout << "[DEBUG] Tag kayboldu. droneMovement (ENU): "
                          << "x=" << droneMovement.x()
                          << " y=" << droneMovement.y()
                          << " z=" << droneMovement.z() << std::endl;

                std::cout << "[DEBUG] Tahmin edilen tagDirectionVector (ENU): "
                          << "x=" << tagDirectionVector.x()
                          << " y=" << tagDirectionVector.y()
                          << " z=" << tagDirectionVector.z() << std::endl;
            }

            std::cout << "[DEBUG] tagDirectionVector.length()=" << tagDirectionVector.length()
                      << " look_ahead_distance=" << look_ahead_distance << std::endl;

            prevError = error;
            error     = tagDirectionVector.length();

            std::cout << "[DEBUG] error=" << error << " prevError=" << prevError << std::endl;

            // İniş durum makinesi güncelle
            updateLandingStateMachine(error);
            if (landingState == LANDING || landingState == DISARMED) return;

            tagDirectionVector = tagDirectionVector.normalize();

            std::cout << "[DEBUG] tagDirectionVector (normalized ENU): "
                      << "x=" << tagDirectionVector.x()
                      << " y=" << tagDirectionVector.y()
                      << " z=" << tagDirectionVector.z() << std::endl;

            // --- P ---
            setPointControl = k_p * error;

            // --- I (conditional integration) ---
            bool pos_at_upper      = (setPointControl >= maxSetpointStep);
            bool pos_at_lower      = (setPointControl <= 0.0);
            bool pos_error_growing = (error > prevError);

            if (!((pos_at_upper && pos_error_growing) || (pos_at_lower && !pos_error_growing))) {
                pos_integralAccum += k_i * (error + prevError) * (dt / 2.0);
            }
            pos_integralAccum = std::clamp(pos_integralAccum, -integralLimit, integralLimit);
            setPointControl += pos_integralAccum;

            // --- D ---
            setPointControl += k_d * (prevError - error) / dt;

            // --- Saturasyon ---
            double raw_pos = setPointControl;
            double sat_pos = std::clamp(setPointControl, 0.0, maxSetpointStep);

            setPointControl = sat_pos;

            std::cout << "[POS PID] "
                      << "P=" << k_p * error
                      << " I=" << pos_integralAccum
                      << " D=" << k_d * (prevError - error) / dt
                      << " raw=" << raw_pos
                      << " sat=" << sat_pos
                      << " windup_corr=" << (sat_pos - raw_pos)
                      << std::endl;

            tagDirectionVector *= setPointControl;

            std::cout << "[DEBUG] tagDirectionVector (after PID, ENU): "
                      << "x=" << tagDirectionVector.x()
                      << " y=" << tagDirectionVector.y()
                      << " z=" << tagDirectionVector.z() << std::endl;

            tagDirectionVector = convertEnuToNedPosition(
                tagDirectionVector.x(), tagDirectionVector.y(), tagDirectionVector.z());

            std::cout << "[DEBUG] tagDirectionVector (after ENU->NED): "
                      << "x=" << tagDirectionVector.x()
                      << " y=" << tagDirectionVector.y()
                      << " z=" << tagDirectionVector.z() << std::endl;

            std::cout << "[DEBUG] vehicleLocalPosition (NED): "
                      << "x=" << vehicleLocalPosition.position.x
                      << " y=" << vehicleLocalPosition.position.y
                      << " z=" << vehicleLocalPosition.position.z << std::endl;

            std::cout << "[DEBUG] Final msg.position (NED): "
                      << "x=" << vehicleLocalPosition.position.x + tagDirectionVector.x()
                      << " y=" << vehicleLocalPosition.position.y + tagDirectionVector.y()
                      << " z=" << vehicleLocalPosition.position.z + tagDirectionVector.z()
                      << std::endl;

            msgBool.data = false;
            msg.position[0] = static_cast<float>(
                vehicleLocalPosition.position.x + tagDirectionVector.x());
            msg.position[1] = static_cast<float>(
                vehicleLocalPosition.position.y + tagDirectionVector.y());
            msg.position[2] = static_cast<float>(
                vehicleLocalPosition.position.z + tagDirectionVector.z());
            msg.yaw = static_cast<float>(vehicleLocalPosition.heading);

            this->offboardVelocityModePublisher->publish(msgBool);
        }

        positionSetpointPublisher->publish(msg);
    }

    // -----------------------------------------------------------------------
    // Tag algılama callback
    // -----------------------------------------------------------------------
    void getDetectionsArray(const apriltag_msgs::msg::AprilTagDetectionArray & msg) {
        if (msg.detections.size() != 0) {
            this->tagRead = true;
            geometry_msgs::msg::TransformStamped t;
            geometry_msgs::msg::TransformStamped t_baseLink;
            try {
                t        = tf_buffer_->lookupTransform(
                    "camera_link", "landing_pad_link", tf2::TimePointZero);
                t_baseLink = tf_buffer_->lookupTransform(
                    "landing_pad_link", "camera_link", tf2::TimePointZero);
                ready = true;
            } catch (const tf2::TransformException & ex) {
                RCLCPP_INFO(this->get_logger(),
                    "Tag henüz bulunamadi veya TF agaci eksik...");
                ready = false;
                return;
            }

            tf2::Vector3 point_in_camera(
                t.transform.translation.x,
                t.transform.translation.y,
                t.transform.translation.z);

            tf2::Quaternion q_rot;
            q_rot.setRPY(0, 0, M_PI / 2.0);
            tf2::Vector3 point_in_body = tf2::quatRotate(q_rot, point_in_camera);
            point_in_body = convertNedToEnuPosition(
                point_in_body.x(), point_in_body.y(), point_in_body.z());

            tagPosition.x           = point_in_body.x();
            tagPosition.y           = point_in_body.y();
            tagPosition.z           = point_in_body.z() + targetDistance;
            tagPosition.position[0] = point_in_body.x();
            tagPosition.position[1] = point_in_body.y();
            tagPosition.position[2] = point_in_body.z() + targetDistance;

            // Dronun pad üstündeki dikey yüksekliği (body ENU z-up; pad altta → z negatif)
            droneHeightAboveTag = -point_in_body.z();

            // Tag oryantasyonu — kamera frame'inde
            tf2::Quaternion q(
                t.transform.rotation.x,
                t.transform.rotation.y,
                t.transform.rotation.z,
                t.transform.rotation.w);

            // Pozisyona uygulanan kamera->body dönüşümünün AYNISINI oryantasyona da uygula.
            // Pozisyon için: önce q_rot (z ekseni +90°), sonra convertNedToEnuPosition (x,y,z)->(y,x,-z).
            // convertNedToEnuPosition aslında (1/√2, 1/√2, 0) ekseni etrafında 180°'lik bir dönüştür;
            // quaternion karşılığı q_enu = (x=1/√2, y=1/√2, z=0, w=0).
            // Oryantasyon body frame'e: q_body = q_enu * q_rot * q_camera
            const double inv_sqrt2 = 1.0 / std::sqrt(2.0);
            tf2::Quaternion q_enu(inv_sqrt2, inv_sqrt2, 0.0, 0.0);
            tf2::Quaternion q_body = q_enu * q_rot * q;
            q_body.normalize();

            double roll, pitch, yaw;
            tf2::Matrix3x3(q_body).getRPY(roll, pitch, yaw);
            // drone ENU body frame'inde drone ile UGV (landing pad) arasındaki yaw farkı
            tagPositionYaw = yaw;

            dronePositionWhenTagRead = convertNedToEnuPosition(
                vehicleLocalPosition.position.x,
                vehicleLocalPosition.position.y,
                vehicleLocalPosition.position.z);

            lastKnownTagEnu = tf2::Vector3(tagPosition.x, tagPosition.y, tagPosition.z);

            std::cout << "[DEBUG] Tag okundu. tagPosition (ENU): "
                      << "x=" << tagPosition.x
                      << " y=" << tagPosition.y
                      << " z=" << tagPosition.z << "tagPositionYaw "<<tagPositionYaw  <<std::endl;

            std::cout << "[DEBUG] dronePositionWhenTagRead (ENU): "
                      << "x=" << dronePositionWhenTagRead.x()
                      << " y=" << dronePositionWhenTagRead.y()
                      << " z=" << dronePositionWhenTagRead.z() << std::endl;

        } else {
            this->tagRead = false;
        }
    }

    // -----------------------------------------------------------------------
    // UGV (yer aracı) odometri callback — /a200_0000/odom
    // Her mesaj sonrasında aracın doğrusal ve açısal hızlarını ugvOdom içinde saklar
    // -----------------------------------------------------------------------
    void getUgvOdom(const nav_msgs::msg::Odometry & msg) {
        // Ham hız — UGV'nin kendi ENU body frame'inde
        ugvOdom.linear_x  = msg.twist.twist.linear.x;
        ugvOdom.linear_y  = msg.twist.twist.linear.y;
        ugvOdom.linear_z  = msg.twist.twist.linear.z;
        ugvOdom.angular_x = msg.twist.twist.angular.x;
        ugvOdom.angular_y = msg.twist.twist.angular.y;
        ugvOdom.angular_z = msg.twist.twist.angular.z;

        // Her mesaj sonrası drone ENU frame'ine çevrilmiş halini hesapla
        convertUgvVelocityToDroneEnu();
    }

    // -----------------------------------------------------------------------
    // UGV hızını (UGV body ENU) drone ENU frame'ine çevirir.
    //
    // tagPositionYaw, apriltag'den gelen ve kamera->body dönüşümünden geçirilmiş
    // olan, drone ile UGV arasındaki yaw farkıdır. Hız vektörünü z ekseni etrafında
    // bu fark kadar döndürerek UGV body frame'inden drone ENU frame'ine taşırız.
    // -----------------------------------------------------------------------
    void convertUgvVelocityToDroneEnu() {
        double c = std::cos(tagPositionYaw);
        double s = std::sin(tagPositionYaw);

        // Doğrusal hız — yaw farkı kadar döndür (z bileşeni değişmez)
        ugvVelDroneEnu.linear_x = -c * ugvOdom.linear_x +s * ugvOdom.linear_y;
        ugvVelDroneEnu.linear_y = -s * ugvOdom.linear_x - c * ugvOdom.linear_y;
        ugvVelDroneEnu.linear_z = ugvOdom.linear_z;

        // Açısal hız — yaw oranı (z) frame dönüşünden etkilenmez
        ugvVelDroneEnu.angular_x = -c * ugvOdom.angular_x + s * ugvOdom.angular_y;
        ugvVelDroneEnu.angular_y = -s * ugvOdom.angular_x - c * ugvOdom.angular_y;
        ugvVelDroneEnu.angular_z = ugvOdom.angular_z;

        // Aracın drone'a göre hızını drone NED frame'inde ekrana yazdır
        // ENU -> NED: (x,y,z) -> (y,x,-z)
        tf2::Vector3 linNed = convertEnuToNedPosition(
            ugvVelDroneEnu.linear_x, ugvVelDroneEnu.linear_y, ugvVelDroneEnu.linear_z);
        tf2::Vector3 angNed = convertEnuToNedPosition(
            ugvVelDroneEnu.angular_x, ugvVelDroneEnu.angular_y, ugvVelDroneEnu.angular_z);
        RCLCPP_INFO(get_logger(),
            "[UGV->Drone NED] lineer=(%.3f, %.3f, %.3f) açısal=(%.3f, %.3f, %.3f)",
            linNed.x(), linNed.y(), linNed.z(),
            angNed.x(), angNed.y(), angNed.z());
    }

    // -----------------------------------------------------------------------
    // Normalizasyon
    // -----------------------------------------------------------------------
    void normalizeAndFindVelocities(double* velocities) {
        double pos[3] = {
            tagPosition.position[0],
            tagPosition.position[1],
            tagPosition.position[2] - targetDistance
        };

        double len = std::sqrt(pos[0]*pos[0] + pos[1]*pos[1] + pos[2]*pos[2]);
        if (len < 1e-9) {
            velocities[0] = velocities[1] = velocities[2] = 0.0;
            return;
        }
        for (int i = 0; i < 3; i++) velocities[i] = pos[i] / len;
    }

    // -----------------------------------------------------------------------
    // Araç pozisyonu callback
    // -----------------------------------------------------------------------
    void getvehicleLocalPosition(const px4_msgs::msg::VehicleLocalPosition msgLocal) {
        if (!firstTimeVehiclePosition) {
            vehicleLocalPosition.position.x = msgLocal.x;
            vehicleLocalPosition.position.y = msgLocal.y;
            vehicleLocalPosition.position.z = msgLocal.z;
            vehicleLocalPosition.heading    = msgLocal.heading;
            vehicleLocalPosition.vx         = msgLocal.vx;
            vehicleLocalPosition.vy         = msgLocal.vy;
            vehicleLocalPosition.vz         = msgLocal.vz;
            prevVehicleLocalPosition        = vehicleLocalPosition;
            firstTimeVehiclePosition        = true;
        } else {
            prevVehicleLocalPosition        = vehicleLocalPosition;
            vehicleLocalPosition.position.x = msgLocal.x;
            vehicleLocalPosition.position.y = msgLocal.y;
            vehicleLocalPosition.position.z = msgLocal.z;
            vehicleLocalPosition.heading    = msgLocal.heading;
            vehicleLocalPosition.vx         = msgLocal.vx;
            vehicleLocalPosition.vy         = msgLocal.vy;
            vehicleLocalPosition.vz         = msgLocal.vz;
        }
    }

    tf2::Vector3 calculateNewDistanceBetweenDroneAndTag(tf2::Vector3 tagPos) {
        tf2::Vector3 localVehicleCurrent = convertNedToEnuPosition(
            vehicleLocalPosition.position.x,
            vehicleLocalPosition.position.y,
            vehicleLocalPosition.position.z);
        tf2::Vector3 localVehiclePrev = convertNedToEnuPosition(
            prevVehicleLocalPosition.position.x,
            prevVehicleLocalPosition.position.y,
            prevVehicleLocalPosition.position.z);
        tf2::Vector3 diffVector = localVehicleCurrent - localVehiclePrev;
        return tagPos + diffVector;
    }

private:
    bool tagRead             = false;
    bool kapat               = false;
    int  waitOneSecCounter   = 0;
    double tagPositionYaw    = 0.0;

    SetpointState setpointState = VELOCITY;

    // İniş durum makinesi
    LandingState     landingState    = TRACKING;
    rclcpp::Time     preLandStartTime;
    rclcpp::Time     landStartTime;
    double           landErrorThreshold = 0.4;   // metre
    double           landHoldTime       = 1.0;   // saniye
    double           landFinalHeight    = 0.15;  // metre — LAND tetikleme yüksekliği
    double           landDescendSpeed   = 0.3;   // m/s — alçalma fazı dikey hızı
    double           droneHeightAboveTag = 0.0;  // tag'den ölçülen, dronun pad üstündeki yüksekliği (m)
    double           descentStartZ      = 0.0;   // alçalma başında dronun NED z'si
    double           descentStartHeight = 0.0;   // alçalma başında pad üstü yükseklik (m)

    // PID çıkışları
    double velocityControl  = 0.0;
    double setPointControl  = 0.0;

    // PID kazanımları
    double k_p  = 1.0;
    double k_i  = 0.1;
    double k_d  = 0.0;
    double k_aw = 1.0;

    // PID state
    double error     = 0.0;
    double prevError = 0.0;

    double vel_integralAccum = 0.0;
    double pos_integralAccum = 0.0;
    double integralLimit     = 5.0;

    double maxVelocity     = 2.0;
    double maxSetpointStep = 2.0;

    rclcpp::Time lastTime;

    tf2::Vector3 dronePositionWhenTagRead{0, 0, 0};
    tf2::Vector3 lastKnownTagEnu{0, 0, 0};

    std::unique_ptr<tf2_ros::Buffer>            tf_buffer_;
    std::shared_ptr<tf2_ros::TransformListener> tf_listener_;

    rclcpp::TimerBase::SharedPtr timer_;
    rclcpp::TimerBase::SharedPtr timer_2;

    rclcpp::Subscription<px4_msgs::msg::VehicleLocalPosition>::SharedPtr        localPositionSubcriber;
    rclcpp::Subscription<apriltag_msgs::msg::AprilTagDetectionArray>::SharedPtr apriltagDetectionsSubscriber;
    rclcpp::Subscription<nav_msgs::msg::Odometry>::SharedPtr                    ugvOdomSubscriber;

    // UGV (yer aracı) son okunan hız bilgisi
    UgvOdom ugvOdom{};          // UGV'nin kendi ENU body frame'inde (ham)
    UgvOdom ugvVelDroneEnu{};   // drone ENU frame'ine çevrilmiş hali

    Position             droneTargetLocation{};
    VehicleLocalPosition vehicleLocalPosition{};
    VehicleLocalPosition prevVehicleLocalPosition{};
    bool                 firstTimeVehiclePosition = false;
    Position             tagPosition{};
    Position             tagPositionEnuFrame{};
    bool                 ready = false;
    Position             prevTagPosition{};
    Position             prevTagPositionEnuFame{};
    double               lookaheadDistance = 0;

    rclcpp::Publisher<px4_msgs::msg::TrajectorySetpoint>::SharedPtr positionSetpointPublisher;
    rclcpp::Publisher<std_msgs::msg::Bool>::SharedPtr               offboardVelocityModePublisher;
    rclcpp::Publisher<px4_msgs::msg::VehicleCommand>::SharedPtr     vehicleCommandPublisher;
};

int main(int argc, char * argv[]) {
    rclcpp::init(argc, argv);
    rclcpp::spin(std::make_shared<PIDControl>());
    rclcpp::shutdown();
    return 0;
}