#include <iostream>
#include <memory>
#include <cmath>

#include <rclcpp/rclcpp.hpp>

#include <px4_msgs/msg/offboard_control_mode.hpp>
#include <px4_msgs/msg/vehicle_command.hpp>
#include <px4_msgs/msg/trajectory_setpoint.hpp>
#include <px4_msgs/msg/vehicle_attitude_setpoint.hpp>
#include <px4_msgs/msg/vehicle_local_position.hpp>
// #include <px4_msgs/msg/trajectory_setpoint.hpp>

#include <apriltag_msgs/msg/april_tag_detection_array.hpp>
#include <chrono>

#include <std_msgs/msg/bool.hpp>

#include "tf2_ros/transform_listener.h"
#include "tf2_ros/buffer.h"
#include "tf2/LinearMath/Quaternion.h"
#include "tf2/LinearMath/Matrix3x3.h"
#include "geometry_msgs/msg/transform_stamped.hpp"

#include <algorithm> // std::clamp

using namespace std::chrono_literals;

#define LOOK_AHEAD_RADIUS 0.5

enum SetpointState {
    POSITION,
    VELOCITY
};

struct Position {
    double x, y, z;
    double position[3];
};

struct VehicleLocalPosition {
    Position position;
    double heading;
};

double targetDistance = 0.5;  // tag'den hedef mesafe (metre)


tf2::Vector3 convertEnuToNedPosition(double enu_x, double enu_y, double enu_z) {
    /* 
     * ENU -> NED Eşleşmesi:
     * NED_X (Kuzey) = ENU_Y (Kuzey)
     * NED_Y (Doğu)  = ENU_X (Doğu)
     * NED_Z (Aşağı) = -ENU_Z (Yukarı)
     */
    return tf2::Vector3(enu_y, enu_x, -enu_z);
}

// NED (Kuzey, Doğu, Aşağı) koordinatlarını alır, ENU (Doğu, Kuzey, Yukarı) döndürür
tf2::Vector3 convertNedToEnuPosition(double ned_x, double ned_y, double ned_z) {
    /* 
     * NED -> ENU Eşleşmesi:
     * ENU_X (Doğu)   = NED_Y (Doğu)
     * ENU_Y (Kuzey)  = NED_X (Kuzey)
     * ENU_Z (Yukarı) = -NED_Z (Aşağı)
     */
    return tf2::Vector3(ned_y, ned_x, -ned_z);
}

tf2::Vector3 findNewGoal(Position enuFrameDronePositionFromOrigin){// calculates new goal

    double distance_t_plane = enuFrameDronePositionFromOrigin.x  *enuFrameDronePositionFromOrigin.x  + enuFrameDronePositionFromOrigin.y *enuFrameDronePositionFromOrigin.y  + (std::pow(enuFrameDronePositionFromOrigin.z - targetDistance,2.0))  ;
    distance_t_plane = std::pow(distance_t_plane,0.5);
    double s_plane = std::pow(enuFrameDronePositionFromOrigin.x,2.0)+std::pow(enuFrameDronePositionFromOrigin.y,2.0);
    double angleBetweenSandX = std::atan2(enuFrameDronePositionFromOrigin.y,enuFrameDronePositionFromOrigin.x);
    double arcRadius = std::pow( distance_t_plane,2.0)/(2.0*s_plane) ;
    double zs = findLookAheadZShift(s_plane,arcRadius,LOOK_AHEAD_RADIUS,enuFrameDronePositionFromOrigin.z);
    double nextZp = enuFrameDronePositionFromOrigin.z - zs;
    double newSplane = arcRadius  -  std::pow((std::pow(arcRadius,2.0) - std::pow(zs,2.0)),0.5);
    double nextX = newSplane * std::cos(angleBetweenSandX);
    double nextY = newSplane  * std::sin(angleBetweenSandX);
    tf2::Vector3 newGoal(nextX,nextY,nextZp);

    return newGoal;
}
double findLookAheadZShift(double s_plane,double arcRadius, double lookaheadRadius ,double zp){//find zshift of each itearation
    double b  = arcRadius - s_plane;
    double zs   =  std::pow(lookaheadRadius,2.0) + 2*b *lookaheadRadius - std::pow(arcRadius,2.0); 
    zs = zs /(2*zp);
    return zs;
}




class PIDControl : public rclcpp::Node {
public:
    PIDControl() : Node("pid_control") {
        rmw_qos_profile_t qos_profile = rmw_qos_profile_sensor_data;
        auto qos = rclcpp::QoS(rclcpp::QoSInitialization(qos_profile.history, 5), qos_profile);

        positionSetpointPublisher = this->create_publisher<px4_msgs::msg::TrajectorySetpoint>(
            "/uav_1/fmu/in/trajectory_setpoint", 10);
        offboardVelocityModePublisher = this->create_publisher<std_msgs::msg::Bool>(
            "/offboardVelocity", 10);

        this->declare_parameter("k_p", 0.5);
        this->declare_parameter("k_i", 0.5);
        this->declare_parameter("k_d", 0.0);
        // this->declare_parameter("z", -10.0);
        // this->declare_parameter("y", 5.0);
        // this->declare_parameter("x", 5.0);
        this->declare_parameter("target_distance", 0.50);  // tag'den kaç metre uzakta durulsun
        this->declare_parameter("max_velocity", 2.0);     // m/s max hız

        getParamatersChange();

        localPositionSubcriber = this->create_subscription<px4_msgs::msg::VehicleLocalPosition>(
            "/uav_1/fmu/out/vehicle_local_position_v1", qos,
            std::bind(&PIDControl::getvehicleLocalPosition, this, std::placeholders::_1));
        apriltagDetectionsSubscriber  = this->create_subscription<apriltag_msgs::msg::AprilTagDetectionArray>(
            "/x500/detections", qos,
            std::bind(&PIDControl::getDetectionsArray, this, std::placeholders::_1));

        tf_buffer_   = std::make_unique<tf2_ros::Buffer>(this->get_clock());
        tf_listener_ = std::make_shared<tf2_ros::TransformListener>(*tf_buffer_);

        timer_   = this->create_wall_timer(50ms,  std::bind(&PIDControl::calculateError, this));
        timer_2  = this->create_wall_timer(1s,    std::bind(&PIDControl::getParamatersChange, this));

        lastTime = this->get_clock()->now();
    }

    // -----------------------------------------------------------------------
    // Parametre okuma
    // -----------------------------------------------------------------------
    void getParamatersChange() {
        k_p             = this->get_parameter("k_p").get_parameter_value().get<double>();
        k_i             = this->get_parameter("k_i").get_parameter_value().get<double>();
        k_d             = this->get_parameter("k_d").get_parameter_value().get<double>();
        targetDistance  = this->get_parameter("target_distance").get_parameter_value().get<double>();
        maxVelocity     = this->get_parameter("max_velocity").get_parameter_value().get<double>();
    }

    // -----------------------------------------------------------------------
    // Ana kontrol döngüsü
    // -----------------------------------------------------------------------
    void calculateError() {
        px4_msgs::msg::TrajectorySetpoint msg{};
        std_msgs::msg::Bool msgBool{};

        if (!ready) return;

        // Gerçek dt hesapla
        auto now = this->get_clock()->now();
        double dt = (now - lastTime).seconds();
        lastTime  = now;

        // Sanity check: dt sıfır veya çok büyükse atla
        if (dt <= 0.0 || dt > 1.0) return;

        if (setpointState == VELOCITY) {

            // --- FIX 1: normalizeAndFindVelocities artık tagPosition'a dokunmuyor ---
            double velocities[3];
            normalizeAndFindVelocities(velocities);

            // --- FIX 2: error = tag'e olan 3D uzaklık (hedef mesafe çıkarılmış) ---
            // targetDistance: drone tag'in kaç metre üzerinde/yakınında durmalı
            // z ekseni: aşağı bakan kamera → pozitif z = aşağı = tag daha uzakta
            double dx = tagPosition.position[0];
            double dy = tagPosition.position[1];
            double dz = tagPosition.position[2] - targetDistance; // hedef mesafe offseti

            prevError = error;
            error = std::sqrt(dx * dx + dy * dy + dz * dz);

            // --- PID hesapla (dt ile) ---
            calculateProportionalError();
            calculateIntegralError(dt);
            calculateDerivativeError(dt);

            // --- FIX 3: Velocity clamp ---
            //find max vel
           // 1. Velocity control uygula
            for (int i = 0; i < 3; i++) {
                velocities[i] *= this->velocityControl;
            }

            // 2. Mutlak değer üzerinden max index bul
            int maxIndex = 0;
            for (int i = 1; i < 3; i++) {                          // FIX: i=1'den başla
                if (std::abs(velocities[i]) > std::abs(velocities[maxIndex])) {
                    maxIndex = i;                                   // FIX: i ata, değeri değil
                }
            }

            // 3. Max hız aşılıyorsa tüm eksenleri orantılı küçült
            if (std::abs(velocities[maxIndex]) > this->maxVelocity) {
                double coefficient = std::abs(velocities[maxIndex]) / this->maxVelocity;  // FIX: abs
                for (int i = 0; i < 3; i++) {
                    velocities[i] /= coefficient;                  // hepsini böl, ayrı işleme gerek yok
                }
            }
            msg.velocity[0] = static_cast<float>(velocities[0]);
            msg.velocity[1] = static_cast<float>(velocities[1]);
            msg.velocity[2] = static_cast<float>(velocities[2]);

            // NaN ile doldurulan position/acceleration PX4'e "kullanma" sinyali verir
            msg.position[0] = msg.position[1] = msg.position[2] = std::numeric_limits<float>::quiet_NaN();

            if (waitOneSecCounter > 20) {
                msgBool.data = true;
                RCLCPP_INFO(this->get_logger(),
                    "Drone NED: (%.2f, %.2f, %.2f) | vel cmd: (%.2f, %.2f, %.2f) | error: %.2f | dt: %.3f",
                    vehicleLocalPosition.position.x,
                    vehicleLocalPosition.position.y,
                    vehicleLocalPosition.position.z,
                    velocities[0], velocities[1], velocities[2],
                    error, dt);
            } else {
                waitOneSecCounter++;
            }

            this->offboardVelocityModePublisher->publish(msgBool);

        } else {
            // new - prev
            tf2::Vector3 diffNewOldVehicleLocal = convertNedToEnuPosition(prevVehicleLocalPosition.position.x-vehicleLocalPosition.position.x,prevVehicleLocalPosition.position.y-vehicleLocalPosition.position.y,prevVehicleLocalPosition.position.z-vehicleLocalPosition.position.z);
            // new - prev + dronetarget
            
            //enu frame
            droneTargetLocation.position[0] += diffNewOldVehicleLocal.x();
            droneTargetLocation.position[1] += diffNewOldVehicleLocal.y();
            droneTargetLocation.position[2] += diffNewOldVehicleLocal.z() ;

            tf2::Vector3 droneTargetLocationVector (droneTargetLocation.position[0],droneTargetLocation.position[1],droneTargetLocation.position[2]);//enu


            tf2::Vector3 enuFrameGoalPosition = findNewGoal(droneTargetLocation);

            tf2::Vector3 normalizedDTGOAL  = (droneTargetLocationVector - enuFrameGoalPosition).normalized();// calculate error find error and multiply by k this vector//enu

            //this part will be added
            prevError = error;
            error = droneTargetLocationVector.length();

            calculateProportionalErrorPosition();
            // calculateIntegralErrorPosition(dt);
            // calculateDerivativeErrorPosition(dt);
            normalizedDTGOAL *=setPointControl;
            //convert enu to ned
            // droneTargetLocationVector+= normalizedDTGOAL; 
            normalizedDTGOAL = convertEnuToNedPosition(normalizedDTGOAL.x(),normalizedDTGOAL.y(),normalizedDTGOAL.z());
            msgBool.data = false;//position 
            msg.position[0] = vehicleLocalPosition.position.x +normalizedDTGOAL.x();
            msg.position[1] = vehicleLocalPosition.position.y +normalizedDTGOAL.y();
            msg.position[2] = vehicleLocalPosition.position.z +normalizedDTGOAL.z();
            msg.yaw         = static_cast<float>(vehicleLocalPosition.heading);
            
            
            
            this->offboardVelocityModePublisher->publish(msgBool);

            

            // POSITION modu — body frame → NED dönüşümü
            // double yaw = vehicleLocalPosition.heading;

            // double offset_world_x = (tagPosition.x * std::cos(yaw)) - (tagPosition.y * std::sin(yaw));
            // double offset_world_y = (tagPosition.x * std::sin(yaw)) + (tagPosition.y * std::cos(yaw));
            // double offset_world_z = tagPosition.z;

            // msg.position[0] = static_cast<float>(vehicleLocalPosition.position.x + offset_world_x);
            // msg.position[1] = static_cast<float>(vehicleLocalPosition.position.y + offset_world_y);
            // msg.position[2] = static_cast<float>(vehicleLocalPosition.position.z + offset_world_z);
            // msg.yaw         = static_cast<float>(vehicleLocalPosition.heading);

            // msgBool.data = false;
            // this->offboardVelocityModePublisher->publish(msgBool);

            // RCLCPP_INFO(this->get_logger(),
            //     "Drone NED: (%.2f, %.2f, %.2f) | Tag offset NED: (%.2f, %.2f, %.2f) | Setpoint: (%.2f, %.2f, %.2f)",
            //     vehicleLocalPosition.position.x,
            //     vehicleLocalPosition.position.y,
            //     vehicleLocalPosition.position.z,
            //     offset_world_x, offset_world_y, offset_world_z,
            //     static_cast<double>(msg.position[0]),
            //     static_cast<double>(msg.position[1]),
            //     static_cast<double>(msg.position[2]));
        }

        positionSetpointPublisher->publish(msg);
    }
    void getDetectionsArray(const apriltag_msgs::msg::AprilTagDetectionArray & msg){
        if(msg.detections.size()!=0){
            this->tagRead = true;
            prevTagPosition = tagPosition;
            prevTagPositionEnuFame = tagPositionEnuFrame; 
        }else{
            this->tagRead = false;

        }
    }
    // -----------------------------------------------------------------------
    // PID terimleri — hepsi dt parametresi alıyor
    // -----------------------------------------------------------------------
    void calculateProportionalError() {
        this->velocityControl = this->k_p * error;
    }

    void calculateIntegralError(double dt) {
        // Trapezoidal integral: (e_k + e_{k-1}) / 2 * dt
        this->integralAccumlation += this->k_i * (this->error + this->prevError) * (dt / 2.0);

        // Anti-windup
        this->integralAccumlation = std::clamp(
            this->integralAccumlation, -integralLimit, integralLimit);

        this->velocityControl += this->integralAccumlation;
    }

    
    void calculateDerivativeError(double dt) {
        // Measurement üzerinden türev → derivative kick yok
        // prevMeasurement - measurement (negatif sign: azalma = pozitif katkı)
        this->velocityControl += this->k_d * (this->prevError - this->error) / dt;
    }
    
    void calculateDerivativeErrorPosition(double dt) {
        // Measurement üzerinden türev → derivative kick yok
        // prevMeasurement - measurement (negatif sign: azalma = pozitif katkı)
        this->setPointControl += this->k_d * (this->prevError - this->error) / dt;
    }


        void calculateProportionalErrorPosition() {
        this->setPointControl = this->k_p * error;
    }

    void calculateIntegralErrorPosition(double dt) {
        // Trapezoidal integral: (e_k + e_{k-1}) / 2 * dt
        this->integralAccumlation += this->k_i * (this->error + this->prevError) * (dt / 2.0);

        // Anti-windup
        this->integralAccumlation = std::clamp(
            this->integralAccumlation, -integralLimit, integralLimit);

        this->setPointControl += this->integralAccumlation;
    }
    // -----------------------------------------------------------------------
    // Normalizasyon — FIX: tagPosition'a dokunmuyor, lokal kopya kullanıyor
    // -----------------------------------------------------------------------
    void normalizeAndFindVelocities(double* velocities) {
        // Lokal kopya — state değiştirilmiyor
        double pos[3] = {
            tagPosition.position[0],
            tagPosition.position[1],
            tagPosition.position[2] - targetDistance  // hedef offset
        };

        // Mutlak değer üzerinden max bul
        // int max = 0;
        // for (int i = 1; i < 3; i++) {
        //     if (std::abs(pos[i]) > std::abs(pos[max])) {
        //         max = i;
        //     }
        // }

        // // Zero-check — tag tam hedefte ise dur
        // if (std::abs(pos[max]) < 1e-9) {
        //     velocities[0] = velocities[1] = velocities[2] = 0.0;
        //     return;
        // }

        // for (int i = 0; i < 3; i++) {
        //     velocities[i] = pos[i] / std::abs(pos[max]);
        // }

    }

    // -----------------------------------------------------------------------
    // TF & local position callback
    // -----------------------------------------------------------------------
    void getvehicleLocalPosition(const px4_msgs::msg::VehicleLocalPosition msgLocal) {
        geometry_msgs::msg::TransformStamped t;
        geometry_msgs::msg::TransformStamped t_baseLink;
        try {
            t     = tf_buffer_->lookupTransform("camera_link", "base", tf2::TimePointZero);
            t_baseLink =tf_buffer_->lookupTransform("base", "camera_link", tf2::TimePointZero);
            ready = true;
        } catch (const tf2::TransformException& ex) {
            RCLCPP_INFO(this->get_logger(), "Tag henüz bulunamadi veya TF agaci eksik...");
            ready = false;
            return;
        }

        // Camera frame → Body frame (Z ekseni etrafında 90° döndür)
        tf2::Vector3 point_in_camera(
            t.transform.translation.x,
            t.transform.translation.y,
            t.transform.translation.z);
        tf2::Vector3 point_in_target(
            t_baseLink.transform.translation.x,
            t_baseLink.transform.translation.y,
            t_baseLink.transform.translation.z);
        tf2::Quaternion q_rot;
        q_rot.setRPY(0, 0, M_PI / 2.0);
        tf2::Vector3 point_in_body = tf2::quatRotate(q_rot, point_in_camera);
        if(this->tagRead){

            tagPosition.x           = point_in_body.x();
            tagPosition.y           = point_in_body.y();
            tagPosition.z           = point_in_body.z();
            tagPosition.position[0] = point_in_body.x();
            tagPosition.position[1] = point_in_body.y();
            tagPosition.position[2] = point_in_body.z();
                
            tagPositionEnuFrame.x           = point_in_target.x();
            tagPositionEnuFrame.y           = point_in_target.y();
            tagPositionEnuFrame.z           = point_in_target.z();
            tagPositionEnuFrame.position[0] = point_in_target.x();
            tagPositionEnuFrame.position[1] = point_in_target.y();
            tagPositionEnuFrame.position[2] = point_in_target.z();
            droneTargetLocation = tagPositionEnuFrame;
        }else{
            tagPosition = this->prevTagPosition;
            tagPositionEnuFrame = this->prevTagPositionEnuFame;
        }
        

        if(!firstTimeVehiclePosition ){
            vehicleLocalPosition.position.x = msgLocal.x;
            vehicleLocalPosition.position.y = msgLocal.y;
            vehicleLocalPosition.position.z = msgLocal.z;
            vehicleLocalPosition.heading    = msgLocal.heading;
            prevVehicleLocalPosition = vehicleLocalPosition;
            firstTimeVehiclePosition = !firstTimeVehiclePosition;
        }else{
            prevVehicleLocalPosition  = vehicleLocalPosition;
            vehicleLocalPosition.position.x = msgLocal.x;
            vehicleLocalPosition.position.y = msgLocal.y;
            vehicleLocalPosition.position.z = msgLocal.z;
            vehicleLocalPosition.heading    = msgLocal.heading;
        }

        
    }

private:

    //  set the target location of tag
    bool tagRead;

    // Sayaç
    int waitOneSecCounter = 0;

    // Mod
    SetpointState setpointState = VELOCITY;

    // PID çıkışı
    double velocityControl = 0.0;
    double setPointControl = 0.0;
    // PID kazanımları
    double k_p = 0.5, k_i = 0.1, k_d = 0.0;

    // PID state
    double error             = 0.0;
    double prevError         = 0.0;
    double integralAccumlation = 0.0;
    double integralLimit     = 5.0;   // windup sınırı (m/s cinsinden makul bir değer)

    // Kontrol parametreleri
    double maxVelocity    = 2.0;  // maksimum velocity komutu (m/s)

    // Zaman takibi
    rclcpp::Time lastTime;

    // TF
    std::unique_ptr<tf2_ros::Buffer>          tf_buffer_;
    std::shared_ptr<tf2_ros::TransformListener> tf_listener_;

    // Timer'lar
    rclcpp::TimerBase::SharedPtr timer_;
    rclcpp::TimerBase::SharedPtr timer_2;

    // Subscriber
    rclcpp::Subscription<px4_msgs::msg::VehicleLocalPosition>::SharedPtr localPositionSubcriber;
    rclcpp::Subscription<apriltag_msgs::msg::AprilTagDetectionArray>::SharedPtr apriltagDetectionsSubscriber;

    Position droneTargetLocation{};


    // State
    VehicleLocalPosition vehicleLocalPosition{};
    VehicleLocalPosition prevVehicleLocalPosition{};
    bool                 firstTimeVehiclePosition = false;
    Position             tagPosition{};
    Position             tagPositionEnuFrame{};
    bool                 ready = false;
    Position             prevTagPosition{};
    Position             prevTagPositionEnuFame{};
    // Publisher'lar
    rclcpp::Publisher<px4_msgs::msg::TrajectorySetpoint>::SharedPtr positionSetpointPublisher;
    rclcpp::Publisher<std_msgs::msg::Bool>::SharedPtr               offboardVelocityModePublisher;
};

int main(int argc, char* argv[]) {
    rclcpp::init(argc, argv);
    rclcpp::spin(std::make_shared<PIDControl>());
    rclcpp::shutdown();
    return 0;
}


