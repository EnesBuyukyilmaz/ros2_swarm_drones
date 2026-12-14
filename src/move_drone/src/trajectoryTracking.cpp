// Feedforward'lu trajectory tracking ornegi.
//
// Fikir: PX4'un position controller'i su sekilde calisir (NED, PositionControl.cpp):
//
//   vel_sp  = vel_ff  + Kp * (pos_sp - pos)          <- position loop (P)
//   acc_sp  = acc_ff  + Kv * (vel_sp - vel) + Ki*I   <- velocity loop (PID)
//   thrust  = m * (acc_sp + g)                       -> attitude + thrust setpoint
//
// TrajectorySetpoint mesajindaki uc alan tam olarak bu uc satira giriyor:
//   msg.position     -> pos_sp
//   msg.velocity     -> vel_ff  (position loop'un CIKTISINA EKLENIR, onun yerine gecmez)
//   msg.acceleration -> acc_ff  (velocity loop'un CIKTISINA EKLENIR)
//
// Yani feedforward "hatanin olusmasini beklemeden" kontrolcuye dogru cevabi pesin
// veriyor. Sadece position gonderirsen, drone'un hareket etmesi icin once pozisyon
// hatasinin buyumesi gerekir -> yoruneye gore surekli geriden gelirsin (lag).
// Velocity/acceleration ff verirsen P/PID terimlerine sadece "artik hata" kalir.
//
// NAN = "bu alani kullanma" demek. Hepsini NAN yaparsan o eksen serbest kalir.
//
// Demo: 8 seklinde (lemniscate) bir yorunge. Konum/hiz/ivme analitik turevlerle
// hesaplaniyor -> uculu birbiriyle TUTARLI olmak zorunda, yoksa feedforward
// kontrolcuyu yorungeden uzaklastirir.
//
//   ros2 run move_drone trajectory_tracking --ros-args -p use_feedforward:=false
// ile ff'i kapatip takip hatasini karsilastirabilirsin (log'a basiliyor).

#include <rclcpp/rclcpp.hpp>
#include <px4_msgs/msg/offboard_control_mode.hpp>
#include <px4_msgs/msg/trajectory_setpoint.hpp>
#include <px4_msgs/msg/vehicle_command.hpp>
#include <px4_msgs/msg/vehicle_local_position.hpp>
#include <px4_msgs/msg/vehicle_control_mode.hpp>

#include <cmath>
#include <limits>

using namespace std::chrono_literals;

static constexpr float NANF = std::numeric_limits<float>::quiet_NaN();

class TrajectoryTracker : public rclcpp::Node {
    public:
        TrajectoryTracker() : Node("trajectory_tracking") {
            this->declare_parameter<bool>("use_feedforward", true);
            this->declare_parameter<double>("radius", 5.0);       // [m]  8'in yarim genisligi
            this->declare_parameter<double>("period", 20.0);      // [s]  bir tur suresi
            this->declare_parameter<double>("altitude", 5.0);     // [m]  yerden yukseklik (pozitif)
            // MAV_SYS_ID. /uav_1/fmu/out/vehicle_status_v2 icindeki system_id ile AYNI olmali,
            // yoksa VehicleCommand'lar sessizce dusar (arm/offboard hic gerceklesmez).
            this->declare_parameter<int>("target_system", 1);

            useFeedforward = this->get_parameter("use_feedforward").as_bool();
            radius         = this->get_parameter("radius").as_double();
            omega          = 2.0 * M_PI / this->get_parameter("period").as_double();
            zSetpoint      = -this->get_parameter("altitude").as_double();  // NED -> yukari negatif
            targetSystem   = this->get_parameter("target_system").as_int();

            offboardPublisher = this->create_publisher<px4_msgs::msg::OffboardControlMode>(
                "/uav_1/fmu/in/offboard_control_mode", 10);
            trajectorySetpointPublisher = this->create_publisher<px4_msgs::msg::TrajectorySetpoint>(
                "/uav_1/fmu/in/trajectory_setpoint", 10);
            vehicleCommandPublisher = this->create_publisher<px4_msgs::msg::VehicleCommand>(
                "/uav_1/fmu/in/vehicle_command", 10);

            rclcpp::QoS px4Qos(10);
            px4Qos.best_effort().durability_volatile();
            // DIKKAT: bu PX4 surumunde topic "_v1" ekli. Eski ismi kullanirsan abonelik
            // sessizce bos kalir, localPosition sifir kalir ve takip hatasi diye
            // referansin kendisini loglarsin.
            localPositionSubscriber = this->create_subscription<px4_msgs::msg::VehicleLocalPosition>(
                "/uav_1/fmu/out/vehicle_local_position_v1", px4Qos,
                [this](const px4_msgs::msg::VehicleLocalPosition::SharedPtr msg) {
                    localPosition = *msg;
                    localPositionReceived = true;
                });

            controlModeSubscriber = this->create_subscription<px4_msgs::msg::VehicleControlMode>(
                "/uav_1/fmu/out/vehicle_control_mode", px4Qos,
                [this](const px4_msgs::msg::VehicleControlMode::SharedPtr msg) { controlMode = *msg; });

            // 50 Hz. PX4 offboard icin >2 Hz sart, ama yorunge takibinde 50-100 Hz kullan:
            // setpoint'ler arasi bosluk buyudukce feedforward'in anlami kalmaz.
            timer = this->create_wall_timer(20ms, std::bind(&TrajectoryTracker::loop, this));

            RCLCPP_INFO(this->get_logger(), "feedforward = %s", useFeedforward ? "ACIK" : "KAPALI");
        }

    private:
        void loop() {
            publishOffboardControlMode();

            // Mod komutunu TEK SEFER gonderme. PX4 o an hazir degilse (setpoint akisi
            // henuz taze sayilmiyorsa, ack kaybolursa) komut sessizce dusuyor ve bir daha
            // denenmiyor. Onay gelene kadar saniyede bir tekrarla.
            if (setpointCounter >= 10 && !controlMode.flag_control_offboard_enabled) {
                if (--modeRetryTicks <= 0) {
                    modeRetryTicks = 50;   // 1 s
                    publishVehicleCommand(px4_msgs::msg::VehicleCommand::VEHICLE_CMD_DO_SET_MODE, 1, 6);

                    if (!controlMode.flag_armed) {
                        publishVehicleCommand(px4_msgs::msg::VehicleCommand::VEHICLE_CMD_COMPONENT_ARM_DISARM, 1);
                    }
                    RCLCPP_INFO(this->get_logger(), "offboard bekleniyor... (komut tekrarlaniyor)");
                }

                // Offboard devreye girene kadar yorunge saatini baslatma, yoksa arac
                // hala loiter'dayken zaman ilerler ve gec baglandiginda yorungenin
                // ortasina isinlanmasi gerekir.
                publishHoldSetpoint();
                return;
            }

            if (setpointCounter < takeoffTicks) {
                // Once havalan: sabit nokta, hiz/ivme ff yok (yorunge yok, sadece pozisyon)
                publishHoldSetpoint();
                setpointCounter++;
                return;
            }

            const double t = (setpointCounter - takeoffTicks) * dt;
            publishTrajectorySetpoint(t);
            setpointCounter++;
        }

        void publishOffboardControlMode() {
            px4_msgs::msg::OffboardControlMode msg{};
            // En "ust" seviyede hangi kontrol dongusunden girdigini soyluyor.
            // position=true dedigin an PX4 position->velocity->acceleration zincirinin
            // tamamini calistirir; velocity/acceleration alanlari ff olarak icine girer.
            // Bu yuzden burada sadece position=true yeterli, digerlerini true yapma:
            // acceleration=true dersen PX4 pozisyon dongusunu tamamen atlar (saf ivme kontrolu).
            msg.position     = true;
            msg.velocity     = false;
            msg.acceleration = false;
            msg.attitude     = false;
            msg.body_rate    = false;
            msg.timestamp    = this->get_clock()->now().nanoseconds() / 1000;
            offboardPublisher->publish(msg);
        }

        void publishHoldSetpoint() {
            px4_msgs::msg::TrajectorySetpoint msg{};
            msg.position     = {0.0f, 0.0f, (float)zSetpoint};
            msg.velocity     = {NANF, NANF, NANF};   // NAN = ff yok
            msg.acceleration = {NANF, NANF, NANF};
            msg.yaw          = 0.0f;
            msg.timestamp    = this->get_clock()->now().nanoseconds() / 1000;
            trajectorySetpointPublisher->publish(msg);
        }

        // Yorunge: x(t) = R*sin(w t),  y(t) = R*sin(w t)*cos(w t) = R/2*sin(2 w t),  z = sabit
        // Hiz ve ivme bunun ANALITIK turevi. Isin tamami bu: r(t), r'(t), r''(t).
        void publishTrajectorySetpoint(double t) {
            const double s  = std::sin(omega * t);
            const double c  = std::cos(omega * t);
            const double s2 = std::sin(2.0 * omega * t);
            const double c2 = std::cos(2.0 * omega * t);

            // pozisyon [m]
            const double px = radius * s;
            const double py = 0.5 * radius * s2;

            // hiz = d/dt pozisyon [m/s]
            const double vx = radius * omega * c;
            const double vy = radius * omega * c2;

            // ivme = d/dt hiz [m/s^2]
            const double ax = -radius * omega * omega * s;
            const double ay = -2.0 * radius * omega * omega * s2;

            // burnu her zaman hareket yonune cevir (yaw da yorungeden turetiliyor)
            const double yaw     = std::atan2(vy, vx);
            const double yawRate = (vx * ay - vy * ax) / (vx * vx + vy * vy);

            px4_msgs::msg::TrajectorySetpoint msg{};
            msg.position = {(float)px, (float)py, (float)zSetpoint};

            if (useFeedforward) {
                msg.velocity     = {(float)vx, (float)vy, 0.0f};
                msg.acceleration = {(float)ax, (float)ay, 0.0f};
                msg.yawspeed     = (float)yawRate;
            } else {
                msg.velocity     = {NANF, NANF, NANF};
                msg.acceleration = {NANF, NANF, NANF};
                msg.yawspeed     = NANF;
            }

            msg.yaw       = (float)yaw;
            msg.timestamp = this->get_clock()->now().nanoseconds() / 1000;
            trajectorySetpointPublisher->publish(msg);

            logTrackingError(px, py);
            (void)c;
        }

        // ff acik/kapali farkini gormek icin: 1 Hz'de anlik takip hatasi
        void logTrackingError(double px, double py) {
            if (++logCounter < 50) return;
            logCounter = 0;

            // Bu iki kontrol olmadan log yalan soyler: veri gelmiyorsa ya da offboard
            // devrede degilse "hata" dedigin sey aslinda referansin buyuklugudur.
            if (!localPositionReceived) {
                RCLCPP_WARN(this->get_logger(), "vehicle_local_position gelmiyor - topic adi/QoS kontrol et");
                return;
            }
            if (!controlMode.flag_control_offboard_enabled) {
                RCLCPP_WARN(this->get_logger(), "offboard DEVREDE DEGIL - arac setpointleri takip etmiyor "
                                                "(target_system=%d dogru mu?)", targetSystem);
                return;
            }

            const double ex = px - localPosition.x;
            const double ey = py - localPosition.y;
            RCLCPP_INFO(this->get_logger(), "ff=%d  takip hatasi = %.2f m (ex=%.2f, ey=%.2f)",
                        (int)useFeedforward, std::sqrt(ex * ex + ey * ey), ex, ey);
        }

        void publishVehicleCommand(uint16_t command, float param1, float param2 = 0.0f) {
            px4_msgs::msg::VehicleCommand msg{};
            msg.param1           = param1;
            msg.param2           = param2;
            msg.command          = command;
            msg.target_system    = (uint8_t)targetSystem;
            msg.target_component = 1;
            msg.source_system    = 1;
            msg.source_component = 1;
            msg.from_external    = true;
            msg.timestamp        = this->get_clock()->now().nanoseconds() / 1000;
            vehicleCommandPublisher->publish(msg);
        }

        static constexpr double dt = 0.02;          // 50 Hz
        static constexpr int takeoffTicks = 500;    // 10 s hover, sonra yorunge

        bool useFeedforward = true;
        double radius = 5.0;
        double omega = 0.0;
        double zSetpoint = -5.0;
        int setpointCounter = 0;
        int logCounter = 0;
        int modeRetryTicks = 0;

        int targetSystem = 1;
        bool localPositionReceived = false;
        px4_msgs::msg::VehicleLocalPosition localPosition{};
        px4_msgs::msg::VehicleControlMode controlMode{};

        rclcpp::TimerBase::SharedPtr timer;
        rclcpp::Subscription<px4_msgs::msg::VehicleControlMode>::SharedPtr controlModeSubscriber;
        rclcpp::Publisher<px4_msgs::msg::OffboardControlMode>::SharedPtr offboardPublisher;
        rclcpp::Publisher<px4_msgs::msg::TrajectorySetpoint>::SharedPtr trajectorySetpointPublisher;
        rclcpp::Publisher<px4_msgs::msg::VehicleCommand>::SharedPtr vehicleCommandPublisher;
        rclcpp::Subscription<px4_msgs::msg::VehicleLocalPosition>::SharedPtr localPositionSubscriber;
};

int main(int argc, char *argv[]) {
    rclcpp::init(argc, argv);
    rclcpp::spin(std::make_shared<TrajectoryTracker>());
    rclcpp::shutdown();
    return 0;
}
