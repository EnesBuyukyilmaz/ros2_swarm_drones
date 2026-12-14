// Drone'un TF zincirini UGV'nin TF alanina (/a200_0000/tf) yayinlar.
//
// Eksik olan halkalar buydu:
//   x500/odom -> x500/base_link     (PX4 odometrisinden, burada uretilir)
//   x500/base_link -> <kamera>      (statik montaj, burada uretilir)
//   <kamera> -> landing_pad_link    (apriltag_node zaten yayinliyor)
//
// Frame adlari x500/ ile prefixlenir; UGV tarafi prefixsiz (map, odom,
// base_link) kullandigi icin ayni topic'te cakisma olmaz.
//
// PX4 NED/FRD, ROS ENU/FLU kullanir. Iki ayri donusum gerekir:
//   pozisyon/hiz : NED -> ENU  (x=y, y=x, z=-z)
//   oryantasyon  : q_enu = q_NED_ENU * q_px4 * q_FRD_FLU
//
// Calistirma (launch icinde /tf -> /a200_0000/tf remap edilir):
//   ros2 run move_drone drone_tf_publisher --ros-args
//     -r /tf:=/a200_0000/tf -r /tf_static:=/a200_0000/tf_static

#include <cmath>
#include <memory>
#include <string>

#include "geometry_msgs/msg/transform_stamped.hpp"
#include "px4_msgs/msg/vehicle_global_position.hpp"
#include "px4_msgs/msg/vehicle_odometry.hpp"
#include "rclcpp/rclcpp.hpp"
#include "tf2/LinearMath/Quaternion.h"
#include "tf2_ros/static_transform_broadcaster.h"
#include "tf2_ros/transform_broadcaster.h"

namespace move_drone
{

class DroneTfPublisher : public rclcpp::Node
{
public:
  DroneTfPublisher()
  : Node("drone_tf_publisher")
  {
    odom_frame_ = declare_parameter<std::string>("odom_frame", "x500/odom");
    base_frame_ = declare_parameter<std::string>("base_frame", "x500/base_link");
    // apriltag_node'un parent frame'i: camera_info'daki header.frame_id.
    // Gazebo'dan geldigi icin `ros2 topic echo /x500/camera_info --once` ile
    // dogrulanmalidir; yanlissa zincir kopar.
    // gimbal/model.sdf'te <gz_frame_id>camera_link</gz_frame_id> yazili, yani
    // camera_info prefixsiz "camera_link" bildirir. Prefix eklenemez.
    camera_frame_ = declare_parameter<std::string>("camera_frame", "camera_link");

    // Kameranin govdeye gore montaji [x, y, z, roll, pitch, yaw] (FLU).
    // Modellerden hesaplandi: x500_gimbal include pose (0 0 0.26 yaw 3.14) ile
    // gimbal sensor pose (-0.0412 0 -0.162 yaw 3.14) bileskesi.
    // UYARI: bu deger yalnizca gimbal eklemleri sifirdayken gecerlidir.
    // cgo3 gimbal'i 3 eksenli ve hareketli; kamera egildiginde bu transform
    // yanlislanir ve tag pozu sistematik kayar.
    const auto mount = declare_parameter<std::vector<double>>(
      "camera_mount", {0.0412, 0.0, 0.098, 0.0, 0.0, 0.0});

    tf_broadcaster_ = std::make_unique<tf2_ros::TransformBroadcaster>(*this);
    static_broadcaster_ = std::make_unique<tf2_ros::StaticTransformBroadcaster>(*this);

    publishCameraMount(mount);

    // PX4 topic'leri best_effort yayinlar; QoS eslesmezse mesaj gelmez.
    rclcpp::QoS qos(rclcpp::KeepLast(5));
    qos.best_effort().durability_volatile();

    // PX4_UXRCE_DDS_NS=uav_1 oldugu icin topic'ler /uav_1/ altinda.
    const auto px4_ns = declare_parameter<std::string>("px4_namespace", "/uav_1");
    const std::string odom_topic = px4_ns + "/fmu/out/vehicle_odometry";

    odom_sub_ = create_subscription<px4_msgs::msg::VehicleOdometry>(
      odom_topic, qos,
      std::bind(&DroneTfPublisher::onOdometry, this, std::placeholders::_1));

    RCLCPP_INFO(get_logger(), "Odometri kaynagi: %s", odom_topic.c_str());

    // map -> x500/odom koprusu. map origin'i baylands datum'u (navsat_transform
    // ile sabitlendi); drone'un lat/lon'u ayni datum'dan gecirilince map'teki
    // yeri bulunur. PX4 NED'i gercek kuzeye hizali, map de ENU/kuzey hizali
    // oldugu icin aralarinda DONME YOK -- sadece oteleme cozulur.
    map_frame_ = declare_parameter<std::string>("map_frame", "map");
    datum_lat_ = declare_parameter<double>("datum_lat", 37.412173071650805);
    datum_lon_ = declare_parameter<double>("datum_lon", -121.998878727967);
    // Koprunun guncellenme orani; GPS gurultusunun TF agacina girmemesi icin
    // dusuk tutulur. 0 verilirse ilk gecerli fix'ten sonra sabitlenir.
    bridge_alpha_ = declare_parameter<double>("bridge_alpha", 0.02);

    gps_sub_ = create_subscription<px4_msgs::msg::VehicleGlobalPosition>(
      px4_ns + "/fmu/out/vehicle_global_position", qos,
      std::bind(&DroneTfPublisher::onGlobalPosition, this, std::placeholders::_1));

    RCLCPP_INFO(get_logger(), "%s -> %s -> %s zinciri yayinlaniyor.",
      odom_frame_.c_str(), base_frame_.c_str(), camera_frame_.c_str());
  }

private:
  void publishCameraMount(const std::vector<double> & mount)
  {
    if (mount.size() != 6) {
      RCLCPP_ERROR(get_logger(), "camera_mount 6 elemanli olmali, %zu geldi.", mount.size());
      return;
    }

    geometry_msgs::msg::TransformStamped tf;
    tf.header.stamp = now();
    tf.header.frame_id = base_frame_;
    tf.child_frame_id = camera_frame_;
    tf.transform.translation.x = mount[0];
    tf.transform.translation.y = mount[1];
    tf.transform.translation.z = mount[2];

    tf2::Quaternion q;
    q.setRPY(mount[3], mount[4], mount[5]);
    tf.transform.rotation.x = q.x();
    tf.transform.rotation.y = q.y();
    tf.transform.rotation.z = q.z();
    tf.transform.rotation.w = q.w();

    static_broadcaster_->sendTransform(tf);
  }

  // Lat/lon -> datum'a gore yerel ENU metre (gps_to_xy.py ile ayni matematik).
  static void llToEnu(
    double lat, double lon, double lat0, double lon0, double & east, double & north)
  {
    constexpr double kA = 6378137.0;                  // WGS-84 buyuk yari eksen
    constexpr double kF = 1.0 / 298.257223563;
    constexpr double kE2 = kF * (2.0 - kF);

    const double lat0_rad = lat0 * M_PI / 180.0;
    const double sin_lat0 = std::sin(lat0_rad);
    const double denom = 1.0 - kE2 * sin_lat0 * sin_lat0;

    const double r_meridian = kA * (1.0 - kE2) / std::pow(denom, 1.5);
    const double r_normal = kA / std::sqrt(denom);

    north = (lat - lat0) * M_PI / 180.0 * r_meridian;
    east = (lon - lon0) * M_PI / 180.0 * r_normal * std::cos(lat0_rad);
  }

  void onGlobalPosition(const px4_msgs::msg::VehicleGlobalPosition::SharedPtr msg)
  {
    if (!std::isfinite(msg->lat) || !std::isfinite(msg->lon) || !have_odom_) {
      return;
    }

    double east = 0.0, north = 0.0;
    llToEnu(msg->lat, msg->lon, datum_lat_, datum_lon_, east, north);

    // map -> base_link (GPS) ile odom -> base_link (PX4) farki koprudur.
    const double bx = east - odom_pos_[0];
    const double by = north - odom_pos_[1];
    const double bz = static_cast<double>(msg->alt) - alt0_ - odom_pos_[2];

    if (!bridge_valid_) {
      bridge_[0] = bx; bridge_[1] = by; bridge_[2] = bz;
      alt0_ = static_cast<double>(msg->alt) - odom_pos_[2];
      bridge_valid_ = true;
      RCLCPP_INFO(get_logger(), "%s -> %s koprusu kuruldu: [%.2f, %.2f, %.2f]",
        map_frame_.c_str(), odom_frame_.c_str(), bridge_[0], bridge_[1], bridge_[2]);
    } else if (bridge_alpha_ > 0.0) {
      // Dusuk gecirgen filtre: GPS gurultusu TF agacini titretmesin.
      bridge_[0] += bridge_alpha_ * (bx - bridge_[0]);
      bridge_[1] += bridge_alpha_ * (by - bridge_[1]);
      bridge_[2] += bridge_alpha_ * (bz - bridge_[2]);
    }

    geometry_msgs::msg::TransformStamped tf;
    tf.header.stamp = now();
    tf.header.frame_id = map_frame_;
    tf.child_frame_id = odom_frame_;
    tf.transform.translation.x = bridge_[0];
    tf.transform.translation.y = bridge_[1];
    tf.transform.translation.z = bridge_[2];
    tf.transform.rotation.w = 1.0;   // map ve odom ayni yone bakiyor
    tf_broadcaster_->sendTransform(tf);
  }

  void onOdometry(const px4_msgs::msg::VehicleOdometry::SharedPtr msg)
  {
    if (std::isnan(msg->position[0]) || std::isnan(msg->q[0])) {
      return;  // PX4 henuz gecerli kestirim uretmiyor
    }

    if (msg->reset_counter != last_reset_counter_) {
      RCLCPP_WARN(get_logger(), "PX4 EKF reset (%u -> %u); odom origin kaydi.",
        last_reset_counter_, msg->reset_counter);
      last_reset_counter_ = msg->reset_counter;
    }

    geometry_msgs::msg::TransformStamped tf;
    tf.header.stamp = now();
    tf.header.frame_id = odom_frame_;
    tf.child_frame_id = base_frame_;

    // NED -> ENU
    tf.transform.translation.x = msg->position[1];
    tf.transform.translation.y = msg->position[0];
    tf.transform.translation.z = -msg->position[2];

    // PX4 quaternion sirasi (w, x, y, z); tf2 (x, y, z, w)
    const tf2::Quaternion q_px4(msg->q[1], msg->q[2], msg->q[3], msg->q[0]);

    // NED->ENU: z ekseninde 90, ardindan x ekseninde 180 derece
    static const tf2::Quaternion kNedToEnu(M_SQRT1_2, M_SQRT1_2, 0.0, 0.0);
    // FRD->FLU: x ekseninde 180 derece
    static const tf2::Quaternion kFrdToFlu(1.0, 0.0, 0.0, 0.0);

    tf2::Quaternion q_enu = kNedToEnu * q_px4 * kFrdToFlu;
    q_enu.normalize();

    tf.transform.rotation.x = q_enu.x();
    tf.transform.rotation.y = q_enu.y();
    tf.transform.rotation.z = q_enu.z();
    tf.transform.rotation.w = q_enu.w();

    tf_broadcaster_->sendTransform(tf);

    // Kopru hesabinda kullanilmak uzere ENU pozisyonu sakla.
    odom_pos_[0] = tf.transform.translation.x;
    odom_pos_[1] = tf.transform.translation.y;
    odom_pos_[2] = tf.transform.translation.z;
    have_odom_ = true;
  }

  rclcpp::Subscription<px4_msgs::msg::VehicleOdometry>::SharedPtr odom_sub_;
  rclcpp::Subscription<px4_msgs::msg::VehicleGlobalPosition>::SharedPtr gps_sub_;
  std::unique_ptr<tf2_ros::TransformBroadcaster> tf_broadcaster_;
  std::unique_ptr<tf2_ros::StaticTransformBroadcaster> static_broadcaster_;

  std::string odom_frame_;
  std::string base_frame_;
  std::string camera_frame_;
  std::string map_frame_;
  uint8_t last_reset_counter_{0};

  double datum_lat_{0.0};
  double datum_lon_{0.0};
  double bridge_alpha_{0.02};
  double bridge_[3]{0.0, 0.0, 0.0};
  double odom_pos_[3]{0.0, 0.0, 0.0};
  double alt0_{0.0};
  bool bridge_valid_{false};
  bool have_odom_{false};
};

}  // namespace move_drone

int main(int argc, char ** argv)
{
  rclcpp::init(argc, argv);
  rclcpp::spin(std::make_shared<move_drone::DroneTfPublisher>());
  rclcpp::shutdown();
  return 0;
}
