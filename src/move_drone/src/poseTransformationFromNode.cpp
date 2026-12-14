#include <chrono>
#include <memory>
#include <cmath>

#include "rclcpp/rclcpp.hpp"
#include "tf2_ros/transform_listener.h"
#include "tf2_ros/buffer.h"
#include "tf2/LinearMath/Quaternion.h"
#include "tf2/LinearMath/Matrix3x3.h"
#include "geometry_msgs/msg/transform_stamped.hpp"

using namespace std::chrono_literals;

class TfPoseCalculator : public rclcpp::Node
{
public:
  TfPoseCalculator() : Node("tf_pose_calculator")
  {
    // 1. Buffer ve Listener'ı oluştur
    tf_buffer_ = std::make_unique<tf2_ros::Buffer>(this->get_clock());
    tf_listener_ = std::make_shared<tf2_ros::TransformListener>(*tf_buffer_);

    // 2. Her 0.5 saniyede bir TF ağacını kontrol et
    timer_ = this->create_wall_timer(
      500ms, std::bind(&TfPoseCalculator::calculate_pose, this));
  }

private:
  void calculate_pose()
  {
    geometry_msgs::msg::TransformStamped t;

    try {
      // 3. İki link ('camera_link' ve 'base_tag') arasındaki dönüşümü çek
      t = tf_buffer_->lookupTransform("camera_link", "base_tag", tf2::TimePointZero);
    } catch (const tf2::TransformException & ex) {
      RCLCPP_INFO(this->get_logger(), "Tag henüz bulunamadi veya TF agaci eksik...");
      return;
    }

    // 4. Konum (Translation) Bilgilerini Al
    double x = t.transform.translation.x;
    double y = t.transform.translation.y;
    double z = t.transform.translation.z;

    // 5. Yönelim (Rotation) Quaternion'unu al ve RPY'ye (Euler) çevir
    tf2::Quaternion q(
      t.transform.rotation.x,
      t.transform.rotation.y,
      t.transform.rotation.z,
      t.transform.rotation.w);

    tf2::Matrix3x3 m(q);
    double roll, pitch, yaw;
    m.getRPY(roll, pitch, yaw); // Radyan cinsinden verir

    // Dereceye çevirip ekrana yazdır
    double r_deg = roll * 180.0 / M_PI;
    double p_deg = pitch * 180.0 / M_PI;
    double y_deg = yaw * 180.0 / M_PI;

    RCLCPP_INFO(this->get_logger(), 
                "\nMesafe -> X: %.2fm, Y: %.2fm, Z: %.2fm\nAçılar -> Roll: %.1f°, Pitch: %.1f°, Yaw: %.1f°", 
                x, y, z, r_deg, p_deg, y_deg);
  }

  std::unique_ptr<tf2_ros::Buffer> tf_buffer_;
  std::shared_ptr<tf2_ros::TransformListener> tf_listener_;
  rclcpp::TimerBase::SharedPtr timer_;
};

int main(int argc, char * argv[])
{
  rclcpp::init(argc, argv);
  rclcpp::spin(std::make_shared<TfPoseCalculator>());
  rclcpp::shutdown();
  return 0;
}