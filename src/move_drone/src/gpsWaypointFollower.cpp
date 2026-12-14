// GPS waypoint'lerini okur, map frame'ine cevirir ve navigate_through_poses
// action'ina gonderir. Robot ara noktalarda durmadan hepsinden gecer.
//
// Yaw degerleri waypoint dosyasindaki alandan degil, ardisik noktalarin
// yonunden hesaplanir; dosyadaki 0.0 degerleri robotu yanlis yone dondururdu.

#include <cmath>
#include <memory>
#include <string>
#include <vector>

#include "nav2_msgs/action/navigate_through_poses.hpp"
#include "rclcpp/rclcpp.hpp"
#include "rclcpp_action/rclcpp_action.hpp"
#include "std_msgs/msg/string.hpp"
#include "yaml-cpp/yaml.h"

namespace move_drone
{

using NavigateThroughPoses = nav2_msgs::action::NavigateThroughPoses;

// WGS-84
constexpr double kSemiMajor = 6378137.0;
constexpr double kFlattening = 1.0 / 298.257223563;
constexpr double kEccSq = kFlattening * (2.0 - kFlattening);

struct Waypoint
{
  double x;
  double y;
  double yaw;
};

class GpsWaypointFollower : public rclcpp::Node
{
public:
  GpsWaypointFollower()
  : Node("gps_waypoint_follower")
  {
    waypoints_file_ = declare_parameter<std::string>(
      "waypoints_file", "/home/enes/gps_waypoints.yaml");
    // baylands world origin; dual_ekf_navsat_params.yaml icindeki datum ile ayni olmali
    datum_lat_ = declare_parameter<double>("datum_lat", 37.412173071650805);
    datum_lon_ = declare_parameter<double>("datum_lon", -121.998878727967);
    frame_id_ = declare_parameter<std::string>("frame_id", "map");
    // controller_server'daki plugin adi: FollowPath veya FollowPathPrecise.
    // Calisirken degistirilebilir; BT'deki ControllerSelector node'u topic'ten okur.
    controller_id_ = declare_parameter<std::string>("controller_id", "FollowPath");

    client_ = rclcpp_action::create_client<NavigateThroughPoses>(
      this, "navigate_through_poses");

    // ControllerSelector gec baglanabilir; transient_local ile son deger korunur.
    controller_pub_ = create_publisher<std_msgs::msg::String>(
      "controller_selector", rclcpp::QoS(1).transient_local());

    param_callback_ = add_on_set_parameters_callback(
      [this](const std::vector<rclcpp::Parameter> & params) {
        rcl_interfaces::msg::SetParametersResult result;
        result.successful = true;
        for (const auto & p : params) {
          if (p.get_name() == "controller_id") {
            controller_id_ = p.as_string();
            publishController();
            RCLCPP_INFO(get_logger(), "Controller degisti: %s", controller_id_.c_str());
          }
        }
        return result;
      });
  }

  bool run()
  {
    std::vector<Waypoint> waypoints;
    if (!loadWaypoints(waypoints)) {
      return false;
    }

    for (size_t i = 0; i < waypoints.size(); ++i) {
      RCLCPP_INFO(get_logger(), "%zu  x=%7.2f  y=%7.2f  yaw=%6.1f deg",
        i, waypoints[i].x, waypoints[i].y, waypoints[i].yaw * 180.0 / M_PI);
    }

    if (!client_->wait_for_action_server(std::chrono::seconds(10))) {
      RCLCPP_ERROR(get_logger(), "navigate_through_poses action server bulunamadi.");
      return false;
    }

    publishController();
    return sendGoal(waypoints);
  }

private:
  void publishController()
  {
    std_msgs::msg::String msg;
    msg.data = controller_id_;
    controller_pub_->publish(msg);
    RCLCPP_INFO(get_logger(), "Controller secildi: %s", controller_id_.c_str());
  }

  // Kucuk mesafeler icin duzlemsel ENU yaklasimi; birkac km'ye kadar cm hassasiyet.
  void toEnu(double lat, double lon, double & east, double & north) const
  {
    const double lat0 = datum_lat_ * M_PI / 180.0;
    const double sin_lat0 = std::sin(lat0);
    const double denom = 1.0 - kEccSq * sin_lat0 * sin_lat0;

    const double r_meridian = kSemiMajor * (1.0 - kEccSq) / std::pow(denom, 1.5);
    const double r_normal = kSemiMajor / std::sqrt(denom);

    north = (lat - datum_lat_) * M_PI / 180.0 * r_meridian;
    east = (lon - datum_lon_) * M_PI / 180.0 * r_normal * std::cos(lat0);
  }

  bool loadWaypoints(std::vector<Waypoint> & out) const
  {
    YAML::Node root;
    try {
      root = YAML::LoadFile(waypoints_file_);
    } catch (const std::exception & e) {
      RCLCPP_ERROR(get_logger(), "Waypoint dosyasi okunamadi: %s", e.what());
      return false;
    }

    const YAML::Node & list = root["waypoints"];
    if (!list || list.size() < 2) {
      RCLCPP_ERROR(get_logger(), "En az 2 waypoint gerekli.");
      return false;
    }

    for (const auto & wp : list) {
      double x = 0.0;
      double y = 0.0;
      toEnu(wp["latitude"].as<double>(), wp["longitude"].as<double>(), x, y);
      out.push_back({x, y, 0.0});
    }

    // Yaw: her nokta bir sonrakine bakar, son nokta oncekinin yonunu korur.
    for (size_t i = 0; i + 1 < out.size(); ++i) {
      out[i].yaw = std::atan2(out[i + 1].y - out[i].y, out[i + 1].x - out[i].x);
    }
    out.back().yaw = out[out.size() - 2].yaw;

    return true;
  }

  bool sendGoal(const std::vector<Waypoint> & waypoints)
  {
    NavigateThroughPoses::Goal goal;
    goal.poses.reserve(waypoints.size());

    for (const auto & wp : waypoints) {
      geometry_msgs::msg::PoseStamped pose;
      pose.header.frame_id = frame_id_;
      pose.header.stamp = now();
      pose.pose.position.x = wp.x;
      pose.pose.position.y = wp.y;
      pose.pose.orientation.z = std::sin(wp.yaw / 2.0);
      pose.pose.orientation.w = std::cos(wp.yaw / 2.0);
      goal.poses.push_back(pose);
    }

    RCLCPP_INFO(get_logger(), "%zu waypoint gonderiliyor.", goal.poses.size());

    auto goal_future = client_->async_send_goal(goal);
    if (rclcpp::spin_until_future_complete(shared_from_this(), goal_future) !=
      rclcpp::FutureReturnCode::SUCCESS)
    {
      RCLCPP_ERROR(get_logger(), "Goal gonderilemedi.");
      return false;
    }

    auto handle = goal_future.get();
    if (!handle) {
      RCLCPP_ERROR(get_logger(), "Goal reddedildi.");
      return false;
    }

    RCLCPP_INFO(get_logger(), "Goal kabul edildi, robot hareket ediyor.");

    auto result_future = client_->async_get_result(handle);
    if (rclcpp::spin_until_future_complete(shared_from_this(), result_future) !=
      rclcpp::FutureReturnCode::SUCCESS)
    {
      RCLCPP_ERROR(get_logger(), "Sonuc alinamadi.");
      return false;
    }

    const auto result = result_future.get();
    if (result.code != rclcpp_action::ResultCode::SUCCEEDED) {
      RCLCPP_ERROR(get_logger(), "Navigasyon basarisiz, error_code=%u",
        result.result->error_code);
      return false;
    }

    RCLCPP_INFO(get_logger(), "Tum waypoint'ler tamamlandi.");
    return true;
  }

  rclcpp_action::Client<NavigateThroughPoses>::SharedPtr client_;
  rclcpp::Publisher<std_msgs::msg::String>::SharedPtr controller_pub_;
  OnSetParametersCallbackHandle::SharedPtr param_callback_;

  std::string waypoints_file_;
  std::string frame_id_;
  std::string controller_id_;
  double datum_lat_;
  double datum_lon_;
};

}  // namespace move_drone

int main(int argc, char ** argv)
{
  rclcpp::init(argc, argv);
  auto node = std::make_shared<move_drone::GpsWaypointFollower>();
  const bool ok = node->run();
  rclcpp::shutdown();
  return ok ? 0 : 1;
}
