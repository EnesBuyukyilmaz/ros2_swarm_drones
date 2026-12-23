// formation_agent: surudeki bir drone'un formasyon kontrolcusu.
// MATLAB karsiligi: formation.agentStep (+ formation.cbfVelocity). Mantik birebir aynidir.
//
// Her drone'da bir tane calisir (uav_<id>).
//   Lider   : waypoint rotasini (koseleri yayla yuvarlatilmis) izler ya da ('ugv')
//             UGV'nin GPS'ine yonelir, yaklasinca UGV'nin ustundeki gozlem noktasina alcalir.
//   Takipci : dinledigi komsularinin ('parents': lidere bir adim daha yakin
//             olanlar) formasyona gore durumlarinin ortalamasi + kendi slot
//             ofseti = hedef. Yakinlasan drone'lara karsi kendi hizini CBF ile
//             suzer; lider kacmaz.
// PX4'e offboard HIZ modu: hiz setpoint'i + ivme ileri beslemesi. Konum dongusu
// bu node'da (kpos, PX4'un MPC_XY_P'si ile ayni), hiz dongusu PX4'te.
//
// Paylasim : /swarm/uav_<id>/state (swarm_interfaces/SwarmState), 50 Hz
// Olaylar  : /swarm/event (std_msgs/String): lider "route_start x y L T" ve "route_done"
// Dinleme  : formasyon icin 'parents', carpisma onleme icin 'peers'
// Ortak frame: Gazebo dunyasi ENU (datum = world spherical_coordinates);
//   her PX4'un yerel orijini ref_lat/ref_lon/ref_alt ile bu frame'e tasinir.
//
// Komutlar (std_msgs/String, /swarm/command, herkese):
//   takeoff      offboard + arm, bulundugu yerde 'altitude' irtifaya cik
//   formation    takipciler formasyona girer; lider bulundugu noktada bekler
//   go           lider rotaya baslar (takipciler onu izler)
//   ugv          lider UGV'nin GPS'ine yonelir (ugv_fix_topic); takipciler formasyonda
//                seyir irtifasinda kalir. UGV'ye descend_distance'tan yakinken lider UGV'nin
//                observe_height ustune, observe_offset_right sagina alcalir (tag kameraya girer).
//   ugv eskort   ayni, ama lider alcalmaz: suru UGV'ye seyir irtifasinda eslik eder
//   inis <id> <ileri> <sol> [yukseklik]
//                uav_<id> formasyondan ayrilir (SOLO): hedefi UGV'nin GPS'i + UGV'nin yonune gore
//                (ileri, sol) [m] (takipci UGV'nin lidere gore yeri), oraya en fazla approach_speed
//                ile yaklasir, descend_distance'tan yakinken UGV'nin 'yukseklik' (varsayilan
//                observe_height) ustune alcalir. Seyir katmanindan once dikey ayrilir (yakindayken
//                4 m inmeden yatay gitmez), diger drone'lara CBF ile yol verir. Ayni komut yeni
//                yukseklikle tekrar gelirse yalnizca hedef yukseklik degisir (sirada bekleme).
//                Kalanlar onu suruden cikarir (lider ise yeni lider secer, bkz. asagida).
//   shape <ad>   formasyon sekli: V | line | column | circle
//   hold         herkes bulundugu yerde havada sabit
//   home         herkes kalkis noktasinin ustune doner; irtifalar numaraya gore home_climb
//                kadar kademeli (cakismasin diye), sonra 'land' ile oraya dikey iner
//   home suru    formasyondakiler SURU HALINDE doner: lider kendi kalkis noktasinin ustune (seyir
//                irtifasinda, approach_speed ile) gider, takipciler formasyonda izler; 'land' ile
//                formasyon sekli bozulmadan dikey inilir. Formasyonda olmayanlar yok sayar.
//   suru_bekle   formasyondakiler UGV takibini / rotayi / eve donusu birakir; lider bulundugu yerde seyir
//                irtifasinda durur, takipciler formasyonda (eve donusten once herkes suruye katilsin diye)
//   land         PX4 Land
//
//   ros2 topic pub --once /swarm/command std_msgs/msg/String "{data: takeoff}"
//
// Devir (/swarm/handover, std_msgs/String "uav_<id>"): o drone'un agent'i PX4'e setpoint
// gondermeyi birakir (durumunu yayinlamaya devam eder) ve komutlari yok sayar; ayni mesajla
// swarm_mode'daki drone_mission devralip inisi yapar.
// Lider secimi: devredilen drone suruden cikar. Lider cikarsa kalanlar kendi aralarinda yeni
// lider secer; her agent ayni kurali ayni verilerle (formasyonun ideal slotlari) uygular, ayrica
// mesajlasma gerekmez: yeni lider = eski liderin yerine en yakin slottaki drone (esitlikte kucuk
// numara). Kalanlar yeni formasyonun slotlarina en az yer degistirecek sekilde dagitilir, graf
// ('graph') yeniden kurulur. Yeni lider UGV takibini seyir irtifasinda (alcalmadan) surdurur.
// DIKKAT: drone_mission'i swarm_mode olmadan ayni drone icin birlikte calistirmayin.

#include <algorithm>
#include <array>
#include <cctype>
#include <cstdio>
#include <cstdlib>
#include <chrono>
#include <cmath>
#include <limits>
#include <map>
#include <set>
#include <memory>
#include <optional>
#include <sstream>
#include <string>
#include <vector>

#include "px4_msgs/msg/offboard_control_mode.hpp"
#include "px4_msgs/msg/trajectory_setpoint.hpp"
#include "px4_msgs/msg/vehicle_command.hpp"
#include "px4_msgs/msg/vehicle_control_mode.hpp"
#include "px4_msgs/msg/vehicle_local_position.hpp"
#include "px4_msgs/msg/vehicle_status.hpp"
#include "rclcpp/rclcpp.hpp"
#include "move_drone/engel.hpp"
#include "rosgraph_msgs/msg/clock.hpp"
#include "nav_msgs/msg/odometry.hpp"
#include "sensor_msgs/msg/laser_scan.hpp"
#include "sensor_msgs/msg/nav_sat_fix.hpp"
#include "std_msgs/msg/string.hpp"
#include "swarm_interfaces/msg/swarm_state.hpp"

using namespace std::chrono_literals;

namespace move_drone
{

using px4_msgs::msg::OffboardControlMode;
using px4_msgs::msg::TrajectorySetpoint;
using px4_msgs::msg::VehicleCommand;
using px4_msgs::msg::VehicleControlMode;
using px4_msgs::msg::VehicleLocalPosition;
using px4_msgs::msg::VehicleStatus;
using swarm_interfaces::msg::SwarmState;

using Vec3 = std::array<double, 3>;

// ---- kucuk vektor yardimcilari ----------------------------------------------
static Vec3 add(const Vec3 & a, const Vec3 & b) {return {a[0] + b[0], a[1] + b[1], a[2] + b[2]};}
static Vec3 sub(const Vec3 & a, const Vec3 & b) {return {a[0] - b[0], a[1] - b[1], a[2] - b[2]};}
static Vec3 mul(const Vec3 & a, double k) {return {a[0] * k, a[1] * k, a[2] * k};}
static double dot(const Vec3 & a, const Vec3 & b) {return a[0] * b[0] + a[1] * b[1] + a[2] * b[2];}
static double norm(const Vec3 & a) {return std::sqrt(dot(a, a));}
static Vec3 fromMsg(const geometry_msgs::msg::Vector3 & m) {return {m.x, m.y, m.z};}
static geometry_msgs::msg::Vector3 toMsg(const Vec3 & a)
{
  geometry_msgs::msg::Vector3 m;
  m.x = a[0];  m.y = a[1];  m.z = a[2];
  return m;
}
static double wrapPi(double a) {return std::atan2(std::sin(a), std::cos(a));}

// Formasyon slotlari, govde frame'inde (x ileri, y sol) [m]; MATLAB: formation.shapeOffsets
static std::vector<Vec3> shapeSlots(const std::string & name, int N, double s)
{
  std::vector<Vec3> D(N, Vec3{0.0, 0.0, 0.0});
  if (name == "v") {
    for (int k = 2; k <= N; ++k) {
      const int a = k / 2;
      const int side = (k % 2 == 0) ? 1 : -1;            // 2,4,.. sol; 3,5,.. sag
      D[k - 1] = {-a * s, side * a * s, 0.0};
    }
  } else if (name == "line") {
    for (int k = 1; k <= N; ++k) {
      D[k - 1] = {0.0, ((N + 1) / 2.0 - k) * s, 0.0};
    }
  } else if (name == "column") {
    for (int k = 1; k <= N; ++k) {
      D[k - 1] = {-(k - 1) * s, 0.0, 0.0};
    }
  } else if (name == "circle") {
    const double R = s / (2.0 * std::sin(M_PI / N));
    for (int k = 1; k <= N; ++k) {
      const double th = 2.0 * M_PI * (k - 1) / N;
      D[k - 1] = {R * std::cos(th), R * std::sin(th), 0.0};
    }
  }
  return D;
}

// Waypoint'lerden koseleri R yaricapli yaylarla yuvarlatilmis rota (2B, ds aralikli)
// MATLAB: formation.waypointPath
static std::vector<std::array<double, 2>> roundedRoute(
  const std::vector<std::array<double, 2>> & W, double R, double ds)
{
  std::vector<std::array<double, 2>> pts{W.front()};
  auto segment = [&](std::array<double, 2> p, std::array<double, 2> q) {
      const double L = std::hypot(q[0] - p[0], q[1] - p[1]);
      const int n = std::max(1, static_cast<int>(std::ceil(L / ds)));
      for (int i = 1; i <= n; ++i) {
        pts.push_back({p[0] + (q[0] - p[0]) * i / n, p[1] + (q[1] - p[1]) * i / n});
      }
    };
  std::array<double, 2> cur = W.front();
  for (size_t k = 1; k + 1 < W.size(); ++k) {
    double ax = W[k][0] - W[k - 1][0], ay = W[k][1] - W[k - 1][1];
    double bx = W[k + 1][0] - W[k][0], by = W[k + 1][1] - W[k][1];
    const double La = std::hypot(ax, ay), Lb = std::hypot(bx, by);
    ax /= La;  ay /= La;  bx /= Lb;  by /= Lb;
    const double th = std::acos(std::clamp(ax * bx + ay * by, -1.0, 1.0));
    if (th < 1e-6) {continue;}
    const double tl = std::min({R * std::tan(th / 2.0), 0.49 * La, 0.49 * Lb});
    const double Rk = tl / std::tan(th / 2.0);
    const std::array<double, 2> A0{W[k][0] - ax * tl, W[k][1] - ay * tl};
    segment(cur, A0);
    const double turn = (ax * by - ay * bx) > 0 ? 1.0 : -1.0;      // +1 sola
    const std::array<double, 2> C{A0[0] - turn * ay * Rk, A0[1] + turn * ax * Rk};
    const double phi0 = std::atan2(A0[1] - C[1], A0[0] - C[0]);
    const int n = std::max(2, static_cast<int>(std::ceil(Rk * th / ds)));
    for (int i = 1; i <= n; ++i) {
      const double phi = phi0 + turn * th * i / n;
      pts.push_back({C[0] + Rk * std::cos(phi), C[1] + Rk * std::sin(phi)});
    }
    cur = {W[k][0] + bx * tl, W[k][1] + by * tl};
  }
  segment(cur, W.back());
  return pts;
}

// min |v - vd|^2  s.t.  A v <= b   (Hildreth: dual koordinat yukselisi; kucuk QP icin yeterli)
static Vec3 projectHalfspaces(const Vec3 & vd, const std::vector<Vec3> & A, const std::vector<double> & b)
{
  Vec3 v = vd;
  std::vector<double> lam(A.size(), 0.0);
  for (int it = 0; it < 500; ++it) {
    double change = 0.0;
    for (size_t k = 0; k < A.size(); ++k) {
      const double aa = dot(A[k], A[k]);
      if (aa < 1e-12) {continue;}
      const double lnew = std::max(0.0, lam[k] + (dot(A[k], v) - b[k]) / aa);
      const double d = lnew - lam[k];
      if (d != 0.0) {
        v = sub(v, mul(A[k], d));
        lam[k] = lnew;
        change = std::max(change, std::abs(d) * std::sqrt(aa));
      }
    }
    if (change < 1e-7) {break;}
  }
  return v;
}

class FormationAgent : public rclcpp::Node
{
public:
  FormationAgent()
  : Node("formation_agent")
  {
    id_ = declare_parameter<int>("id", 1);
    leader_id_ = declare_parameter<int>("leader_id", 1);
    n_drones_ = declare_parameter<int>("n_drones", 3);
    // launch'tan bos liste verilemedigi icin [0] = "yok"
    for (auto p : declare_parameter<std::vector<int64_t>>("parents", std::vector<int64_t>{0})) {
      if (p > 0 && p != id_) {parents_.push_back(static_cast<int>(p));}
    }
    std::vector<int> peers;
    for (auto p : declare_parameter<std::vector<int64_t>>("peers", std::vector<int64_t>{0})) {
      if (p > 0 && p != id_) {peers.push_back(static_cast<int>(p));}
    }
    const auto px4_ns = declare_parameter<std::string>("px4_namespace", "/uav_" + std::to_string(id_));
    target_system_ = declare_parameter<int>("target_system", id_);
    altitude_ = declare_parameter<double>("altitude", 30.0);
    spacing_ = declare_parameter<double>("spacing", 5.0);
    shape_ = lower(declare_parameter<std::string>("shape", "V"));
    graph_kind_ = lower(declare_parameter<std::string>("graph", "wing"));
    kpos_ = declare_parameter<double>("kpos", 0.95);
    v_max_ = declare_parameter<double>("v_max", 5.0);
    vz_up_ = declare_parameter<double>("vz_up_max", 3.0);
    vz_down_ = declare_parameter<double>("vz_down_max", 1.5);
    ds_ = declare_parameter<double>("ds", 2.5);
    gamma_ = declare_parameter<double>("cbf_gamma", 1.0);
    range_ = declare_parameter<double>("cbf_range", 12.0);
    max_age_ = declare_parameter<double>("msg_max_age", 0.5);
    home_climb_ = declare_parameter<double>("home_climb", 3.0);
    const auto route = declare_parameter<std::vector<double>>(
      "route", std::vector<double>{0, 0, -18, 36, 42, 36, 42, -4, 0, 0});
    corner_radius_ = declare_parameter<double>("corner_radius", 12.0);
    leader_speed_ = declare_parameter<double>("leader_speed", 2.0);
    ramp_time_ = declare_parameter<double>("ramp_time", 3.0);
    datum_lat_ = declare_parameter<double>("datum_lat", 37.412173071650805);
    datum_lon_ = declare_parameter<double>("datum_lon", -121.998878727967);
    datum_alt_ = declare_parameter<double>("datum_alt", 38.0);
    // UGV takibi (lider, 'ugv'); varsayilan gozlem noktasi drone_mission'in bekleme noktasiyla ayni
    const auto ugv_fix_topic = declare_parameter<std::string>("ugv_fix_topic", "/a200_0000/sensors/gps_0/fix");
    const auto ugv_odom_topic = declare_parameter<std::string>("ugv_odom_topic", "/a200_0000/odometry/global");
    observe_height_ = declare_parameter<double>("observe_height", 15.0);
    // Mesafe sensorleri (/uav_<k>/mesafe/{asagi,ileri,yatay,yukari}; kurallar include/move_drone/engel.hpp):
    // inise ayrilip alcalirken (SOLO) asagida zeminden 3 m'den yuksek bir sey (agac tepesi) gorulse de
    // ona dikeyde 3 m kalana kadar alcalinir, orada durur, hedefe yatayda devam edilir (2 m'den yakinsa
    // 0.5 m/s yukselir);
    // yatay halkada hiza gore buyuyen esikten (obstacle_distance + v*1 s + v^2/6) yakin engel varsa engele
    // dogru ilerleme kesilir ve 1 m/s yukselinir. Engel gecince alcalma surer.
    range_topics_ = declare_parameter<std::vector<std::string>>("range_topics", std::vector<std::string>{});
    obstacle_dist_ = declare_parameter<double>("obstacle_distance", 3.0);
    engel_ayar_.taban = obstacle_dist_;
    obstacle_climb_ = declare_parameter<double>("obstacle_climb_distance", 1.2);
    observe_z_ = observe_height_;
    observe_right_ = declare_parameter<double>("observe_offset_right", 5.0);
    tgt_left_ = -observe_right_;
    descend_distance_ = declare_parameter<double>("descend_distance", 40.0);
    approach_speed_ = declare_parameter<double>("approach_speed", 4.0);
    approach_accel_ = declare_parameter<double>("approach_accel", 1.0);
    turn_rate_ = declare_parameter<double>("turn_rate", 0.3);
    descent_rate_ = declare_parameter<double>("descent_rate", 1.0);
    follower_hold_alt_ = declare_parameter<bool>("follower_hold_altitude", true);
    const auto handover_topic = declare_parameter<std::string>("handover_topic", "/swarm/handover");

    is_leader_ = (id_ == leader_id_);
    for (size_t i = 0; i + 1 < route.size(); i += 2) {
      route_wp_.push_back({route[i], route[i + 1]});
    }
    psi_ = std::atan2(route_wp_[1][1] - route_wp_[0][1], route_wp_[1][0] - route_wp_[0][0]);
    // slot sirasi: lider, sonra digerleri numara sirasiyla (formation.launch.py ile ayni)
    order_.push_back(leader_id_);
    for (int j = 1; j <= n_drones_; ++j) {
      if (j != leader_id_) {order_.push_back(j);}
    }
    updateOffset();

    offboard_pub_ = create_publisher<OffboardControlMode>(px4_ns + "/fmu/in/offboard_control_mode", 10);
    setpoint_pub_ = create_publisher<TrajectorySetpoint>(px4_ns + "/fmu/in/trajectory_setpoint", 10);
    command_pub_ = create_publisher<VehicleCommand>(px4_ns + "/fmu/in/vehicle_command", 10);
    state_pub_ = create_publisher<SwarmState>(
      "/swarm/uav_" + std::to_string(id_) + "/state", rclcpp::SensorDataQoS());
    event_pub_ = create_publisher<std_msgs::msg::String>("/swarm/event", 10);
    // inise alcalirken engel raporu (insan icin; bkz. engel.hpp raporJson): RViz ve panel
    engel_pub_ = create_publisher<std_msgs::msg::String>("/uav_" + std::to_string(id_) + "/engel", 10);

    rclcpp::QoS px4_qos(rclcpp::KeepLast(5));
    px4_qos.best_effort().durability_volatile();
    local_pos_sub_ = create_subscription<VehicleLocalPosition>(
      px4_ns + "/fmu/out/vehicle_local_position_v1", px4_qos,
      [this](const VehicleLocalPosition::SharedPtr m) {local_pos_ = *m;});
    control_mode_sub_ = create_subscription<VehicleControlMode>(
      px4_ns + "/fmu/out/vehicle_control_mode", px4_qos,
      [this](const VehicleControlMode::SharedPtr m) {control_mode_ = *m;});
    vehicle_status_sub_ = create_subscription<VehicleStatus>(
      px4_ns + "/fmu/out/vehicle_status_v2", px4_qos,
      [this](const VehicleStatus::SharedPtr m) {preflight_ok_ = m->pre_flight_checks_pass;});
    aboneSaat();
    command_sub_ = create_subscription<std_msgs::msg::String>(
      "/swarm/command", 10, std::bind(&FormationAgent::onCommand, this, std::placeholders::_1));

    // devir: adim gelince PX4'u birakirim, drone_mission (swarm_mode) devralir
    handover_sub_ = create_subscription<std_msgs::msg::String>(
      handover_topic, 10, [this](const std_msgs::msg::String::SharedPtr m) {
        if (m->data.rfind("uav_", 0) != 0) {return;}
        const int k = std::atoi(m->data.c_str() + 4);
        if (k == id_ && mode_ != Mode::RELEASED) {
          mode_ = Mode::RELEASED;
          route_active_ = false;
          ugv_active_ = false;
          ev_active_ = false;
          RCLCPP_WARN(get_logger(), "DEVIR: PX4'a setpoint gondermeyi biraktim; inisi drone_mission yapacak.");
        } else if (k != id_ && mode_ != Mode::RELEASED && mode_ != Mode::SOLO) {
          onMemberLeft(k);
        }
      });
    {                                                  // UGV: her agent dinler (lider degisebilir)
      ugv_fix_sub_ = create_subscription<sensor_msgs::msg::NavSatFix>(
        ugv_fix_topic, rclcpp::SensorDataQoS(), [this](const sensor_msgs::msg::NavSatFix::SharedPtr m) {
          if (m->status.status < sensor_msgs::msg::NavSatStatus::STATUS_FIX) {return;}
          double e = 0.0, n = 0.0;
          llToEnu(m->latitude, m->longitude, datum_lat_, datum_lon_, e, n);
          ugv_pos_ = {e, n, m->altitude - datum_alt_};
          ugv_fix_t_ = sim_now_;
          has_ugv_ = true;
        });
      ugv_odom_sub_ = create_subscription<nav_msgs::msg::Odometry>(
        ugv_odom_topic, 10, [this](const nav_msgs::msg::Odometry::SharedPtr m) {
          const auto & q = m->pose.pose.orientation;
          ugv_yaw_ = std::atan2(2.0 * (q.w * q.z + q.x * q.y), 1.0 - 2.0 * (q.y * q.y + q.z * q.z));
          ugv_speed_ = m->twist.twist.linear.x;
          ugv_odom_t_ = sim_now_;
        });
    }
    olcum_.resize(range_topics_.size());
    for (size_t i = 0; i < range_topics_.size(); ++i) {
      olcum_[i].tur = engel::turBul(range_topics_[i]);
      range_subs_.push_back(create_subscription<sensor_msgs::msg::LaserScan>(
          range_topics_[i], rclcpp::SensorDataQoS(), [this, i](const sensor_msgs::msg::LaserScan::SharedPtr m) {
            olcum_[i].m = *m;
            olcum_[i].t = sim_now_;
          }));
    }

    // komsularin mesajlari: formasyon (parents) + carpisma onleme (peers)
    std::vector<int> listen = peers;
    listen.insert(listen.end(), parents_.begin(), parents_.end());
    std::sort(listen.begin(), listen.end());
    listen.erase(std::unique(listen.begin(), listen.end()), listen.end());
    for (int j : listen) {
      if (j == id_) {continue;}
      peer_subs_.push_back(create_subscription<SwarmState>(
          "/swarm/uav_" + std::to_string(j) + "/state", rclcpp::SensorDataQoS(),
          [this](const SwarmState::SharedPtr m) {inbox_[m->id] = *m;}));
    }
    peers_ = peers;

    timer_ = create_wall_timer(20ms, std::bind(&FormationAgent::loop, this));

    std::ostringstream ps;
    for (int p : parents_) {ps << p << " ";}
    RCLCPP_INFO(get_logger(), "drone %d (%s) | dinledigi: %s| sekil %s, ofset (%.1f, %.1f) | irtifa %.0f m",
      id_, is_leader_ ? "LIDER" : "takipci", is_leader_ ? "- " : ps.str().c_str(), shape_.c_str(),
      offset_[0], offset_[1], altitude_);
  }

private:
  enum class Mode : uint8_t { IDLE = 0, HOVER = 1, FORMATION = 2, LAND = 3, HOME = 4, RELEASED = 5, SOLO = 6 };

  struct Ref
  {
    Vec3 r, rd, rdd;
    double psi, dpsi, ddpsi;
  };

  // ---- ana dongu (20 ms) ------------------------------------------------------
  void loop()
  {
    if (mode_ != Mode::RELEASED) {                     // devredildiyse PX4 drone_mission'da
      publishOffboardControlMode();
    }
    if (!local_pos_ || !local_pos_->xy_valid || !local_pos_->z_valid || !local_pos_->xy_global) {
      RCLCPP_WARN_THROTTLE(get_logger(), *get_clock(), 3000, "PX4 konumu (ve global referansi) bekleniyor...");
      return;
    }
    if (!has_clock_) {
      RCLCPP_WARN_THROTTLE(get_logger(), *get_clock(), 3000, "/clock bekleniyor (sistem.launch.py calisiyor mu?)");
      // cok surec ayni anda acilinca ROS kesfi /clock yayincisini kacirabiliyor: 5 s'de bir yeniden abone ol
      if (std::chrono::steady_clock::now() - saat_abone_t_ > std::chrono::seconds(5)) {
        RCLCPP_WARN(get_logger(), "/clock gelmiyor: aboneligi yeniden kuruyorum (ROS kesfi kacirmis olabilir).");
        aboneSaat();
      }
      return;
    }
    if (rejoin_pending_) {
      tryRejoin();
    }
    syncOrderWithLeader();
    readOwnState();
    updateEngage();

    Vec3 vcmd{0.0, 0.0, 0.0}, acc{0.0, 0.0, 0.0};
    SwarmState out = baseState();
    cbf_active_ = false;

    switch (mode_) {
      case Mode::IDLE:
        break;
      case Mode::HOVER:
        if (!takeoff_pending_) {                       // PX4 onayindan once hareket yok
          Vec3 hedef = hover_point_;
          if (git_tirmanis_) {                         // 'git': once bulundugu yerde hedef irtifaya, sonra yatay
            if (std::abs(p_[2] - hover_point_[2]) > 1.5) {
              hedef = {git_bas_[0], git_bas_[1], hover_point_[2]};
            } else {
              git_tirmanis_ = false;
            }
          }
          vcmd = limit(mul(sub(hedef, p_), kpos_));
          target_err_ = norm(sub(hover_point_, p_));
        }
        break;
      case Mode::HOME:
        homeStep(vcmd, acc);
        break;
      case Mode::FORMATION:
        if (is_leader_) {
          leaderStep(vcmd, acc, out);
        } else {
          followerStep(vcmd, acc, out);
        }
        break;
      case Mode::SOLO:                                 // inise ayrildi: hedef UGV'nin ustune, CBF ile
        leaderStep(vcmd, acc, out);
        applyCbf(vcmd, acc);
        break;
      case Mode::LAND:
      case Mode::RELEASED:
        break;
    }
    if (mode_ != Mode::LAND && mode_ != Mode::RELEASED) {
      publishSetpoint(vcmd, acc);
    }
    state_pub_->publish(out);
    logStatus();
  }

  // ---- lider: rota ya da bekleme noktasi --------------------------------------
  void leaderStep(Vec3 & vcmd, Vec3 & acc, SwarmState & out)
  {
    Ref ref;
    if (ev_active_) {
      ref = evRef();
    } else if (ugv_active_) {
      ref = ugvRef();
    } else if (route_active_) {
      const double t = sim_now_ - route_t0_;
      ref = routeRef(t);
      if (!route_done_ && t >= route_duration_) {
        route_done_ = true;
        publishEvent("route_done");
        RCLCPP_INFO(get_logger(), "rota tamamlandi (%.1f s); son noktada bekliyorum.", t);
      }
    } else {
      ref = Ref{hold_point_, {0, 0, 0}, {0, 0, 0}, psi_, 0.0, 0.0};
    }
    vcmd = limit(add(ref.rd, mul(sub(ref.r, p_), kpos_)));
    acc = ref.rdd;
    psi_ = ref.psi;  dpsi_ = ref.dpsi;  ddpsi_ = ref.ddpsi;
    target_err_ = norm(sub(ref.r, p_));
    if (ev_active_) {                                  // suru eve donuyor: hata = kalkis noktasinin ustune
      target_err_ = norm(sub(Vec3{home_[0], home_[1], altitude_}, p_));
    }
    out.alpha = toMsg(ref.rdd);
    out.psi = psi_;  out.dpsi = dpsi_;  out.ddpsi = ddpsi_;
  }

  // ---- takipci: dinledigi komsularin ortalamasi + kendi ofseti ----------------
  void followerStep(Vec3 & vcmd, Vec3 & acc, SwarmState & out)
  {
    std::vector<const SwarmState *> nb;
    for (int j : parents_) {
      auto it = inbox_.find(j);
      if (it != inbox_.end() && age(it->second) <= max_age_) {nb.push_back(&it->second);}
    }
    if (nb.empty()) {                                  // komsu yok: bulundugu yerde bekle
      if (!holding_) {
        hold_point_ = p_;
        holding_ = true;
        RCLCPP_WARN(get_logger(), "Dinledigim komsulardan taze mesaj yok; yerimde bekliyorum.");
      }
      vcmd = limit(mul(sub(hold_point_, p_), kpos_));
      out.psi = psi_;  out.dpsi = dpsi_;  out.ddpsi = ddpsi_;
      return;
    }
    holding_ = false;

    // 1) formasyonun yonu: komsularinkinin ortalamasi (mesaj yasi kadar ileri tasinmis)
    double ss = 0.0, cs = 0.0, dps = 0.0, ddps = 0.0;
    for (auto * m : nb) {
      const double a = age(*m);
      const double ph = m->psi + a * m->dpsi + 0.5 * a * a * m->ddpsi;
      ss += std::sin(ph);  cs += std::cos(ph);
      dps += m->dpsi + a * m->ddpsi;
      ddps += m->ddpsi;
    }
    const double n = static_cast<double>(nb.size());
    psi_ = std::atan2(ss, cs);  dpsi_ = dps / n;  ddpsi_ = ddps / n;

    // 2) kendi slot ofsetim dunyada (ve turevleri)
    const double c = std::cos(psi_), s = std::sin(psi_);
    const Vec3 o{c * offset_[0] - s * offset_[1], s * offset_[0] + c * offset_[1], offset_[2]};
    const Vec3 so{-o[1], o[0], 0.0};
    const Vec3 od = mul(so, dpsi_);
    const Vec3 odd = sub(mul(so, ddpsi_), mul(Vec3{o[0], o[1], 0.0}, dpsi_ * dpsi_));

    // 3) komsularin formasyona gore durumlari, bugune tasinmis; ortalamalari
    Vec3 xi_bar{0, 0, 0}, zeta_bar{0, 0, 0}, alpha_bar{0, 0, 0};
    for (auto * m : nb) {
      const double a = age(*m);
      const Vec3 xi = fromMsg(m->xi), zeta = fromMsg(m->zeta), alpha = fromMsg(m->alpha);
      xi_bar = add(xi_bar, add(xi, add(mul(zeta, a), mul(alpha, 0.5 * a * a))));
      zeta_bar = add(zeta_bar, add(zeta, mul(alpha, a)));
      alpha_bar = add(alpha_bar, alpha);
    }
    xi_bar = mul(xi_bar, 1.0 / n);  zeta_bar = mul(zeta_bar, 1.0 / n);  alpha_bar = mul(alpha_bar, 1.0 / n);

    // 4) hedef ve hiz komutu
    Vec3 p_sp = add(xi_bar, o);
    Vec3 v_sp = add(zeta_bar, od);
    acc = add(alpha_bar, odd);
    if (follower_hold_alt_) {                          // takipciler seyir irtifasinda; lider alcalabilir
      p_sp[2] = altitude_;
      v_sp[2] = 0.0;
      acc[2] = 0.0;
    }
    vcmd = limit(add(v_sp, mul(sub(p_sp, p_), kpos_)));
    target_err_ = norm(sub(p_sp, p_));

    // 5) carpisma onleme: yakindaki herkese karsi (formasyon komsusu olmasa da)
    applyCbf(vcmd, acc);

    out.xi = toMsg(sub(p_, o));
    out.zeta = toMsg(sub(v_, od));
    out.alpha = toMsg(alpha_bar);                      // liderin ivmesini aktar
    out.psi = psi_;  out.dpsi = dpsi_;  out.ddpsi = ddpsi_;
  }

  // ---- lider: UGV takibi ('ugv') --------------------------------------------------------
  // Hedef: UGV'nin GPS konumu, UGV'nin yonune gore observe_offset_right saga kaydirilmis.
  // Uzaktayken seyir irtifasinda; hedefe descend_distance'tan yakinlasinca UGV'nin
  // observe_height ustune alcalir (drone_mission'in bekleme noktasi: tag kameraya girer).
  // Lider hedefe dogrudan degil, ona en fazla approach_speed ile yaklasan ve ivmesi
  // approach_accel ile sinirli bir tavsan noktasina (carrot) gider: takipcilere hiz payi
  // kalir, formasyon sarsilmaz. Formasyonun yonu hareket yonu, donus hizi turn_rate ile sinirli.
  Ref ugvRef()
  {
    const double dt = std::clamp(sim_now_ - ugv_last_t_, 0.0, 0.1);
    ugv_last_t_ = sim_now_;
    const bool odom_ok = sim_now_ - ugv_odom_t_ < 1.0;
    const double c = std::cos(ugv_yaw_), s = std::sin(ugv_yaw_);
    const double vu = odom_ok ? ugv_speed_ : 0.0;
    const Vec3 v_ugv{vu * c, vu * s, 0.0};
    // hedef: UGV + UGV'nin yonune gore (ileri, sol); varsayilan (0, -observe_offset_right)
    Vec3 target{ugv_pos_[0] + c * tgt_fwd_ - s * tgt_left_, ugv_pos_[1] + s * tgt_fwd_ + c * tgt_left_, 0.0};
    ugv_gap_ = std::hypot(target[0] - carrot_[0], target[1] - carrot_[1]);
    const double d_ugv = std::hypot(target[0] - p_[0], target[1] - p_[1]);       // drone - hedef yatay
    if (!descended_ && may_descend_ && d_ugv < descend_distance_) {
      descended_ = true;
      char ev[64];
      std::snprintf(ev, sizeof(ev), "ugv_near %.1f", d_ugv);
      publishEvent(ev);
      RCLCPP_INFO(get_logger(), "UGV'ye %.0f m: UGV'nin %.0f m ustune alcaliyorum (%.1f m/s), UGV'yi izlemeye devam.",
        d_ugv, observe_z_, descent_rate_);
    }
    target[2] = descended_ ? ugv_pos_[2] + observe_z_ : altitude_;
    // SOLO: hedefe yakinken once seyir katmanindan dikey ayril; katmandaki drone'larin arasindan
    // yatay gecme (UGV'nin hiziyla birlikte gider, 4 m inince hedefe yonelir)
    bool layer_hold = mode_ == Mode::SOLO && descended_ && d_ugv < 30.0 && p_[2] > altitude_ - 4.0;
    // alcalirken engel (agac vb.): alcalma durur / engele dogru gidilmez (bkz. range_topics)
    const engel::Durum ed = mode_ == Mode::SOLO ? obstacleState() : engel::Durum{};
    const bool engel_var = ed.var() || ed.asagi;
    if (engel_var != obstacle_) {
      obstacle_ = engel_var;
      // "engel <mesafe> <yatay|asagi> <alttaki nesnenin zeminden yuksekligi>" (suru_gorev -> panel)
      char ev[96];
      if (engel_var) {
        std::snprintf(ev, sizeof(ev), "engel %.2f %s %.1f", ed.yatay ? ed.mesafe : ed.alt_mesafe,
          ed.yatay ? "yatay" : "asagi", ed.alt_yukseklik);
      } else {
        std::snprintf(ev, sizeof(ev), "engel_yok");
      }
      publishEvent(ev);
      if (engel_var) {
        RCLCPP_WARN(get_logger(), "ENGEL: %s (zeminden %.1f m): alcalma durdu%s.", ed.aciklama().c_str(),
          p_[2] - ugv_pos_[2], ed.yatay ? ", engele dogru gidilmiyor, yukseliyor" : ", hedefe yatayda devam");
      } else {
        RCLCPP_INFO(get_logger(), "Engel gecildi: alcalmaya devam.");
      }
    }
    if (mode_ == Mode::SOLO && sim_now_ - engel_rapor_t_ >= 0.5) {
      engel_rapor_t_ = sim_now_;
      publishEngelRaporu(ed, engel_var);
    }
    if (engel_var) {
      layer_hold = false;                              // durmadan yatayda gec
      carrot_[2] = std::max(carrot_[2], p_[2]);        // tavsan asagida kaldiysa drone da inmesin
      cdot_[2] = std::max(cdot_[2], 0.0);
    }

    // tavsan noktasinin istenen hizi: UGV'nin hizi + hedefe dogru; yatayda toplam <= approach_speed
    // yaklasma hizi: en fazla approach_speed; hedefe yaklasirken ivme sinirinin %80'iyle
    // durabilecegi hiza (sqrt(2 a d)) ve yakinda d [m/s]'ye iner: asmadan yetisir
    Vec3 want = v_ugv;
    if (ugv_gap_ > 1e-6 && !layer_hold) {
      const double vapp = std::min({approach_speed_, std::sqrt(1.6 * approach_accel_ * ugv_gap_), ugv_gap_});
      want[0] += vapp * (target[0] - carrot_[0]) / ugv_gap_;
      want[1] += vapp * (target[1] - carrot_[1]) / ugv_gap_;
    }
    const double wn = std::hypot(want[0], want[1]);
    if (wn > approach_speed_) {
      want[0] *= approach_speed_ / wn;
      want[1] *= approach_speed_ / wn;
    }
    want[2] = std::clamp(0.5 * (target[2] - carrot_[2]), -descent_rate_, descent_rate_);
    if (ed.asagi) {
      want[2] = ed.asagi_yakin ? std::max(want[2], 0.5) : std::max(want[2], 0.0);
    }
    if (ed.yatay && std::isfinite(ed.yon)) {            // engele dogru hiz bileseni kesilir, yukselinir
      const double ux = std::cos(ed.yon), uy = std::sin(ed.yon);
      const double ileri = want[0] * ux + want[1] * uy;
      if (ileri > 0.0) {
        want[0] -= ileri * ux;
        want[1] -= ileri * uy;
      }
      want[2] = std::max(want[2], 1.0);
    }
    Vec3 dv = sub(want, cdot_);                        // ivme siniri
    const double dvn = norm(dv), lim = approach_accel_ * dt;
    if (dvn > lim && dvn > 1e-9) {dv = mul(dv, lim / dvn);}
    const Vec3 a = dt > 1e-6 ? mul(dv, 1.0 / dt) : Vec3{0.0, 0.0, 0.0};
    cdot_ = add(cdot_, dv);
    carrot_ = add(carrot_, mul(cdot_, dt));

    // formasyon yonu: hareket yonu; UGV'nin yaninda yavaslayinca UGV'nin yonu
    const double sp = std::hypot(cdot_[0], cdot_[1]);
    double want_psi = psi_;
    if (sp > 0.5) {
      want_psi = std::atan2(cdot_[1], cdot_[0]);
    } else if (descended_ && odom_ok && vu > 0.2) {
      want_psi = ugv_yaw_;
    }
    const double step = std::clamp(wrapPi(want_psi - psi_), -turn_rate_ * dt, turn_rate_ * dt);
    return Ref{carrot_, cdot_, a, wrapPi(psi_ + step), dt > 1e-6 ? step / dt : 0.0, 0.0};
  }

  // ---- lider: suru halinde eve donus ('home suru') ----------------------------------------
  // Hedef: liderin kalkis noktasinin ustu, seyir irtifasinda. ugvRef gibi tavsan noktasi:
  // en fazla approach_speed, ivme approach_accel ile sinirli; formasyonun yonu hareket yonu.
  Ref evRef()
  {
    const double dt = std::clamp(sim_now_ - ev_last_t_, 0.0, 0.1);
    ev_last_t_ = sim_now_;
    const Vec3 target{home_[0], home_[1], altitude_};
    const double gap = std::hypot(target[0] - carrot_[0], target[1] - carrot_[1]);
    Vec3 want{0.0, 0.0, 0.0};
    if (gap > 1e-6) {
      const double vapp = std::min({approach_speed_, std::sqrt(1.6 * approach_accel_ * gap), gap});
      want[0] = vapp * (target[0] - carrot_[0]) / gap;
      want[1] = vapp * (target[1] - carrot_[1]) / gap;
    }
    want[2] = std::clamp(0.5 * (target[2] - carrot_[2]), -descent_rate_, descent_rate_);
    Vec3 dv = sub(want, cdot_);
    const double dvn = norm(dv), lim = approach_accel_ * dt;
    if (dvn > lim && dvn > 1e-9) {dv = mul(dv, lim / dvn);}
    const Vec3 a = dt > 1e-6 ? mul(dv, 1.0 / dt) : Vec3{0.0, 0.0, 0.0};
    cdot_ = add(cdot_, dv);
    carrot_ = add(carrot_, mul(cdot_, dt));
    const double sp = std::hypot(cdot_[0], cdot_[1]);
    const double want_psi = sp > 0.5 ? std::atan2(cdot_[1], cdot_[0]) : psi_;
    const double step = std::clamp(wrapPi(want_psi - psi_), -turn_rate_ * dt, turn_rate_ * dt);
    return Ref{carrot_, cdot_, a, wrapPi(psi_ + step), dt > 1e-6 ? step / dt : 0.0, 0.0};
  }

  void startEv()
  {
    carrot_ = p_;
    cdot_ = {v_[0], v_[1], 0.0};
    ev_last_t_ = sim_now_;
    route_active_ = false;
    ugv_active_ = false;
    ev_active_ = true;
  }

  // ---- lider secimi ve formasyonun yeniden kurulmasi ----------------------------------
  // Sekil slotlari, atama sirasiyla: [0] lider slotu (orijin), sonra diger slotlar indeks sirasiyla.
  std::vector<Vec3> orderedSlots(int n) const
  {
    auto D = shapeSlots(shape_, n, spacing_);
    size_t ls = 0;
    for (size_t k = 1; k < D.size(); ++k) {
      if (norm(D[k]) < norm(D[ls])) {ls = k;}
    }
    std::vector<Vec3> out{Vec3{0, 0, 0}};
    for (size_t k = 0; k < D.size(); ++k) {
      if (k != ls) {out.push_back(sub(D[k], D[ls]));}
    }
    return out;
  }

  // Drone k suruden cikti (inise devredildi). Her agent ayni hesabi yapar:
  //  - yeni lider: eski liderin yerine (orijine) en yakin slottaki drone, esitlikte kucuk numara
  //  - kalanlar yeni sekildeki slotlara, ideal eski slot konumlarina gore toplam yer degistirme
  //    (karesi) en az olacak sekilde atanir (en fazla 7 takipci icin tum permutasyonlar)
  // 'katil': formasyondaki taze bir komsunun sirasini al, kendini (yoksa) sona ekle, formasyona gir.
  // Komsular ayni 'katil' ile beni sona ekler: siralar tutarli.
  // Katilan drone sirayi formasyondaki bir komsudan ogrenir. Once sirasinda KENDISININ de oldugu bir komsu
  // beklenir: formasyondakiler 'katil k'yi ayni sirayla isleyip k'yi sona ekler, ayni sirayi paylasirlar.
  // Ayni anda birden cok drone katilirken komsunun henuz guncellenmemis sirasini alip kendini sona eklemek
  // (eski davranis) iki drone'a ayni slotu verdi: birbirini CBF ile itip formasyonu bozuyorlardi (eve
  // donuste slot hatasi 0.5-2.6 m, inis hic baslamadi). 3 s'de kendini iceren sira gelmezse eski davranis.
  void tryRejoin()
  {
    const bool bekleme_bitti = sim_now_ - rejoin_t_ > 3.0;
    for (const auto & [j, m] : inbox_) {
      if (j == id_ || m.mode != SwarmState::MODE_FORMATION || m.order.empty()) {continue;}
      const double yas = sim_now_ - (m.header.stamp.sec + m.header.stamp.nanosec * 1e-9);
      if (yas > 1.0) {continue;}
      const bool icinde = std::find(m.order.begin(), m.order.end(), id_) != m.order.end();
      if (!icinde && !bekleme_bitti) {continue;}
      order_.assign(m.order.begin(), m.order.end());
      if (std::find(order_.begin(), order_.end(), id_) == order_.end()) {order_.push_back(id_);}
      leader_id_ = order_[0];
      is_leader_ = (id_ == leader_id_);
      n_drones_ = static_cast<int>(order_.size());
      rebuildParents();
      updateOffset();
      rejoin_pending_ = false;
      route_active_ = false;
      ugv_active_ = false;
      ev_active_ = false;
      holding_ = false;
      mode_ = Mode::FORMATION;
      std::ostringstream os;
      for (int o : order_) {os << o << " ";}
      RCLCPP_WARN(get_logger(), "SURUYE KATILDIM: sira %s| lider uav_%d, ofsetim (%.1f, %.1f)", os.str().c_str(),
        leader_id_, offset_[0], offset_[1]);
      return;
    }
    RCLCPP_INFO_THROTTLE(get_logger(), *get_clock(), 3000, "katil: formasyonda bir komsu bekleniyor...");
  }

  // Takipci sirasini liderinkiyle esitler: lider sirayi her durum mesajinda yayinlar. Sira 1 s'den uzun
  // farkliysa (kacirilan / farkli sirayla islenen 'katil', eski surumdeki ayni-slot hatasi) liderinki alinir.
  // 1 s bekleme: 'inis k' gibi herkesin ayni anda isledigi degisikliklerde mesaj gecikmesiyle gidip gelmesin.
  void syncOrderWithLeader()
  {
    if (mode_ != Mode::FORMATION || is_leader_ || rejoin_pending_) {
      sira_fark_t_ = -1.0;
      return;
    }
    const auto it = inbox_.find(leader_id_);
    if (it == inbox_.end() || age(it->second) > max_age_ || it->second.mode != SwarmState::MODE_FORMATION) {
      sira_fark_t_ = -1.0;
      return;
    }
    const auto & lo = it->second.order;
    const bool ayni = lo.size() == order_.size() && std::equal(lo.begin(), lo.end(), order_.begin(),
      [](uint8_t a, int b) {return static_cast<int>(a) == b;});
    if (lo.empty() || ayni || lo[0] != leader_id_ || std::find(lo.begin(), lo.end(), id_) == lo.end()) {
      sira_fark_t_ = -1.0;
      return;
    }
    if (sira_fark_t_ < 0.0) {
      sira_fark_t_ = sim_now_;
      return;
    }
    if (sim_now_ - sira_fark_t_ < 1.0) {return;}
    sira_fark_t_ = -1.0;
    order_.assign(lo.begin(), lo.end());
    n_drones_ = static_cast<int>(order_.size());
    rebuildParents();
    updateOffset();
    std::ostringstream os;
    for (int o : order_) {os << o << " ";}
    RCLCPP_WARN(get_logger(), "SIRA liderle esitlendi: %s| ofsetim (%.1f, %.1f)", os.str().c_str(), offset_[0],
      offset_[1]);
  }

  void onMemberLeft(int k)
  {
    auto it = std::find(order_.begin(), order_.end(), k);
    if (it == order_.end() || order_.size() < 2) {return;}
    const auto old_slots = orderedSlots(static_cast<int>(order_.size()));
    std::map<int, Vec3> pos;                           // eski ideal konumlar (eski lider orijinde)
    for (size_t s = 0; s < order_.size(); ++s) {pos[order_[s]] = old_slots[s];}
    std::vector<int> rest;
    for (int j : order_) {
      if (j != k) {rest.push_back(j);}
    }
    int nl = order_[0];
    if (k == order_[0]) {                              // lider cikti: yeni lider sec
      nl = rest[0];
      for (int j : rest) {
        const double dj = norm(pos[j]), dn = norm(pos[nl]);
        if (dj < dn - 1e-9 || (std::abs(dj - dn) <= 1e-9 && j < nl)) {nl = j;}
      }
    }
    const auto new_slots = orderedSlots(static_cast<int>(rest.size()));
    std::vector<int> fol;
    for (int j : rest) {
      if (j != nl) {fol.push_back(j);}
    }
    std::sort(fol.begin(), fol.end());
    std::vector<int> perm(fol.size()), best;
    for (size_t i = 0; i < perm.size(); ++i) {perm[i] = static_cast<int>(i) + 1;}
    double best_cost = std::numeric_limits<double>::infinity();
    do {
      double cost = 0.0;
      for (size_t i = 0; i < fol.size(); ++i) {
        const Vec3 tgt = add(pos[nl], new_slots[perm[i]]);
        const Vec3 d = sub(pos[fol[i]], tgt);
        cost += dot(d, d);
      }
      if (cost < best_cost - 1e-9) {best_cost = cost; best = perm;}
    } while (std::next_permutation(perm.begin(), perm.end()));
    std::vector<int> order(rest.size(), 0);
    order[0] = nl;
    for (size_t i = 0; i < fol.size(); ++i) {order[best[i]] = fol[i];}
    const bool leader_changed = (nl != leader_id_);
    order_ = order;
    leader_id_ = nl;
    is_leader_ = (id_ == leader_id_);
    n_drones_ = static_cast<int>(order_.size());
    rebuildParents();
    updateOffset();
    std::ostringstream os;
    for (int j : order_) {os << j << " ";}
    RCLCPP_WARN(get_logger(), "uav_%d suruden ayrildi%s. Yeni sira: %s| lider uav_%d, ofsetim (%.1f, %.1f)",
      k, leader_changed ? " (liderdi): yeni lider secildi" : "", os.str().c_str(), leader_id_, offset_[0], offset_[1]);
    if (leader_changed && is_leader_) {takeOverLead();}
  }

  // order_'a gore dinlenen komsular (formation.launch.py build_graph'in kurallari)
  void rebuildParents()
  {
    parents_.clear();
    if (is_leader_) {return;}
    const auto pos = std::find(order_.begin(), order_.end(), id_) - order_.begin();
    const int s = static_cast<int>(pos) + 1;          // slot numarasi (1: lider)
    if (graph_kind_ == "wing") {
      parents_.push_back(s <= 3 ? order_[0] : order_[s - 3]);
    } else if (graph_kind_ == "line" || graph_kind_ == "ring") {
      parents_.push_back(order_[s - 2]);
    } else {
      parents_.push_back(order_[0]);
    }
  }

  // Yeni lider: UGV takibindeyse onu alcalmadan (pad dolu) seyir irtifasinda surdurur,
  // degilse bulundugu yerde formasyonla bekler.
  void takeOverLead()
  {
    char ev[48];
    std::snprintf(ev, sizeof(ev), "yeni_lider %d", id_);
    publishEvent(ev);
    if (mode_ != Mode::FORMATION) {return;}
    route_active_ = false;
    if (suru_ev_ && home_set_) {
      startEv();
      RCLCPP_WARN(get_logger(), "YENI LIDER benim: suruyu kalkis noktamin ustune (%.1f, %.1f) goturuyorum.",
        home_[0], home_[1]);
    } else if (ugv_mode_ && has_ugv_) {
      carrot_ = p_;
      cdot_ = {v_[0], v_[1], 0.0};
      ugv_last_t_ = sim_now_;
      descended_ = false;
      may_descend_ = false;
      ugv_active_ = true;
      RCLCPP_WARN(get_logger(), "YENI LIDER benim: UGV takibini %.0f m'de surduruyorum.", altitude_);
    } else {
      hold_point_ = {p_[0], p_[1], altitude_};
      ugv_active_ = false;
      ev_active_ = false;
      RCLCPP_WARN(get_logger(), "YENI LIDER benim: formasyonla bulundugum yerde bekliyorum.");
    }
  }

  // ---- carpisma onleme (CBF): yakindaki herkese karsi hiz komutunu suz -------------
  // MATLAB: formation.cbfVelocity. h = |dp|^2 - ds^2 >= 0 korunur: 2 dp'(v - vj) >= -gamma h
  void applyCbf(Vec3 & vcmd, Vec3 & acc)
  {
    std::vector<Vec3> A;
    std::vector<double> b;
    for (int j : peers_) {
      auto it = inbox_.find(j);
      if (it == inbox_.end() || age(it->second) > max_age_) {continue;}
      const double a = age(it->second);
      const Vec3 vj = fromMsg(it->second.v);
      const Vec3 pj = add(fromMsg(it->second.p), mul(vj, a));
      const Vec3 dp = sub(p_, pj);
      if (norm(dp) > range_) {continue;}
      const double h = dot(dp, dp) - ds_ * ds_;
      A.push_back(mul(dp, -2.0));
      b.push_back(-2.0 * dot(dp, vj) + gamma_ * h);
    }
    bool safe = true;
    for (size_t k = 0; k < A.size(); ++k) {
      if (dot(A[k], vcmd) > b[k] + 1e-9) {safe = false;}
    }
    if (safe) {return;}
    A.push_back({1, 0, 0});  b.push_back(v_max_);      // hiz sinirlari
    A.push_back({-1, 0, 0});  b.push_back(v_max_);
    A.push_back({0, 1, 0});  b.push_back(v_max_);
    A.push_back({0, -1, 0});  b.push_back(v_max_);
    A.push_back({0, 0, 1});  b.push_back(vz_up_);
    A.push_back({0, 0, -1});  b.push_back(vz_down_);
    vcmd = projectHalfspaces(vcmd, A, b);
    acc = {0.0, 0.0, 0.0};                             // kacarken ileri beslemeyi birak
    cbf_active_ = true;
  }

  // ---- eve donus: kalkis noktasinin ustune, numaraya gore kademeli irtifada ------------
  // Evler 2 m arayla dizili (ds'den yakin); irtifa farki sayesinde 3B mesafe ds'nin ustunde
  // kalir. Lider kacmaz, takipciler CBF ile birbirinden ve liderden kacar.
  void homeStep(Vec3 & vcmd, Vec3 & acc)
  {
    const Vec3 target{home_[0], home_[1], altitude_ + home_climb_ * (id_ - 1)};
    vcmd = limit(mul(sub(target, p_), kpos_));
    target_err_ = norm(sub(target, p_));
    if (!is_leader_) {applyCbf(vcmd, acc);}
  }

  // ---- liderin rotasi -------------------------------------------------------------
  void buildRoute()
  {
    route_pts_ = roundedRoute(route_wp_, corner_radius_, 0.25);
    route_s_.assign(route_pts_.size(), 0.0);
    for (size_t i = 1; i < route_pts_.size(); ++i) {
      route_s_[i] = route_s_[i - 1] + std::hypot(route_pts_[i][0] - route_pts_[i - 1][0],
          route_pts_[i][1] - route_pts_[i - 1][1]);
    }
  }

  std::array<double, 2> routeAt(double s) const
  {
    s = std::clamp(s, 0.0, route_s_.back());
    auto it = std::upper_bound(route_s_.begin(), route_s_.end(), s);
    size_t i = std::min<size_t>(std::max<size_t>(it - route_s_.begin(), 1), route_s_.size() - 1);
    const double L = route_s_[i] - route_s_[i - 1];
    const double u = L > 1e-9 ? (s - route_s_[i - 1]) / L : 0.0;
    return {route_pts_[i - 1][0] + u * (route_pts_[i][0] - route_pts_[i - 1][0]),
      route_pts_[i - 1][1] + u * (route_pts_[i][1] - route_pts_[i - 1][1])};
  }

  // rota uzerinde t anindaki konum ve yon (yumusak kalkis ve durusla)
  // Rota uzerinde alinan yol: ramp_time'da hizlan, leader_speed ile git, sonda ramp_time'da
  // yavaslayip dur (kisa rotada ucgen profil). Toplam sure routeTime().
  double routeS(double t) const
  {
    const double L = route_s_.back();
    const double a = leader_speed_ / ramp_time_;
    double v = leader_speed_, tr = ramp_time_;
    if (L < v * tr) {                                   // kisa rota: tepe hizina ulasilmaz
      v = std::sqrt(L * a);
      tr = v / a;
    }
    const double T = L / v + tr;
    if (t <= 0.0) {return 0.0;}
    if (t < tr) {return 0.5 * a * t * t;}
    if (t < T - tr) {return v * (t - tr / 2.0);}
    if (t < T) {return L - 0.5 * a * (T - t) * (T - t);}
    return L;
  }

  double routeTime() const
  {
    const double L = route_s_.back();
    const double v = std::min(leader_speed_, std::sqrt(L * leader_speed_ / ramp_time_));
    return L / v + v * ramp_time_ / leader_speed_;
  }

  void pose(double t, Vec3 & r, double & psi) const
  {
    const double s = routeS(t);
    const auto q = routeAt(s);
    r = {route_start_[0] + q[0], route_start_[1] + q[1], altitude_};
    const auto a = routeAt(s - 0.5), b = routeAt(s + 0.5);
    psi = std::atan2(b[1] - a[1], b[0] - a[0]);
  }

  Ref routeRef(double t) const
  {
    const double h = 0.05, hm = std::min(h, std::max(t, 0.0));
    Vec3 r, rp, rm;
    double psi, psip, psim;
    pose(t, r, psi);
    pose(t + h, rp, psip);
    pose(std::max(t - h, 0.0), rm, psim);
    Ref ref;
    ref.r = r;
    ref.psi = psi;
    ref.rd = mul(sub(rp, rm), 1.0 / (h + hm));
    ref.rdd = t >= h ? mul(add(sub(rp, mul(r, 2.0)), rm), 1.0 / (h * h)) : Vec3{0, 0, 0};
    ref.dpsi = wrapPi(psip - psim) / (h + hm);
    ref.ddpsi = t >= h ? (wrapPi(psip - psi) - wrapPi(psi - psim)) / (h * h) : 0.0;
    return ref;
  }

  // ---- komutlar ------------------------------------------------------------------
  void onCommand(const std_msgs::msg::String::SharedPtr msg)
  {
    std::istringstream is(lower(msg->data));
    std::string cmd, arg;
    is >> cmd >> arg;
    if (!local_pos_ || !has_clock_) {
      RCLCPP_WARN(get_logger(), "'%s' yok sayildi: PX4 konumu ya da /clock yok.", msg->data.c_str());
      return;
    }
    if (cmd == "devral") {                             // devral <id>: drone_mission PX4'u birakti, geri al
      if (std::atoi(arg.c_str()) != id_ || mode_ != Mode::RELEASED) {return;}
      const bool havada = control_mode_.flag_armed;    // drone_mission konunca motorlari kapatir
      route_active_ = false;
      ugv_active_ = false;
      ev_active_ = false;
      descended_ = false;
      git_tirmanis_ = false;
      takeoff_pending_ = false;
      engage_requested_ = false;
      if (havada) {
        hover_point_ = p_;
        mode_ = Mode::HOVER;
      } else {
        mode_ = Mode::IDLE;
      }
      RCLCPP_WARN(get_logger(), "DEVRAL: PX4 yeniden bende (%s).", havada ? "havada, oldugum yerde asili" :
        "yerde; kalkis icin 'takeoff'");
      return;
    }
    if (mode_ == Mode::RELEASED) {
      RCLCPP_INFO(get_logger(), "'%s' yok sayildi: PX4 drone_mission'a devredildi.", msg->data.c_str());
      return;
    }
    if (cmd == "inis") {
      onLandCommand(std::atoi(arg.c_str()), is);
      return;
    }
    if (cmd == "git") {                                // git <id> <x> <y> <z>: ortak ENU'da noktaya (once irtifa)
      double x = 0.0, y = 0.0, z = 0.0;
      if (std::atoi(arg.c_str()) != id_) {return;}
      if (!(is >> x >> y >> z)) {
        RCLCPP_WARN(get_logger(), "git: 'git <id> <x> <y> <z>' bekleniyor");
        return;
      }
      if (mode_ == Mode::IDLE || mode_ == Mode::LAND) {
        RCLCPP_WARN(get_logger(), "git: once takeoff.");
        return;
      }
      route_active_ = false;
      ugv_active_ = false;
      ev_active_ = false;
      mode_ = Mode::HOVER;
      git_bas_ = p_;
      git_tirmanis_ = true;
      hover_point_ = {x, y, z};
      RCLCPP_INFO(get_logger(), "git: once %.0f m'ye, sonra (%.1f, %.1f)'ye (%.0f m uzakta).", z, x, y,
        std::hypot(x - p_[0], y - p_[1]));
      return;
    }
    if (mode_ == Mode::SOLO && (cmd == "formation" || cmd == "ugv" || cmd == "go" || cmd == "shape")) {
      return;                                          // suruden ayrildim
    }
    if (cmd == "katil") {                              // katil <id>: drone suruye (formasyona) geri katilir
      const int k = std::atoi(arg.c_str());
      if (k == id_) {
        if (mode_ == Mode::IDLE || mode_ == Mode::LAND) {
          RCLCPP_WARN(get_logger(), "katil: once takeoff.");
          return;
        }
        rejoin_pending_ = true;                        // sirayi formasyondaki bir komsudan ogrenir (loop)
        rejoin_t_ = sim_now_;
        RCLCPP_INFO(get_logger(), "katil: suruye katiliyorum; sira komsulardan bekleniyor.");
      } else if ((mode_ == Mode::FORMATION || mode_ == Mode::HOVER) && !rejoin_pending_ &&
        std::find(order_.begin(), order_.end(), k) == order_.end())
      {
        order_.push_back(k);
        n_drones_ = static_cast<int>(order_.size());
        rebuildParents();
        updateOffset();
        RCLCPP_WARN(get_logger(), "uav_%d suruye katildi (sira sonuna); ofsetim (%.1f, %.1f)", k, offset_[0], offset_[1]);
      }
      return;
    }
    if (cmd == "takeoff" && !arg.empty() && std::atoi(arg.c_str()) != id_) {
      return;                                          // takeoff <id>: yalnizca o drone
    }
    if (cmd == "takeoff") {
      // Kalkis noktasi ve yon PX4 offboard + arm'i onayladigi an kilitlenir (updateEngage):
      // o ana kadar EKF oturmamis olabilir; komut anindaki tahmin yanlis olabilir.
      engage_requested_ = true;
      engage_retry_ticks_ = 0;
      takeoff_pending_ = true;
      mode_ = Mode::HOVER;
      RCLCPP_INFO(get_logger(), "takeoff: PX4 onayi bekleniyor, sonra %.0f m'ye cikilacak.", altitude_);
    } else if (cmd == "formation") {
      if (mode_ != Mode::HOVER && mode_ != Mode::FORMATION) {
        RCLCPP_WARN(get_logger(), "formation: once takeoff.");
        return;
      }
      if (is_leader_ && mode_ != Mode::FORMATION) {
        hold_point_ = {p_[0], p_[1], altitude_};
        route_active_ = false;
      }
      holding_ = false;
      mode_ = Mode::FORMATION;
      RCLCPP_INFO(get_logger(), "formasyon (%s)", shape_.c_str());
    } else if (cmd == "ugv") {
      ev_active_ = false;
      suru_ev_ = false;
      ugv_mode_ = true;                                // lider degisirse yeni lider UGV takibini surdurur
      const bool escort = (arg == "eskort");
      if (!is_leader_) {return;}
      if (mode_ != Mode::FORMATION) {
        RCLCPP_WARN(get_logger(), "ugv: once formation.");
        return;
      }
      if (!has_ugv_ || sim_now_ - ugv_fix_t_ > 3.0) {
        RCLCPP_WARN(get_logger(), "ugv: UGV GPS'i yok ya da eski; komut yok sayildi.");
        return;
      }
      carrot_ = p_;
      cdot_ = {0.0, 0.0, 0.0};
      ugv_last_t_ = sim_now_;
      descended_ = false;
      may_descend_ = !escort;                          // 'ugv': lider iner | 'ugv eskort': alcalmaz
      route_active_ = false;
      ugv_active_ = true;
      RCLCPP_INFO(get_logger(), "ugv%s: UGV'ye (%.0f m) yoneliyorum, en fazla %.1f m/s%s.", escort ? " eskort" : "",
        std::hypot(ugv_pos_[0] - p_[0], ugv_pos_[1] - p_[1]), approach_speed_,
        escort ? ", seyir irtifasinda (alcalmadan)" : "");
    } else if (cmd == "go") {
      if (!is_leader_) {return;}
      ugv_active_ = false;
      ev_active_ = false;
      if (mode_ != Mode::FORMATION) {
        RCLCPP_WARN(get_logger(), "go: once formation.");
        return;
      }
      buildRoute();
      route_start_ = {hold_point_[0] - route_wp_[0][0], hold_point_[1] - route_wp_[0][1]};
      route_t0_ = sim_now_;
      route_active_ = true;
      route_done_ = false;
      {
        const double L = route_s_.back();
        route_duration_ = routeTime();
        char ev[96];
        std::snprintf(ev, sizeof(ev), "route_start %.3f %.3f %.2f %.2f",
          hold_point_[0], hold_point_[1], L, route_duration_);
        publishEvent(ev);
      }
      RCLCPP_INFO(get_logger(), "go: rota %.1f m, %.1f m/s (~%.0f s)", route_s_.back(), leader_speed_,
        route_duration_);
    } else if (cmd == "shape") {
      if (arg != "v" && arg != "line" && arg != "column" && arg != "circle") {
        RCLCPP_WARN(get_logger(), "Bilinmeyen sekil '%s'. Gecerli: V, line, column, circle", arg.c_str());
        return;
      }
      shape_ = arg;
      updateOffset();
      RCLCPP_INFO(get_logger(), "sekil %s, ofsetim (%.1f, %.1f)", shape_.c_str(), offset_[0], offset_[1]);
    } else if (cmd == "hold") {
      hover_point_ = p_;
      git_tirmanis_ = false;
      route_active_ = false;
      ugv_active_ = false;
      ev_active_ = false;
      suru_ev_ = false;
      if (mode_ != Mode::IDLE && mode_ != Mode::LAND) {mode_ = Mode::HOVER;}
      RCLCPP_INFO(get_logger(), "hold: (%.1f, %.1f, %.1f)'de sabit.", p_[0], p_[1], p_[2]);
    } else if (cmd == "suru_bekle") {
      if (mode_ != Mode::FORMATION) {return;}
      ugv_mode_ = false;                               // lider degisirse yeni lider de yerinde bekler
      suru_ev_ = false;
      if (!is_leader_) {return;}
      route_active_ = false;
      ugv_active_ = false;
      ev_active_ = false;
      hold_point_ = {p_[0], p_[1], altitude_};
      RCLCPP_INFO(get_logger(), "suru_bekle: suru (%.1f, %.1f, %.0f m)'de bekliyor.", p_[0], p_[1], altitude_);
    } else if (cmd == "home" && arg == "suru") {
      if (mode_ != Mode::FORMATION || !home_set_) {return;}   // formasyonda degilim: suruyle donmem
      suru_ev_ = true;                                 // lider degisirse yeni lider eve goturur
      ugv_mode_ = false;
      if (!is_leader_ || ev_active_) {return;}         // takipci formasyonda izler; tekrar komut yok sayilir
      startEv();
      RCLCPP_INFO(get_logger(), "home suru: suruyu kalkis noktamin ustune (%.1f, %.1f, %.0f m) goturuyorum (%.0f m).",
        home_[0], home_[1], altitude_, std::hypot(home_[0] - p_[0], home_[1] - p_[1]));
    } else if (cmd == "home") {
      if (mode_ == Mode::IDLE || mode_ == Mode::LAND || !home_set_) {
        RCLCPP_WARN(get_logger(), "home: once takeoff.");
        return;
      }
      route_active_ = false;
      ugv_active_ = false;
      ev_active_ = false;
      suru_ev_ = false;
      mode_ = Mode::HOME;
      RCLCPP_INFO(get_logger(), "home: (%.1f, %.1f)'nin ustune, %.0f m'ye donuluyor.", home_[0], home_[1],
        altitude_ + home_climb_ * (id_ - 1));
    } else if (cmd == "land") {
      publishVehicleCommand(VehicleCommand::VEHICLE_CMD_NAV_LAND, 0.0f);
      route_active_ = false;
      ugv_active_ = false;
      ev_active_ = false;
      mode_ = Mode::LAND;
      RCLCPP_INFO(get_logger(), "land");
    } else {
      RCLCPP_WARN(get_logger(), "Bilinmeyen komut '%s'. Gecerli: takeoff [id], formation, go, ugv [eskort], "
        "inis <id> <ileri> <sol> [yukseklik], git <id> <x> <y> <z>, katil <id>, devral <id>, shape <ad>, hold, "
        "suru_bekle, home [suru], land",
        msg->data.c_str());
    }
  }

  // 'inis <k> <ileri> <sol> [yukseklik]': k ben isem formasyondan ayrilip hedef UGV'ye alcalirim
  // (zaten ayrildiysam yalnizca hedef yukseklik/ofset guncellenir); degilsem k'yi suruden cikaririm.
  void onLandCommand(int k, std::istringstream & is)
  {
    double f = 0.0, l = 0.0, h = 0.0;
    if (k < 1 || !(is >> f >> l)) {
      RCLCPP_WARN(get_logger(), "inis: kullanim 'inis <id> <ileri> <sol> [yukseklik]'");
      return;
    }
    if (!(is >> h)) {h = observe_height_;}
    if (k != id_) {
      if (mode_ != Mode::SOLO) {onMemberLeft(k);}
      return;
    }
    if (mode_ == Mode::SOLO) {
      if (std::abs(h - observe_z_) > 1e-3 || std::abs(f - tgt_fwd_) > 1e-3 || std::abs(l - tgt_left_) > 1e-3) {
        RCLCPP_WARN(get_logger(), "inis: hedef guncellendi: UGV'nin %.0f m ustu, (ileri %.1f, sol %.1f)", h, f, l);
      }
      observe_z_ = h;  tgt_fwd_ = f;  tgt_left_ = l;
      return;
    }
    if (mode_ != Mode::FORMATION && mode_ != Mode::HOVER) {
      RCLCPP_WARN(get_logger(), "inis: once takeoff/formation.");
      return;
    }
    if (!has_ugv_ || sim_now_ - ugv_fix_t_ > 3.0) {
      RCLCPP_WARN(get_logger(), "inis: UGV GPS'i yok ya da eski; komut yok sayildi.");
      return;
    }
    observe_z_ = h;  tgt_fwd_ = f;  tgt_left_ = l;
    carrot_ = p_;
    cdot_ = {v_[0], v_[1], 0.0};                       // formasyonun hiziyla devam (sarsintisiz)
    ugv_last_t_ = sim_now_;
    descended_ = false;
    may_descend_ = true;
    route_active_ = false;
    ev_active_ = false;
    suru_ev_ = false;
    ugv_active_ = true;
    is_leader_ = false;
    parents_.clear();
    mode_ = Mode::SOLO;
    char ev[64];
    std::snprintf(ev, sizeof(ev), "inise_ayrildi %d", id_);
    publishEvent(ev);
    RCLCPP_WARN(get_logger(), "INIS: formasyondan ayrildim; hedef UGV'nin %.0f m ustu, UGV'ye gore (ileri %.1f, sol %.1f), "
      "hedefe %.0f m.", h, f, l, std::hypot(ugv_pos_[0] - p_[0], ugv_pos_[1] - p_[1]));
  }

  // Liderin slotu orijinde; order_'daki siraya gore slotlar (baslangicta takipciler numara sirasiyla).
  void updateOffset()
  {
    const auto S = orderedSlots(static_cast<int>(order_.size()));
    const auto pos = std::find(order_.begin(), order_.end(), id_) - order_.begin();
    offset_ = (pos < static_cast<long>(S.size())) ? S[pos] : Vec3{0, 0, 0};
  }

  // ---- PX4 arayuzu (drone_mission ile ayni) -----------------------------------------
  void readOwnState()
  {
    const auto & lp = *local_pos_;
    double e0 = 0.0, n0 = 0.0;
    llToEnu(lp.ref_lat, lp.ref_lon, datum_lat_, datum_lon_, e0, n0);
    const double u0 = static_cast<double>(lp.ref_alt) - datum_alt_;
    p_ = {lp.y + e0, lp.x + n0, -lp.z + u0};           // NED -> ortak ENU
    v_ = {lp.vy, lp.vx, -lp.vz};
  }

  static void llToEnu(double lat, double lon, double lat0, double lon0, double & east, double & north)
  {
    constexpr double kA = 6378137.0;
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

  Vec3 limit(Vec3 v) const
  {
    const double nh = norm(v);
    if (nh > v_max_) {v = mul(v, v_max_ / nh);}
    v[2] = std::clamp(v[2], -vz_down_, vz_up_);
    return v;
  }

  double age(const SwarmState & m) const
  {
    return sim_now_ - (m.header.stamp.sec + m.header.stamp.nanosec * 1e-9);
  }

  SwarmState baseState() const
  {
    SwarmState m;
    m.header.stamp.sec = static_cast<int32_t>(std::floor(sim_now_));
    m.header.stamp.nanosec = static_cast<uint32_t>((sim_now_ - std::floor(sim_now_)) * 1e9);
    m.header.frame_id = "swarm_enu";
    m.id = static_cast<uint8_t>(id_);
    m.mode = static_cast<uint8_t>(mode_);
    m.p = toMsg(p_);
    m.v = toMsg(v_);
    m.xi = toMsg(p_);
    m.zeta = toMsg(v_);
    m.psi = psi_;  m.dpsi = dpsi_;  m.ddpsi = ddpsi_;
    m.armed = control_mode_.flag_armed;
    m.offboard = control_mode_.flag_control_offboard_enabled;
    m.preflight_ok = preflight_ok_;
    m.target_err = target_err_;
    m.leader_id = static_cast<uint8_t>(leader_id_);
    if (mode_ != Mode::SOLO && mode_ != Mode::RELEASED && !rejoin_pending_) {
      for (int j : order_) {m.order.push_back(static_cast<uint8_t>(j));}
    }
    for (int p : parents_) {m.parents.push_back(static_cast<uint8_t>(p));}
    return m;
  }

  void updateEngage()
  {
    if (!engage_requested_) {return;}
    if (control_mode_.flag_control_offboard_enabled && control_mode_.flag_armed) {
      engage_requested_ = false;
      if (takeoff_pending_) {
        hover_point_ = {p_[0], p_[1], altitude_};
        if (!home_set_) {                              // ev = ilk kalkis (dogus) noktasi; UGV'den yeniden
          home_ = {p_[0], p_[1], 0.0};                 // kalkista degismez ('home' dogusa doner)
          home_set_ = true;
        }
        yaw_ = std::isfinite(local_pos_->heading) ? local_pos_->heading : 0.0f;
        takeoff_pending_ = false;
        RCLCPP_INFO(get_logger(), "Offboard + arm onaylandi: (%.1f, %.1f)'den %.0f m'ye cikiliyor.",
          p_[0], p_[1], altitude_);
      } else {
        RCLCPP_INFO(get_logger(), "Offboard + arm onaylandi.");
      }
      return;
    }
    if (setpoint_count_ < 10 || --engage_retry_ticks_ > 0) {return;}
    engage_retry_ticks_ = 50;
    publishVehicleCommand(VehicleCommand::VEHICLE_CMD_DO_SET_MODE, 1.0f, 6.0f);
    if (!control_mode_.flag_armed) {
      publishVehicleCommand(VehicleCommand::VEHICLE_CMD_COMPONENT_ARM_DISARM, 1.0f);
    }
    RCLCPP_INFO(get_logger(), "Offboard + arm isteniyor...");
  }

  void publishOffboardControlMode()
  {
    OffboardControlMode m{};
    m.position = false;
    m.velocity = true;
    m.acceleration = false;
    m.attitude = false;
    m.body_rate = false;
    m.timestamp = get_clock()->now().nanoseconds() / 1000;
    offboard_pub_->publish(m);
  }

  void publishSetpoint(const Vec3 & v, const Vec3 & a)
  {
    constexpr float kNan = std::numeric_limits<float>::quiet_NaN();
    TrajectorySetpoint m{};
    m.position = {kNan, kNan, kNan};
    m.velocity = {static_cast<float>(v[1]), static_cast<float>(v[0]), static_cast<float>(-v[2])};  // ENU -> NED
    m.acceleration = {static_cast<float>(a[1]), static_cast<float>(a[0]), static_cast<float>(-a[2])};
    m.yaw = yaw_;
    m.timestamp = get_clock()->now().nanoseconds() / 1000;
    setpoint_pub_->publish(m);
    if (setpoint_count_ < 10) {++setpoint_count_;}
  }

  // Suruye olay bildirimi (/swarm/event): "uav_<id> <metin>"; test akisi bunlari bekler
  void publishEvent(const std::string & text)
  {
    std_msgs::msg::String m;
    m.data = "uav_" + std::to_string(id_) + " " + text;
    event_pub_->publish(m);
  }

  void publishVehicleCommand(uint16_t command, float param1, float param2 = 0.0f)
  {
    VehicleCommand m{};
    m.param1 = param1;
    m.param2 = param2;
    m.command = command;
    m.target_system = static_cast<uint8_t>(target_system_);
    m.target_component = 1;
    m.source_system = 1;
    m.source_component = 1;
    m.from_external = true;
    m.timestamp = get_clock()->now().nanoseconds() / 1000;
    command_pub_->publish(m);
  }

  void logStatus()
  {
    static const char * names[] = {"BEKLE", "HAVADA", "FORMASYON", "INIS", "EVE DONUS", "DEVREDILDI", "SOLO INIS"};
    if (mode_ == Mode::SOLO) {
      RCLCPP_INFO_THROTTLE(get_logger(), *get_clock(), 2000,
        "[%s] %s | hedefe %.2f m%s | konum (%.1f, %.1f, %.1f)", names[static_cast<int>(mode_)],
        descended_ ? "hedef UGV'nin ustune alcaliyor" : "hedef UGV'ye yaklasiyor", target_err_,
        cbf_active_ ? " | CBF devrede" : "", p_[0], p_[1], p_[2]);
    } else if (mode_ == Mode::FORMATION) {
      if (is_leader_) {
        RCLCPP_INFO_THROTTLE(get_logger(), *get_clock(), 2000,
          "[%s] %s | rotadan sapma %.2f m | konum (%.1f, %.1f, %.1f)", names[static_cast<int>(mode_)],
          ugv_active_ ? (descended_ ? "UGV gozlemi" : "UGV'ye yaklasma") : (route_active_ ? "rotada" : "bekleme noktasinda"),
          target_err_, p_[0], p_[1], p_[2]);
      } else {
        RCLCPP_INFO_THROTTLE(get_logger(), *get_clock(), 2000,
          "[%s] slotuma uzaklik %.2f m%s | konum (%.1f, %.1f, %.1f)", names[static_cast<int>(mode_)],
          target_err_, cbf_active_ ? " | CBF devrede" : (holding_ ? " | komsu yok, bekliyor" : ""),
          p_[0], p_[1], p_[2]);
      }
    } else {
      RCLCPP_INFO_THROTTLE(get_logger(), *get_clock(), 5000, "[%s] konum (%.1f, %.1f, %.1f)",
        names[static_cast<int>(mode_)], p_[0], p_[1], p_[2]);
    }
  }

  static std::string lower(std::string s)
  {
    std::transform(s.begin(), s.end(), s.begin(), [](unsigned char c) {return std::tolower(c);});
    return s;
  }

  // ---- uyeler ------------------------------------------------------------------------
  rclcpp::Publisher<OffboardControlMode>::SharedPtr offboard_pub_;
  rclcpp::Publisher<TrajectorySetpoint>::SharedPtr setpoint_pub_;
  rclcpp::Publisher<VehicleCommand>::SharedPtr command_pub_;
  rclcpp::Publisher<SwarmState>::SharedPtr state_pub_;
  rclcpp::Publisher<std_msgs::msg::String>::SharedPtr event_pub_;
  rclcpp::Subscription<VehicleLocalPosition>::SharedPtr local_pos_sub_;
  rclcpp::Subscription<VehicleControlMode>::SharedPtr control_mode_sub_;
  rclcpp::Subscription<VehicleStatus>::SharedPtr vehicle_status_sub_;
  rclcpp::Subscription<rosgraph_msgs::msg::Clock>::SharedPtr clock_sub_;
  std::chrono::steady_clock::time_point saat_abone_t_;

  void aboneSaat()
  {
    clock_sub_.reset();
    clock_sub_ = create_subscription<rosgraph_msgs::msg::Clock>(
      "/clock", rclcpp::ClockQoS(),
      [this](const rosgraph_msgs::msg::Clock::SharedPtr m) {
        sim_now_ = m->clock.sec + m->clock.nanosec * 1e-9;
        has_clock_ = true;
      });
    saat_abone_t_ = std::chrono::steady_clock::now();
  }
  rclcpp::Subscription<std_msgs::msg::String>::SharedPtr command_sub_;
  std::vector<rclcpp::Subscription<SwarmState>::SharedPtr> peer_subs_;
  rclcpp::TimerBase::SharedPtr timer_;

  int id_{1}, leader_id_{1}, n_drones_{3}, target_system_{1};
  bool is_leader_{false};
  std::vector<int> parents_, peers_;
  double altitude_{30.0}, spacing_{5.0}, kpos_{0.95}, v_max_{5.0}, vz_up_{3.0}, vz_down_{1.5};
  double ds_{2.5}, gamma_{1.0}, range_{12.0}, max_age_{0.5}, home_climb_{3.0};
  double corner_radius_{12.0}, leader_speed_{2.0}, ramp_time_{3.0};
  double datum_lat_{0.0}, datum_lon_{0.0}, datum_alt_{0.0};
  std::string shape_{"v"};
  Vec3 offset_{0, 0, 0};

  std::optional<VehicleLocalPosition> local_pos_;
  VehicleControlMode control_mode_{};
  bool preflight_ok_{false};
  double sim_now_{0.0};
  bool has_clock_{false};
  Vec3 p_{0, 0, 0}, v_{0, 0, 0};

  Mode mode_{Mode::IDLE};
  Vec3 hover_point_{0, 0, 0}, hold_point_{0, 0, 0};
  Vec3 git_bas_{0, 0, 0};                              // 'git' komutunun basladigi yer (once dikey tirmanis)
  bool rejoin_pending_{false};                         // 'katil': sira komsudan bekleniyor
  double rejoin_t_{0.0}, sira_fark_t_{-1.0};           // katil istegi ani; sira liderden farkli olali beri
  bool git_tirmanis_{false};
  bool holding_{false};
  bool cbf_active_{false};
  double target_err_{0.0};
  float yaw_{0.0f};
  bool engage_requested_{false};
  bool takeoff_pending_{false};
  Vec3 home_{0, 0, 0};
  bool home_set_{false};
  int engage_retry_ticks_{0};
  int setpoint_count_{0};

  std::map<int, SwarmState> inbox_;
  double psi_{0.0}, dpsi_{0.0}, ddpsi_{0.0};

  std::vector<std::array<double, 2>> route_wp_, route_pts_;
  std::vector<double> route_s_;
  std::array<double, 2> route_start_{0, 0};
  bool route_active_{false};
  // UGV takibi ve devir
  rclcpp::Subscription<std_msgs::msg::String>::SharedPtr handover_sub_;
  rclcpp::Subscription<sensor_msgs::msg::NavSatFix>::SharedPtr ugv_fix_sub_;
  rclcpp::Subscription<nav_msgs::msg::Odometry>::SharedPtr ugv_odom_sub_;
  bool ugv_active_{false}, has_ugv_{false}, descended_{false}, follower_hold_alt_{true};
  bool ugv_mode_{false}, may_descend_{false};
  bool ev_active_{false}, suru_ev_{false};        // 'home suru': lider suruyu eve goturuyor
  double ev_last_t_{0.0};
  std::vector<int> order_;                             // slot sirasi: [0] lider
  std::string graph_kind_{"wing"};
  Vec3 ugv_pos_{0, 0, 0}, carrot_{0, 0, 0}, cdot_{0, 0, 0};
  double ugv_yaw_{0.0}, ugv_speed_{0.0}, ugv_fix_t_{-1.0}, ugv_odom_t_{-1.0}, ugv_last_t_{0.0}, ugv_gap_{0.0};
  double observe_height_{15.0}, observe_right_{5.0}, descend_distance_{40.0};
  double observe_z_{15.0};                             // UGV'nin ustunde hedef yukseklik (inis komutuyla degisir)
  // mesafe sensorleri
  std::vector<std::string> range_topics_;
  std::vector<engel::Olcum> olcum_;
  engel::Ayar engel_ayar_;
  std::vector<rclcpp::Subscription<sensor_msgs::msg::LaserScan>::SharedPtr> range_subs_;
  double obstacle_dist_{3.0}, obstacle_climb_{1.2};
  bool obstacle_{false};
  rclcpp::Publisher<std_msgs::msg::String>::SharedPtr engel_pub_;
  double engel_rapor_t_{-1.0};

  // /uav_<id>/engel: neden alcalmiyor, engel nerede, ne yapiyor, ne zaman devam eder (insan icin)
  void publishEngelRaporu(const engel::Durum & ed, bool engel_var)
  {
    std::string baslik, yapilan, devam;
    if (ed.yatay) {
      baslik = "ENGELE DOGRU GITMIYOR";
      yapilan = "Engele dogru hizini kesti ve 1 m/s ile yukseliyor; hedefine engelin yanindan devam ediyor.";
      devam = "Engel uzaklasinca hedefine yonelir ve alcalmaya devam eder.";
    } else if (ed.asagi) {
      baslik = "ALCALMIYOR";
      yapilan = ed.asagi_yakin ?
        "Engele 2 m'den fazla yaklasmamak icin 0.5 m/s ile yukseliyor; hedefine yatayda devam ediyor." :
        "Alcalmayi durdurdu; hedefine yatayda gitmeye devam ediyor.";
      devam = "Engelin ustunden gecince (altinda 3 m bosluk olunca) alcalma kendiliginden devam eder.";
    }
    const std::array<double, 3> p{p_[0], p_[1], p_[2]};
    const double psi = local_pos_ && std::isfinite(local_pos_->heading) ? M_PI / 2.0 - local_pos_->heading : 0.0;
    std_msgs::msg::String m;
    m.data = engel::raporJson(sim_now_, "inise alcalma (formation_agent)", p, p_[2] - ugv_pos_[2],
      engel_var ? engel::engelNesneleri(ed, p, psi) : std::string(), baslik, yapilan, devam);
    engel_pub_->publish(m);
  }

  // engel durumu: drone ortak ENU'da (p_, v_), zemin = UGV'nin yuksekligi, suru drone'lari ayiklanir
  engel::Durum obstacleState() const
  {
    std::vector<std::array<double, 3>> suru;
    for (const auto & [j, m] : inbox_) {
      if (j != id_) {suru.push_back({m.p.x, m.p.y, m.p.z});}
    }
    const double psi = local_pos_ && std::isfinite(local_pos_->heading) ? M_PI / 2.0 - local_pos_->heading : 0.0;
    return engel::degerlendir(olcum_, engel_ayar_, sim_now_, {p_[0], p_[1], p_[2]}, {v_[0], v_[1], v_[2]}, psi,
      p_[2] - ugv_pos_[2], suru);
  }
  double tgt_fwd_{0.0}, tgt_left_{-5.0};               // hedef: UGV + yonune gore (ileri, sol) [m]
  double approach_speed_{4.0}, approach_accel_{1.0}, turn_rate_{0.3}, descent_rate_{1.0};
  bool route_done_{false};
  double route_duration_{0.0};
  double route_t0_{0.0};
};

}  // namespace move_drone

int main(int argc, char ** argv)
{
  rclcpp::init(argc, argv);
  rclcpp::spin(std::make_shared<move_drone::FormationAgent>());
  rclcpp::shutdown();
  return 0;
}
