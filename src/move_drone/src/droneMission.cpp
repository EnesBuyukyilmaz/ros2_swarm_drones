// Drone'u kara aracinin (a200_0000) hover_height metre ustune (UGV'ye gore
// hover_offset_right saga, hover_offset_forward ileri kaydirilmis) goturur ve
// orada tutar; 'otonom_inis' ile MATLAB optimizer'inin planlarini izler.
//
// Baslatildiginda: offboard + arm, once bulundugu yerde hedef irtifaya
// tirmanir, sonra UGV'nin ustune yatay gecer ve orada asili kalir. Yerden
// dogrudan capraz kalkmiyoruz; UGV birkac metre otede oldugu icin alcakta
// yatay hareket aracla carpisma riski tasir.
//
// Basarisiz inisi algilama ve yeniden deneme (retry_max > 0):
//   INIS_BEKLE / INIS_TAKIP: hedef tag (buyuk ya da kucuk: tag_id / small_tag_id) tag_lost_timeout
//     (3 s) gorulmezse; ilk plan land_wait_timeout (10 s) gelmezse; MATLAB'in son plani biteli
//     plan_stale_timeout (3 s) olup yenisi gelmezse (drone pad'in ustunde asili kalirdi)
//   SON_YAKLASMA: mevcut zaman asimlari (UGV durmadi, hizalanamadi, frenleme gelmedi)
//   KONMA: tag ile olculen pad'e yatay uzaklik pad_miss_distance (0.45 m) ustunde ve pad'e 0.6 m'den
//     yakin (pad'in yanina konuyor); ya da konduktan sonra pad'in 0.3 m'den fazla altinda (zemine indi)
//   -> UGV birakilir (yoluna devam), drone UGV'yi izleyerek bekleme noktasinin retry_height (8 m)
//      ustune yukselir (yerdeyse yeniden arm + offboard), oraya varinca tag goruldugunde inis bastan
//      baslar. retry_max (3) deneme bitince 'INIS_BASARISIZ': hover_height'ta UGV'yi izleyerek bekler.
//   Ayrica inis basladiktan landing_timeout (90 s) sonra hala INDI olunmadiysa (hangi asamada olursa
//   olsun) ayni yeniden deneme. retry_height varsayilan hover_height (15 m): drone bekleme noktasina
//   doner, tag'i yeniden gorunce inisi bastan baslatir.
//
// Hassas inis tag ile (SON_YAKLASMA, UGV durduktan sonra): pad konumu yalnizca tag'den (MATLAB /landing/pad;
//   2 m'den yakinda kucuk tag). Taze olcum yoksa (tag kadraj disinda) inilmez: TAG ARAMA -> drone yukselir
//   (en fazla pad + tag_search_max_height) ve inilen UGV'nin kendi GPS'ine (target_ugv_fix_topic, or.
//   /a200_0001/sensors/gps_0/fix; yoksa bulundugu yerde) yonelir; tag yeniden okununca ona hizalanip
//   alcalir. tag_search_timeout (20 s) icinde bulunamazsa yeniden deneme. GPS yalnizca tag'i bulmak icin
//   (gercekte hassas inise yetmez; liderin GPS'i + formasyon ofseti formasyon degisince yanlis da olur).
// Inisin dogrulanmasi (her drone kendi UGV'sinin GPS'iyle, digerlerinden bagimsiz; kaba kontrol):
//     konunca: UGV'nin GPS'ine yatayda landed_max_offset (2 m) disindaysa -> yeniden deneme
//     INDI'de (drone'un ham GPS'i, drone_fix_topic; PX4 EKF'si yerdeyken durgun varsaydigi icin degil):
//       UGV landed_follow_distance (2 m) gittigi halde drone onun yarisi kadar gitmediyse ya da
//       UGV'ye uzaklik landed_max_offset + 0.5 m'yi gectiyse (dustu / pad'de degil) -> yeniden deneme
//   Yeniden deneme: kalkip UGV'yi izleyerek 15 m'ye cikar, tag gorulunce yeniden iner.
//
// Engel (range_topics: /uav_<k>/mesafe/{asagi,ileri,yatay,yukari}, bkz. include/move_drone/engel.hpp):
//   GECIS / BEKLEME / INIS_BEKLE / INIS_TAKIP / SON_YAKLASMA'da (zemine 4 m'den yakin degilken) yatay
//   halkada hiza gore buyuyen esikten (2 m + v*1 s + v^2/6) yakin ya da asagida 3 m'den yakin, zeminden
//   3 m'den yuksek bir sey (agac tepesi) gorulurse 'ENGEL_KACIS': yatayda durulur, engel temizlenene kadar yukselinir
//   (yukari kapaliysa engelden uzaga yana kacilir); her kacista en az 3 m yukselinir. Temizlik, tetiklendigi andaki hiz ve yonle
//   degerlendirilir (yavaslayinca engel 'kayboldu' sanilip ayni engele geri gidilmesin). Inis
//   sirasindaysa bu bir yeniden deneme sayilir. Engel 2 s gorulmeyince UGV'yi o irtifada izlemeye
//   doner; UGV'nin ustune varip 3 s engelsiz (altinda agac da yokken) kalinca irtifa 0.5 m/s ile
//   hover_height'a (15 m) iner. GECIS (bekleme noktasina gidis) transit_speed (5 m/s) ile sinirli.
//   Suru drone'larindan gelen yansimalar /swarm/uav_<i>/state konumlarina gore ayiklanir.
//
// Drone'lar arasi ayrilma (swarm_ids, priority_order): baska bir drone yatayda separation_horizontal (2 m)
//   VE dikeyde separation_vertical (2 m) yakindaysa, oncelik sirasinda (priority_order: inis plani, once
//   en dusuk batarya; listede olmayan suru drone'lari hep oncelikli) geride olan drone bulundugu noktada
//   durur (alcalmaz, ilerlemez); oncelikli olan devam eder. Mesafe +0.5 m'yi 1 s asinca kaldigi yerden
//   devam eder (MATLAB drone'un o anki durumundan yeniden planlar). Inmis (disarm) drone'lar, KONMA ve
//   engel kacisi haric.
//
// UGV egimi (ugv_ok_topic, std_msgs/Bool, egim_bekci.py: <ns>/inis_uygun): UGV inise uygun degilse
//   (cok egimli) inis baslamaz; INIS_BEKLE / INIS_TAKIP / SON_YAKLASMA'da ise iptal edilir (deneme
//   sayilmaz): 'EGIM_BEKLEME', drone hover_height'ta (15 m) UGV'yi izleyerek bekler. UGV yeniden uygun
//   olunca tag gorulurse inis kendiliginden yeniden baslar. KONMA'da (pad'e degiyor) iptal edilmez.
//
// Komutlar (std_msgs/String, /drone_command; "komut uav_<k>" yalnizca o drone'a; suru modunda devirden
// once yok sayilir, INDI'de 'ugv_ust' yok sayilir):
//   birak        -> (suru modu) PX4'u suruye geri birakir (formation_agent 'devral'), inis durumu sifirlanir
//   ugv_ust      -> UGV'nin o anki konumunu yeniden alir, ustune ucar;
//                   inisi iptal eder, UGV'yi FollowPath'e (1 m/s) alir
//   otonom_inis  -> UGV'yi landing_ugv_controller'a alir (varsayilan
//                   FollowPath, 1 m/s), /landing/active
//                   yayinlar; ilk plan gelene kadar yerinde bekler, sonra
//                   /landing/trajectory'deki EN SON plani izler
//
// Otomatik inis (auto_landing, varsayilan acik): drone GECIS/BEKLEME'deyken
// tag goruluyor (son auto_landing_tag_window s'de en az
// auto_landing_min_detections tespit) ve UGV auto_landing_min_ugv_speed'den
// hizli gidiyorsa 'otonom_inis' kendiliginden verilir. ugv_ust bir inisi iptal
// ederse otomatik inis UGV durana kadar bekler (hemen yeniden baslamasin).
//   ros2 param set /drone_mission auto_landing false
//
// Son yaklasma ve inis: MATLAB drone - pad < 1 m olunca son plani pad'in sabit
// yavaslamayla durdugu hedefe gore cozer (terminal hiz 0), plani, bitis
// noktasini (/landing/rendezvous, yerel ENU), UGV base_link'inin duracagi yeri
// (/landing/ugv_stop, map) ve frenleme profilini (/landing/ugv_brake
// [t0 v0 a]) yayinlar, planlamayi birakir. UGV iki yoldan biriyle durdurulur
// (final_ugv_stop):
//   profile (varsayilan): UGV'ye ayni hiz profili v(t) = v0 - a (t - t0)
//      joy_teleop/cmd_vel'den (twist_mux'ta Nav2'den oncelikli) verilir; drone
//      son plani ivme ileri beslemesiyle izler, iki arac ayni anda ayni yerde
//      durur. Nav2 hedefi hic iptal edilmez: inis bitip komut kesilince UGV
//      kaldigi yerden devam eder. Asagidaki 1) ve 3) bu modda yoktur.
//   nav2_goal:
//   1) UGV'ye calisan Nav2 hedefinin yerine bulusma noktasini hedef verir
//      (ayni navigator: preempt, UGV durmadan yeni hedefe yonelir); Nav2
//      hedefe varinca (SUCCEEDED) UGV durur. Bu hedef icin controller_server'in
//      xy_goal_tolerance'i gecici olarak meeting_goal_tolerance yapilir, hedef
//      bitince eski degerine doner (diger hedefler etkilenmez).
//   2) Drone'u UGV'nin bulusma noktasina kalan yolu kadar geride tutar (pad'in
//      ustunde kalir); UGV durunca tag ile olculen pad'e (/landing/pad)
//      hizalar ve PX4 Land moduyla indirir.
//   3) Inis algilaninca (vehicle_land_detected / disarm) UGV'yi eski hedefine
//      yeniden gonderir: NavigateThroughPoses ise eski yolun kalan kismindan
//      resume_pose_spacing aralikli ara noktalarla (rota korunur),
//      NavigateToPose ise son noktayla.
//
//   ros2 topic pub --once /drone_command std_msgs/msg/String "{data: ugv_ust}"
//
// UGV konumu /a200_0000/sensors/gps_0/fix'ten gelir. PX4'un lokal NED frame'i
// vehicle_local_position'daki ref_lat/ref_lon/ref_alt etrafinda tanimli; UGV'nin
// lat/lon/alt'i bu referansa gore NED'e cevrilir. Iki GPS de Gazebo'nun ayni
// navsat modelinden geldigi icin irtifalar da ayni referansta. TF'e ve
// navsat_transform'a bagimli degil.
//
// MATLAB (landing.runServer) px4_msgs'i okuyamadigi icin bu node su standart
// topic'leri de yayinlar:
//   /landing/drone_state  nav_msgs/Odometry   PX4 yerel ENU, sim zamani damgali
//   /landing/px4_ref      sensor_msgs/NavSatFix  EKF orijini (kalici)
//   /landing/ugv_plan     nav_msgs/Path       /a200_0000/plan'in kalici kopyasi
//   /landing/active       std_msgs/Bool       inis aktif mi (kalici)
//
// Suru modu (swarm_mode:=true): node baslangicta hicbir sey gondermez (SURU_BEKLE);
// drone'u formation_agent ucurur. /swarm/handover'a bu drone'un adi ("uav_<target_system>")
// gelince ayni anda agent PX4'u birakir, bu node bulundugu yerde tutarak devralir (BEKLEME)
// ve otomatik inis kosullari (tag + UGV hareketi) saglaninca inisi yapar. Faz degisimleri
// /landing/phase'e (std_msgs/String, kalici) yazilir; suru gorevi INDI'yi bekler.
//
// Birden cok inen drone (her biri kendi drone_mission'i ve MATLAB sunucusuyla):
//   landing_ns  /landing yerine (or. /landing/uav_3): bu node'un ve MATLAB'in butun
//               /landing/* topic'leri bu onekle
//   tag_id      yalnizca bu ID'li tag tespitleri sayilir (hedef UGV'nin pad'i); -1: hepsi
//   Takipci UGV'ye inis: UGV topic'leri liderinki (a200_0000) kalir; MATLAB'a hedef UGV'nin
//   tag frame'i verilir, tag ile GPS arasindaki fark (= lider ile takipci arasi) yolu kaydirir.
//   hover_offset_forward/right takipcinin lidere gore yeri (iptalde UGV'nin ustune donus icin).
//
// DIKKAT: move_drone ve pidControl da /uav_1/fmu/in/trajectory_setpoint'e
// yazar; bu node'la ayni anda calistirmayin.

#include <algorithm>
#include <array>
#include <cctype>
#include <chrono>
#include <cmath>
#include <cstdio>
#include <deque>
#include <limits>
#include <map>
#include <memory>
#include <optional>
#include <sstream>
#include <string>
#include <vector>

#include "nav_msgs/msg/odometry.hpp"
#include "nav_msgs/msg/path.hpp"
#include "action_msgs/msg/goal_status.hpp"
#include "action_msgs/msg/goal_status_array.hpp"
#include "apriltag_msgs/msg/april_tag_detection_array.hpp"
#include "geometry_msgs/msg/point_stamped.hpp"
#include "geometry_msgs/msg/pose_stamped.hpp"
#include "geometry_msgs/msg/twist_stamped.hpp"
#include "nav2_msgs/action/navigate_through_poses.hpp"
#include "nav2_msgs/action/navigate_to_pose.hpp"
#include "px4_msgs/msg/offboard_control_mode.hpp"
#include "px4_msgs/msg/trajectory_setpoint.hpp"
#include "px4_msgs/msg/vehicle_command.hpp"
#include "px4_msgs/msg/vehicle_control_mode.hpp"
#include "px4_msgs/msg/vehicle_land_detected.hpp"
#include "px4_msgs/msg/vehicle_local_position.hpp"
#include "rclcpp/rclcpp.hpp"
#include "rclcpp_action/rclcpp_action.hpp"
#include "rosgraph_msgs/msg/clock.hpp"
#include "sensor_msgs/msg/nav_sat_fix.hpp"
#include "std_msgs/msg/bool.hpp"
#include "std_msgs/msg/float64_multi_array.hpp"
#include "std_msgs/msg/string.hpp"
#include "trajectory_msgs/msg/multi_dof_joint_trajectory.hpp"
#include "sensor_msgs/msg/laser_scan.hpp"
#include "swarm_interfaces/msg/swarm_state.hpp"
#include "move_drone/engel.hpp"

using namespace std::chrono_literals;

namespace move_drone
{

using action_msgs::msg::GoalStatus;
using action_msgs::msg::GoalStatusArray;
using apriltag_msgs::msg::AprilTagDetectionArray;
using geometry_msgs::msg::PointStamped;
using geometry_msgs::msg::PoseStamped;
using nav2_msgs::action::NavigateThroughPoses;
using nav2_msgs::action::NavigateToPose;
using px4_msgs::msg::VehicleLandDetected;
using px4_msgs::msg::OffboardControlMode;
using px4_msgs::msg::TrajectorySetpoint;
using px4_msgs::msg::VehicleCommand;
using px4_msgs::msg::VehicleControlMode;
using px4_msgs::msg::VehicleLocalPosition;
using sensor_msgs::msg::NavSatFix;
using trajectory_msgs::msg::MultiDOFJointTrajectory;

class DroneMission : public rclcpp::Node
{
public:
  DroneMission()
  : Node("drone_mission")
  {
    hover_height_ = declare_parameter<double>("hover_height", 15.0);
    // Bekleme noktasi UGV'ye gore (UGV'nin baktigi yon, odometri yaw'i):
    // saga (+) / sola (-) ve ileri (+) / geri (-) [m].
    offset_right_ = declare_parameter<double>("hover_offset_right", 5.0);
    offset_forward_ = declare_parameter<double>("hover_offset_forward", 0.0);
    // Bu mesafenin altina inince faz gecisi yapilir (tirmanma bitti / varildi).
    tolerance_ = declare_parameter<double>("arrival_tolerance", 0.5);
    // UGV GPS'i ~1 Hz yayinliyor; bundan eski fix ile hedef hesaplanmaz.
    fix_timeout_ = declare_parameter<double>("ugv_fix_timeout", 3.0);
    // MAV_SYS_ID; vehicle_status_v2'deki system_id ile ayni olmali.
    target_system_ = declare_parameter<int>("target_system", 1);
    // Plan bittikten sonra (tag gorunmuyor, yeni plan yok) son hizla en fazla
    // bu kadar devam edilir, sonra o noktada beklenir [s].
    max_extrapolation_ = declare_parameter<double>("landing_max_extrapolation", 2.0);
    // Ulastiginda bundan eski plan reddedilir: gec gelen plan setpoint'i sicratir [s].
    max_plan_age_ = declare_parameter<double>("landing_max_plan_age", 0.5);
    // Iniste UGV'ye secilecek Nav2 controller'i: FollowPath (1 m/s)
    // ya da FollowPathPrecise (0.5 m/s). MATLAB hizi bu secimden okur.
    landing_controller_ = declare_parameter<std::string>("landing_ugv_controller", "FollowPath");
    // Otomatik inis kosullari (bkz. dosya basi). auto_landing calisirken de
    // degistirilebilir.
    declare_parameter<bool>("auto_landing", true);
    auto_min_ugv_speed_ = declare_parameter<double>("auto_landing_min_ugv_speed", -1.0);
    auto_tag_window_ = declare_parameter<double>("auto_landing_tag_window", 0.5);
    auto_min_detections_ = declare_parameter<int>("auto_landing_min_detections", 3);
    // Son yaklasma (bkz. dosya basi)
    align_tol_ = declare_parameter<double>("final_align_tolerance", 0.10);
    align_timeout_ = declare_parameter<double>("final_align_timeout", 6.0);
    tag_fresh_ = declare_parameter<double>("final_tag_max_age", 1.0);         // pad olcumu bu kadar taze [s]
    // hizalanma yuksekligi: pad + bu [m]. 0.5 m'de kamera kucuk tag'in okunma sinirindaydi (~0.5 m): olcum
    // kesilip gurultulu geliyor, drone 0.2-0.5 m hatayla hizalanamayip tag arama dongusune giriyordu.
    // Son kismi PX4 Land dikey iner.
    align_height_ = declare_parameter<double>("final_align_height", 1.0);
    align_total_ = declare_parameter<double>("final_align_total_timeout", 40.0);   // UGV durduktan sonra toplam
    tag_search_height_ = declare_parameter<double>("tag_search_max_height", 8.0);  // arama tavani: pad + [m]
    tag_search_timeout_ = declare_parameter<double>("tag_search_timeout", 20.0);
    final_timeout_ = declare_parameter<double>("final_timeout", 25.0);
    resume_spacing_ = declare_parameter<double>("resume_pose_spacing", 5.0);
    // Bulusma hedefinin Nav2 xy toleransi [m]; <= 0: controller_server'a dokunulmaz.
    meeting_tol_ = declare_parameter<double>("meeting_goal_tolerance", 0.05);
    // UGV'yi son yaklasmada durdurma yolu: "profile" ya da "nav2_goal"
    stop_profile_ = declare_parameter<std::string>("final_ugv_stop", "profile") != "nav2_goal";
    const auto ugv_hold_topic = declare_parameter<std::string>(
      "ugv_hold_topic", "/a200_0000/joy_teleop/cmd_vel");
    // Konarken pad'e bu yukseklikten yakinsa motorlar dogrudan kapatilir
    // (PX4'un inis algilamasi pad ustunde gec/hic tetiklenmeyebiliyor) [m].
    disarm_height_ = declare_parameter<double>("final_disarm_height", 0.10);
    // Konma hareketten de anlasilir (pad yuksekligi tahmini yokusta/kaymada
    // eskiyebilir): PX4 Land'de drone hep alcalir; Land komutundan beri en az
    // touchdown_min_descent alcalmis ve touchdown_still_time boyunca hizi
    // touchdown_still_speed'in altindaysa bir seye oturmustur -> motorlar kapatilir.
    still_time_ = declare_parameter<double>("touchdown_still_time", 1.0);
    still_speed_ = declare_parameter<double>("touchdown_still_speed", 0.1);
    min_descent_ = declare_parameter<double>("touchdown_min_descent", 0.25);
    // MATLAB cfg.landing.targetHeight ile ayni: bulusma noktasi = pad + bu [m]. final_align_height ile de ayni
    // (1.0): yorunge hizalanma yuksekliginde biter, drone sonda yukselmez.
    target_height_ = declare_parameter<double>("landing_target_height", 1.0);
    // Suru modu (bkz. dosya basi)
    swarm_mode_ = declare_parameter<bool>("swarm_mode", false);
    const auto handover_topic = declare_parameter<std::string>("handover_topic", "/swarm/handover");

    const auto px4_ns = declare_parameter<std::string>("px4_namespace", "/uav_1");
    const auto ugv_fix_topic = declare_parameter<std::string>(
      "ugv_fix_topic", "/a200_0000/sensors/gps_0/fix");
    const auto command_topic = declare_parameter<std::string>(
      "command_topic", "/drone_command");
    const auto ugv_plan_topic = declare_parameter<std::string>(
      "ugv_plan_topic", "/a200_0000/plan");
    const auto controller_topic = declare_parameter<std::string>(
      "ugv_controller_topic", "/a200_0000/controller_selector");
    const auto tag_topic = declare_parameter<std::string>(
      "tag_detection_topic", "/x500/detections");
    const auto ugv_odom_topic = declare_parameter<std::string>(
      "ugv_odom_topic", "/a200_0000/odometry/global");
    const auto ugv_ns = declare_parameter<std::string>("ugv_namespace", "/a200_0000");
    const auto L = declare_parameter<std::string>("landing_ns", "/landing");
    tag_id_ = declare_parameter<int>("tag_id", -1);
    small_tag_id_ = declare_parameter<int>("small_tag_id", -1);    // ic ice pad'in kucuk tag'i
    // -1: sinirsiz (basarili olana kadar dener), 0: yeniden deneme yok (eski davranis), N: N deneme
    retry_max_ = declare_parameter<int>("retry_max", -1);
    retry_height_ = declare_parameter<double>("retry_height", -1.0);    // <= 0: hover_height
    if (retry_height_ <= 0.0) {retry_height_ = hover_height_;}
    landing_timeout_ = declare_parameter<double>("landing_timeout", 90.0);   // <= 0: yok
    const auto ugv_ok_topic = declare_parameter<std::string>("ugv_ok_topic", "");   // bos: egim yok sayilir
    const auto range_topics = declare_parameter<std::vector<std::string>>("range_topics", std::vector<std::string>{});
    engel_ayar_.taban = declare_parameter<double>("obstacle_distance", 3.0);
    engel_ayar_.tepki = declare_parameter<double>("obstacle_reaction_time", 1.0);
    engel_ayar_.fren = declare_parameter<double>("obstacle_brake_accel", 3.0);
    engel_ayar_.alt_pay = declare_parameter<double>("obstacle_min_height", 3.0);
    engel_ayar_.alt_min = declare_parameter<double>("obstacle_check_min_altitude", 4.0);
    kacis_max_ = declare_parameter<double>("obstacle_escape_max_height", 45.0);
    transit_speed_ = declare_parameter<double>("transit_speed", 5.0);     // GECIS hiz siniri [m/s]
    const auto target_ugv_fix_topic = declare_parameter<std::string>("target_ugv_fix_topic", "");
    landed_max_offset_ = declare_parameter<double>("landed_max_offset", 2.0);   // kaba (GPS hassas degil)
    landed_follow_dist_ = declare_parameter<double>("landed_follow_distance", 2.0);
    // drone'un ham GPS'i (PX4 EKF'si degil: indikten sonra 'yerde durgun' varsayip UGV ustunde tasinirken
    // geride kaliyor -> UGV ustundeki drone 'dustu' sanilip kaldiriliyordu)
    const auto drone_fix_topic = declare_parameter<std::string>("drone_fix_topic", "");
    const auto swarm_ids = declare_parameter<std::vector<int64_t>>("swarm_ids", std::vector<int64_t>{});
    sep_h_ = declare_parameter<double>("separation_horizontal", 2.0);
    sep_v_ = declare_parameter<double>("separation_vertical", 2.0);
    // ayrilma esikleri calisirken degistirilebilir (demo: ros2 param set /drone_mission_uav_k separation_horizontal 6.0)
    param_cb_ = add_on_set_parameters_callback([this](const std::vector<rclcpp::Parameter> & ps) {
        rcl_interfaces::msg::SetParametersResult r;
        r.successful = true;
        for (const auto & p : ps) {
          const bool sayi = p.get_type() == rclcpp::ParameterType::PARAMETER_DOUBLE ||
            p.get_type() == rclcpp::ParameterType::PARAMETER_INTEGER;
          if (!sayi) {continue;}
          const double v = p.get_type() == rclcpp::ParameterType::PARAMETER_DOUBLE ? p.as_double() :
            static_cast<double>(p.as_int());
          if (p.get_name() == "separation_horizontal") {sep_h_ = v;}
          if (p.get_name() == "separation_vertical") {sep_v_ = v;}
        }
        return r;
      });
    oncelik_ = declare_parameter<std::vector<int64_t>>("priority_order", std::vector<int64_t>{});
    tag_lost_timeout_ = declare_parameter<double>("tag_lost_timeout", 3.0);
    plan_stale_timeout_ = declare_parameter<double>("plan_stale_timeout", 3.0);
    land_wait_timeout_ = declare_parameter<double>("land_wait_timeout", 10.0);
    pad_miss_dist_ = declare_parameter<double>("pad_miss_distance", 0.45);

    offboard_pub_ = create_publisher<OffboardControlMode>(
      px4_ns + "/fmu/in/offboard_control_mode", 10);
    setpoint_pub_ = create_publisher<TrajectorySetpoint>(
      px4_ns + "/fmu/in/trajectory_setpoint", 10);
    command_pub_ = create_publisher<VehicleCommand>(
      px4_ns + "/fmu/in/vehicle_command", 10);

    // Kalici (transient_local) yayinlar: sonradan baslayan MATLAB da alir.
    const auto latched = rclcpp::QoS(1).transient_local().reliable();
    active_pub_ = create_publisher<std_msgs::msg::Bool>(L + "/active", latched);
    ref_pub_ = create_publisher<NavSatFix>(L + "/px4_ref", latched);
    ugv_plan_pub_ = create_publisher<nav_msgs::msg::Path>(L + "/ugv_plan", latched);
    controller_pub_ = create_publisher<std_msgs::msg::String>(controller_topic, latched);
    drone_state_pub_ = create_publisher<nav_msgs::msg::Odometry>(L + "/drone_state", 10);

    // PX4 topic'leri best_effort yayinlar; QoS eslesmezse mesaj gelmez.
    rclcpp::QoS px4_qos(rclcpp::KeepLast(5));
    px4_qos.best_effort().durability_volatile();

    // Bu PX4 surumunde topic adi "_v1" ekli.
    local_pos_sub_ = create_subscription<VehicleLocalPosition>(
      px4_ns + "/fmu/out/vehicle_local_position_v1", px4_qos,
      std::bind(&DroneMission::onLocalPosition, this, std::placeholders::_1));

    control_mode_sub_ = create_subscription<VehicleControlMode>(
      px4_ns + "/fmu/out/vehicle_control_mode", px4_qos,
      [this](const VehicleControlMode::SharedPtr msg) {control_mode_ = *msg;});

    ugv_fix_sub_ = create_subscription<NavSatFix>(
      ugv_fix_topic, rclcpp::SensorDataQoS(),
      [this](const NavSatFix::SharedPtr msg) {
        if (msg->status.status >= sensor_msgs::msg::NavSatStatus::STATUS_FIX) {
          ugv_fix_ = *msg;
          ugv_fix_time_ = steady_clock_.now();
          ugv_fix_sim_ = sim_now_;
        }
      });

    command_sub_ = create_subscription<std_msgs::msg::String>(
      command_topic, 10,
      std::bind(&DroneMission::onCommand, this, std::placeholders::_1));

    // inilen UGV'nin kendi GPS'i (inisin dogrulanmasi; bkz. dosya basi)
    if (!target_ugv_fix_topic.empty()) {
      tgt_fix_sub_ = create_subscription<NavSatFix>(
        target_ugv_fix_topic, rclcpp::SensorDataQoS(),
        [this](const NavSatFix::SharedPtr msg) {
          if (msg->status.status >= sensor_msgs::msg::NavSatStatus::STATUS_FIX) {
            tgt_fix_ = *msg;
            tgt_fix_sim_ = sim_now_;
          }
        });
    }

    if (!drone_fix_topic.empty()) {
      drone_fix_sub_ = create_subscription<NavSatFix>(
        drone_fix_topic, rclcpp::SensorDataQoS(),
        [this](const NavSatFix::SharedPtr msg) {
          drone_fix_ = *msg;
          drone_fix_sim_ = sim_now_;
        });
    }

    // mesafe sensorleri ve suru drone'larinin konumlari (engel; bkz. dosya basi)
    olcum_.resize(range_topics.size());
    for (size_t i = 0; i < range_topics.size(); ++i) {
      olcum_[i].tur = move_drone::engel::turBul(range_topics[i]);
      range_subs_.push_back(create_subscription<sensor_msgs::msg::LaserScan>(
          range_topics[i], rclcpp::SensorDataQoS(), [this, i](const sensor_msgs::msg::LaserScan::SharedPtr m) {
            olcum_[i].m = *m;
            olcum_[i].t = sim_now_;
          }));
    }
    for (const auto j : swarm_ids) {
      swarm_subs_.push_back(create_subscription<swarm_interfaces::msg::SwarmState>(
          "/swarm/uav_" + std::to_string(j) + "/state", rclcpp::SensorDataQoS(),
          [this](const swarm_interfaces::msg::SwarmState::SharedPtr m) {
            suru_[m->id] = {m->p.x, m->p.y, m->p.z, sim_now_};
            suru_arm_[m->id] = m->armed;
          }));
    }

    // UGV egimi (egim_bekci.py): false -> inise uygun degil
    if (!ugv_ok_topic.empty()) {
      ugv_ok_sub_ = create_subscription<std_msgs::msg::Bool>(
        ugv_ok_topic, rclcpp::QoS(1).transient_local().reliable(),
        [this](const std_msgs::msg::Bool::SharedPtr msg) {
          if (msg->data != ugv_ok_) {
            if (msg->data) {
              RCLCPP_INFO(get_logger(), "[EGIM] UGV yeniden inise uygun.");
            } else {
              RCLCPP_WARN(get_logger(), "[EGIM] UGV inise uygun degil (cok egimli): inis yapilmayacak, "
                "drone %.0f m'de bekleyecek.", hover_height_);
            }
          }
          ugv_ok_ = msg->data;
        });
    }

    // Plan zamanlamasi sim zamaniyla yapilir (tag ve drone durumu damgalari da
    // sim zamani). Node'un kendi saati duvar saati kalir (PX4 mesajlari icin).
    aboneSaat();

    // Nav2 /plan'i kalici degil; MATLAB her an baslayabilsin diye kopyalanir.
    ugv_plan_sub_ = create_subscription<nav_msgs::msg::Path>(
      ugv_plan_topic, 10,
      [this](const nav_msgs::msg::Path::SharedPtr msg) {
        ugv_plan_pub_->publish(*msg);
        if (!preempted_) {
          orig_path_ = *msg;          // bulusma hedefi verilince eski yol saklanir
        }
      });

    trajectory_sub_ = create_subscription<MultiDOFJointTrajectory>(
      L + "/trajectory", 10,
      std::bind(&DroneMission::onTrajectory, this, std::placeholders::_1));

    // Otomatik inis icin: tag tespit anlari ve UGV konum gecmisi (sim zamani)
    tag_sub_ = create_subscription<AprilTagDetectionArray>(
      tag_topic, rclcpp::SensorDataQoS(),
      [this](const AprilTagDetectionArray::SharedPtr msg) {
        if (msg->detections.empty() || !has_clock_) {
          return;
        }
        if (tag_id_ >= 0 && std::none_of(msg->detections.begin(), msg->detections.end(),
          [this](const auto & d) {return d.id == tag_id_ || (small_tag_id_ >= 0 && d.id == small_tag_id_);}))
        {
          return;                     // baska UGV'nin tag'i
        }
        tag_times_.push_back(sim_now_);
        last_tag_sim_ = sim_now_;
        son_tag_kucuk_ = small_tag_id_ >= 0 && std::any_of(msg->detections.begin(), msg->detections.end(),
          [this](const auto & d) {return d.id == small_tag_id_;});
        while (!tag_times_.empty() && sim_now_ - tag_times_.front() > auto_tag_window_) {
          tag_times_.pop_front();
        }
      });

    ugv_odom_sub_ = create_subscription<nav_msgs::msg::Odometry>(
      ugv_odom_topic, 10,
      [this](const nav_msgs::msg::Odometry::SharedPtr msg) {
        const double t = msg->header.stamp.sec + msg->header.stamp.nanosec * 1e-9;
        if (!ugv_track_.empty() && t <= ugv_track_.back()[0]) {
          return;
        }
        ugv_track_.push_back({t, msg->pose.pose.position.x, msg->pose.pose.position.y});
        const auto & q = msg->pose.pose.orientation;
        ugv_yaw_ = std::atan2(2.0 * (q.w * q.z + q.x * q.y), 1.0 - 2.0 * (q.y * q.y + q.z * q.z));
        ugv_vx_ = msg->twist.twist.linear.x;
        ugv_wz_ = msg->twist.twist.angular.z;
        while (ugv_track_.size() > 2 && t - ugv_track_.front()[0] > kUgvSpeedWindow) {
          ugv_track_.pop_front();
        }
      });

    // Son yaklasma: MATLAB'in bulusma noktasi, UGV durma noktasi, pad olcumu
    rendezvous_sub_ = create_subscription<PointStamped>(
      L + "/rendezvous", 10, std::bind(&DroneMission::onRendezvous, this, std::placeholders::_1));
    ugv_stop_sub_ = create_subscription<PointStamped>(
      L + "/ugv_stop", 10,
      [this](const PointStamped::SharedPtr msg) {
        if (isLanding()) {
          ugv_stop_ = std::array<double, 2>{msg->point.x, msg->point.y};
        }
      });
    pad_sub_ = create_subscription<PointStamped>(
      L + "/pad", 10,
      [this](const PointStamped::SharedPtr msg) {
        pad_ = PadFix{msg->point.x, msg->point.y, msg->point.z,
          msg->header.stamp.sec + msg->header.stamp.nanosec * 1e-9};
      });
    ugv_brake_sub_ = create_subscription<std_msgs::msg::Float64MultiArray>(
      L + "/ugv_brake", 10,
      [this](const std_msgs::msg::Float64MultiArray::SharedPtr msg) {
        if (!isLanding() || msg->data.size() < 3) {
          return;
        }
        // virajda ayni yayda kalsin: aci hizi o anki egrilikle orantili
        const double kappa = std::abs(ugv_vx_) > 0.2 ? ugv_wz_ / ugv_vx_ : 0.0;
        brake_ = Brake{msg->data[0], msg->data[1], msg->data[2], kappa};
      });
    ugv_cmd_pub_ = create_publisher<geometry_msgs::msg::TwistStamped>(ugv_hold_topic, 10);
    land_detected_sub_ = create_subscription<VehicleLandDetected>(
      px4_ns + "/fmu/out/vehicle_land_detected", px4_qos,
      [this](const VehicleLandDetected::SharedPtr msg) {
        landed_ = msg->landed;
        maybe_landed_ = msg->maybe_landed;
      });

    // UGV'nin Nav2 hedefleri: hangisi calisiyor (preempt ayni navigator'a)
    nav_to_pose_ = rclcpp_action::create_client<NavigateToPose>(this, ugv_ns + "/navigate_to_pose");
    nav_through_ = rclcpp_action::create_client<NavigateThroughPoses>(
      this, ugv_ns + "/navigate_through_poses");
    params_client_ = std::make_shared<rclcpp::AsyncParametersClient>(this, ugv_ns + "/controller_server");
    const auto status_qos = rclcpp::QoS(1).transient_local().reliable();
    status_to_pose_sub_ = create_subscription<GoalStatusArray>(
      ugv_ns + "/navigate_to_pose/_action/status", status_qos,
      [this](const GoalStatusArray::SharedPtr msg) {to_pose_active_ = anyActive(*msg);});
    status_through_sub_ = create_subscription<GoalStatusArray>(
      ugv_ns + "/navigate_through_poses/_action/status", status_qos,
      [this](const GoalStatusArray::SharedPtr msg) {through_active_ = anyActive(*msg);});

    publishLandingActive(false);

    phase_pub_ = create_publisher<std_msgs::msg::String>(L + "/phase", latched);
    // panel icin: drone ne yapiyor / neyi bekliyor (JSON, 2 Hz)
    detay_pub_ = create_publisher<std_msgs::msg::String>(L + "/durum_detay", 10);
    detay_timer_ = create_wall_timer(std::chrono::milliseconds(500), [this]() {publishDetay();});
    // engel raporu (insan icin; bkz. engel.hpp raporJson): neden alcalmiyor, engel nerede, ne yapiyor
    engel_pub_ = create_publisher<std_msgs::msg::String>("/uav_" + std::to_string(target_system_) + "/engel", 10);
    engel_timer_ = create_wall_timer(std::chrono::milliseconds(500), [this]() {publishEngelRaporu();});
    if (swarm_mode_) {
      phase_ = Phase::STANDBY;
      handover_name_ = "uav_" + std::to_string(target_system_);
      handover_sub_ = create_subscription<std_msgs::msg::String>(
        handover_topic, 10, std::bind(&DroneMission::onHandover, this, std::placeholders::_1));
    }

    // 50 Hz: plan izlenirken setpoint'ler arasi bosluk kucuk kalsin
    // (PX4 offboard icin >2 Hz yeterli olsa da feedforward'un anlami icin).
    timer_ = create_wall_timer(20ms, std::bind(&DroneMission::loop, this));

    if (swarm_mode_) {
      RCLCPP_INFO(get_logger(), "Suru modu: '%s' icin %s bekleniyor; o zamana kadar PX4'a dokunulmuyor. "
        "Inis topic'leri %s/*, tag %s (ID %s).", handover_name_.c_str(), handover_topic.c_str(), L.c_str(),
        tag_topic.c_str(), tag_id_ < 0 ? "hepsi" : std::to_string(tag_id_).c_str());
    } else {
      RCLCPP_INFO(get_logger(),
        "UGV'nin %.1f m ustune, %.1f m sagina, %.1f m ilerisine gidilecek. Komut topic'i: %s",
        hover_height_, offset_right_, offset_forward_, command_topic.c_str());
    }
  }

private:
  enum class Phase { STANDBY, WAIT_DATA, CLIMB, TRANSIT, HOLD, LAND_WAIT, LAND_TRACK, LAND_FINAL, LAND_TOUCH, LANDED };

  // UGV'nin bulusma noktasi hedefi
  enum class Meet { NONE, SENT, DONE, FAILED, NOT_NEEDED };

  struct Ned
  {
    double x, y, z;
  };

  // MATLAB planinin bir dugumu, PX4 yerel ENU. t: plan anina gore [s].
  struct PlanNode
  {
    double t;
    std::array<double, 3> p, v, a;
  };

  struct Plan
  {
    double stamp;                 // plan ani, sim zamani [s]
    std::vector<PlanNode> nodes;
  };

  // Plan degerlendirmesi sonucu, PX4 yerel ENU
  struct Sample
  {
    std::array<double, 3> p, v, a;
    bool frozen;                  // plan bitti + uzatma suresi doldu: bekle
  };

  void loop()
  {
    saatKontrol();
    publishPhase();
    if (phase_ == Phase::STANDBY) {               // suru modu: drone'u formation_agent ucuruyor
      return;
    }
    publishOffboardControlMode();

    if (!local_pos_ || !local_pos_->xy_valid || !local_pos_->z_valid) {
      RCLCPP_WARN_THROTTLE(get_logger(), *get_clock(), 3000,
        "PX4 lokal pozisyonu bekleniyor...");
      return;
    }

    if (phase_ == Phase::WAIT_DATA) {
      // Ilk hedef hesaplanabilene kadar bekle; sonra otomatik kalkis.
      if (!startGoAboveUgv()) {
        return;
      }
    }

    updateEngage();
    if (!olcum_.empty() && has_clock_) {
      checkObstacle();
    }
    if (has_clock_) {
      checkSeparation();
    }
    if (isLanding() && phase_ != Phase::LAND_TOUCH) {
      if (!ugv_ok_) {
        tiltHold("UGV cok egimli, inis iptal");
      } else if (landing_timeout_ > 0.0 && retry_max_ != 0 && sim_now_ - land_start_sim_ > landing_timeout_) {
        char r[96];
        std::snprintf(r, sizeof(r), "inis %.0f s'dir tamamlanmadi (zaman asimi)", sim_now_ - land_start_sim_);
        retryLanding(r);
      }
    }
    updatePhase();
    checkAutoLanding();
    publishSetpoint();
    publishUgvHold();
  }

  // Offboard + arm istegi, PX4 onaylayana kadar saniyede bir tekrarlanir.
  // Tek seferlik komut, setpoint akisi henuz taze sayilmiyorsa sessizce duser.
  void updateEngage()
  {
    if (!engage_requested_) {
      return;
    }

    if (control_mode_.flag_control_offboard_enabled && control_mode_.flag_armed) {
      engage_requested_ = false;
      settle_done_ = false;
      arm_bekle_since_ = -1.0;
      RCLCPP_INFO(get_logger(), "Offboard + arm onaylandi.");
      return;
    }

    // Yerden (motorlar kapali) yeniden kalkmadan once konum tahmini otursun: PX4 EKF'si ham GPS'le
    // uyusmali ve drone durgun olmali (yere sert / pad disina konma sonrasi tahmin sapmis olabilir;
    // oturmamis tahminle kalkan drone savrulup agaca dustu)
    if (!control_mode_.flag_armed && !groundSettled()) {
      return;
    }
    // yerden kalkamiyor: PX4 arm'i surekli reddediyor (devrilmis drone, sensor/EKF hatasi): sonsuza kadar
    // denemek yerine inis basarisiz sayilir ve bildirilir
    if (!control_mode_.flag_armed && settle_done_) {
      if (arm_bekle_since_ < 0.0) {
        arm_bekle_since_ = sim_now_;
      } else if (sim_now_ - arm_bekle_since_ > arm_timeout_) {
        engage_requested_ = false;
        settle_done_ = false;
        arm_bekle_since_ = -1.0;
        landing_failed_ = true;
        retrying_ = false;
        phase_ = Phase::HOLD;
        target_ = Ned{local_pos_->x, local_pos_->y, local_pos_->z};
        RCLCPP_ERROR(get_logger(), "[INIS BASARISIZ] drone yerden kalkamiyor: PX4 %.0f s'dir arm'i reddediyor "
          "(devrilmis olabilir; PX4 logu: 'Arming denied'). Yerde birakiliyor.", arm_timeout_);
        return;
      }
    }
    // PX4, offboard'a gecmeden once setpoint akisi gormek ister.
    if (setpoint_count_ < 10 || --engage_retry_ticks_ > 0) {
      return;
    }
    engage_retry_ticks_ = 50;  // 1 s

    publishVehicleCommand(VehicleCommand::VEHICLE_CMD_DO_SET_MODE, 1.0f, 6.0f);
    if (!control_mode_.flag_armed) {
      publishVehicleCommand(VehicleCommand::VEHICLE_CMD_COMPONENT_ARM_DISARM, 1.0f);
    }
    RCLCPP_INFO(get_logger(), "Offboard + arm isteniyor...");
  }

  // yerde: EKF konumu ham GPS'e (drone_fix_topic) settle_tol (1 m) yakin ve yatay hiz < 0.2 m/s,
  // settle_time (3 s) boyunca; ham GPS yoksa yalnizca durgunluk. En fazla settle_timeout (60 s) beklenir.
  bool groundSettled()
  {
    if (settle_done_) {                     // oturdu: arm onaylanana kadar yeniden bekleme
      return true;
    }
    if (settle_start_ < 0.0) {
      settle_start_ = sim_now_;
      settle_ok_since_ = -1.0;
      RCLCPP_WARN(get_logger(), "[KALKIS] yerden kalkmadan once konum tahmininin oturmasi bekleniyor...");
    }
    const auto & lp = *local_pos_;
    double fark = 0.0;
    bool gps = false;
    if (drone_fix_ && sim_now_ - drone_fix_sim_ < 2.0 && lp.xy_global) {
      double e = 0.0, n = 0.0;
      llToEnu(drone_fix_->latitude, drone_fix_->longitude, lp.ref_lat, lp.ref_lon, e, n);
      fark = std::hypot(lp.x - n, lp.y - e);
      gps = true;
    }
    const bool ok = std::hypot(lp.vx, lp.vy) < 0.2 && (!gps || fark < 1.0);
    if (!ok) {
      settle_ok_since_ = -1.0;
    } else if (settle_ok_since_ < 0.0) {
      settle_ok_since_ = sim_now_;
    }
    const bool oturdu = settle_ok_since_ >= 0.0 && sim_now_ - settle_ok_since_ > 3.0;
    const bool zaman = sim_now_ - settle_start_ > 60.0;
    if (oturdu || zaman) {
      RCLCPP_WARN(get_logger(), "[KALKIS] konum tahmini %s (%.0f s%s): kalkiliyor.",
        oturdu ? "oturdu" : "60 s'de oturmadi, yine de", sim_now_ - settle_start_,
        gps ? (std::string(", EKF-GPS farki ") + std::to_string(fark).substr(0, 4) + " m").c_str() : "");
      settle_start_ = -1.0;
      settle_done_ = true;
      return true;
    }
    RCLCPP_INFO_THROTTLE(get_logger(), *get_clock(), 2000, "[KALKIS] tahmin oturuyor: EKF-GPS farki %.2f m, "
      "hiz %.2f m/s", fark, std::hypot(lp.vx, lp.vy));
    return false;
  }

  void updatePhase()
  {
    const auto & p = *local_pos_;
    if (track_ugv_ && !engel_kacis_ && phase_ == Phase::HOLD &&   // yalnizca varinca: yolda inerse engele yeniden yaklasir
      goal_height_ > hover_height_ && sim_now_ - son_engel_t_ > 3.0)
    {
      goal_height_ = std::max(hover_height_, goal_height_ - 0.5 * 0.02);   // engelden sonra 0.5 m/s in
    }
    if (track_ugv_ && !engel_kacis_ && phase_ == Phase::HOLD) {   // tekrar / basarisiz: bekleme noktasi UGV ile gider
      if (const auto t = ugvTargetNed()) {target_ = *t;}
    }
    // tekrar / egim beklemesi: havadayken tirmanirken de UGV'yi (GPS) yatayda izle; yerden kalkista ilk 2 m dikey
    if (track_ugv_ && !engel_kacis_ && phase_ == Phase::CLIMB && control_mode_.flag_armed && groundHeight() > 2.0) {
      if (const auto t = ugvTargetNed()) {
        climb_x_ = t->x;
        climb_y_ = t->y;
        target_ = *t;
      }
    }

    switch (phase_) {
      case Phase::CLIMB:
        // NED: z yukari negatif. Hedef irtifaya ya da daha yukariya ulastiysa
        // yatay gecise basla.
        if (p.z <= target_.z + tolerance_) {
          phase_ = Phase::TRANSIT;
          transit_sp_ = Ned{p.x, p.y, p.z};
          RCLCPP_INFO(get_logger(), "Irtifaya ulasildi, UGV ustune geciliyor.");
        }
        break;

      case Phase::TRANSIT: {
        if (track_ugv_) {
          if (const auto t = ugvTargetNed()) {target_ = *t;}       // tekrar: UGV'yi izle
        }
        // tavsan noktasi hedefe en fazla transit_speed ile gider (PX4'a hedefin kendisi verilirse
        // MPC_XY_VEL_MAX'la ucuyor: engel esigi buyur, yandaki dallar bile kacisi tetikler)
        {
          const double dx = target_.x - transit_sp_.x, dy = target_.y - transit_sp_.y, dz = target_.z - transit_sp_.z;
          const double dn = std::sqrt(dx * dx + dy * dy + dz * dz), adim = transit_speed_ * 0.02;
          if (dn <= adim) {transit_sp_ = target_;} else {
            transit_sp_ = Ned{transit_sp_.x + dx * adim / dn, transit_sp_.y + dy * adim / dn, transit_sp_.z + dz * adim / dn};
          }
        }
        const double dist = std::sqrt(
          std::pow(p.x - target_.x, 2) + std::pow(p.y - target_.y, 2) +
          std::pow(p.z - target_.z, 2));
        if (dist < tolerance_) {
          phase_ = Phase::HOLD;
          RCLCPP_INFO(get_logger(), "UGV ustune varildi, bekleniyor.");
        }
        break;
      }

      case Phase::LAND_WAIT:
        if (landingWatchdog()) {
          return;
        }
        if (plan_) {
          phase_ = Phase::LAND_TRACK;
          RCLCPP_INFO(get_logger(), "Ilk plan geldi (%zu dugum, %.2f s), izleniyor.",
            plan_->nodes.size(), plan_->nodes.back().t);
        }
        RCLCPP_INFO_THROTTLE(get_logger(), *get_clock(), 2000,
          "[INIS] ilk plan bekleniyor, yerinde tutuluyor...");
        return;

      case Phase::LAND_TRACK:
        if (landingWatchdog()) {
          return;
        }
        logTracking();
        return;

      case Phase::LAND_FINAL:
        updateFinal();
        return;

      case Phase::LAND_TOUCH:
        updateTouch();
        return;

      case Phase::LANDED:
        checkLanded();
        if (phase_ != Phase::LANDED) {return;}
        RCLCPP_INFO_THROTTLE(get_logger(), *get_clock(), 10000,
          "[INIS] tamamlandi, drone UGV'nin uzerinde. Tekrar kalkmak icin: ugv_ust");
        return;

      default:
        break;
    }

    RCLCPP_INFO_THROTTLE(get_logger(), *get_clock(), 2000,
      "[%s] pos NED=(%.2f, %.2f, %.2f) hedef=(%.2f, %.2f, %.2f)",
      phaseName(), p.x, p.y, p.z, target_.x, target_.y, target_.z);
  }

  // UGV'nin son GPS fix'inden hedefi hesaplar ve tirmanma fazini baslatir.
  bool startGoAboveUgv()
  {
    const auto target = ugvTargetNed();
    if (!target) {
      return false;
    }

    target_ = *target;
    climb_x_ = local_pos_->x;
    climb_y_ = local_pos_->y;
    yaw_ = std::isfinite(local_pos_->heading) ? local_pos_->heading : 0.0f;
    phase_ = Phase::CLIMB;

    // Yerdeyse ya da kullanici QGC'den modu degistirdiyse tekrar devral.
    engage_requested_ = true;
    engage_retry_ticks_ = 0;

    RCLCPP_INFO(get_logger(),
      "Hedef (NED): x=%.2f y=%.2f z=%.2f  | drone'a yatay uzaklik %.2f m",
      target_.x, target_.y, target_.z,
      std::hypot(target_.x - local_pos_->x, target_.y - local_pos_->y));
    return true;
  }

  std::optional<Ned> ugvTargetNed()
  {
    const auto & p = *local_pos_;
    if (!p.xy_global || !p.z_global) {
      RCLCPP_WARN_THROTTLE(get_logger(), *get_clock(), 3000,
        "PX4 global referansi (ref_lat/ref_lon) henuz gecerli degil...");
      return std::nullopt;
    }

    if (!ugv_fix_) {
      RCLCPP_WARN_THROTTLE(get_logger(), *get_clock(), 3000, "UGV GPS fix'i bekleniyor...");
      return std::nullopt;
    }

    // sim zamaniyla (yuk altinda RTF < 1: duvar saatiyle GPS mesajlari 'eski' gorunuyordu); saat yoksa duvar
    const double age = has_clock_ ? sim_now_ - ugv_fix_sim_ : (steady_clock_.now() - ugv_fix_time_).seconds();
    if (age > fix_timeout_) {
      RCLCPP_WARN_THROTTLE(get_logger(), *get_clock(), 3000,
        "UGV GPS fix'i %.1f s eski, yenisi bekleniyor...", age);
      return std::nullopt;
    }

    double east = 0.0, north = 0.0;
    llToEnu(ugv_fix_->latitude, ugv_fix_->longitude, p.ref_lat, p.ref_lon, east, north);

    // UGV'ye gore saga / ileri kaydirma. Yon UGV'nin odometrisinden (map ENU,
    // doguya gore CCW): ileri = (cos, sin), sag = (sin, -cos).
    if (offset_right_ != 0.0 || offset_forward_ != 0.0) {
      if (ugv_track_.empty() || sim_now_ - ugv_track_.back()[0] > 1.0) {
        RCLCPP_WARN_THROTTLE(get_logger(), *get_clock(), 3000,
          "UGV yonu (odometri) bekleniyor; bekleme noktasi UGV'ye gore kaydirilamiyor...");
        return std::nullopt;
      }
      const double c = std::cos(ugv_yaw_), s = std::sin(ugv_yaw_);
      east += offset_forward_ * c + offset_right_ * s;
      north += offset_forward_ * s - offset_right_ * c;
    }

    const double h = goal_height_ > 0.0 ? goal_height_ : hover_height_;
    const double up = ugv_fix_->altitude + h - static_cast<double>(p.ref_alt);
    return Ned{north, east, -up};
  }

  // Lat/lon -> referansa gore yerel ENU metre (gps_to_xy.py ile ayni matematik).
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

  // Suru modu: agent PX4'u biraktigi anda bulundugu yerde tutarak devral. Tag zaten
  // goruluyor; otomatik inis (checkAutoLanding) UGV hareket ediyorsa hemen baslar.
  void onHandover(const std_msgs::msg::String::SharedPtr msg)
  {
    if (msg->data != handover_name_ || phase_ != Phase::STANDBY) {
      return;
    }
    if (!local_pos_ || !local_pos_->xy_valid || !local_pos_->z_valid) {
      RCLCPP_ERROR(get_logger(), "[SURU] devir geldi ama PX4 konumu yok; devralinamadi.");
      return;
    }
    target_ = Ned{local_pos_->x, local_pos_->y, local_pos_->z};
    yaw_ = std::isfinite(local_pos_->heading) ? local_pos_->heading : 0.0f;
    setpoint_count_ = 10;                  // agent'in akisi kesintisiz devam ediyor sayilir
    engage_requested_ = true;              // offboard + arm zaten acik: hemen onaylanir
    engage_retry_ticks_ = 0;
    auto_blocked_ = false;
    phase_ = Phase::HOLD;
    RCLCPP_WARN(get_logger(), "[SURU] devralindi: NED (%.1f, %.1f, %.1f)'de tutuluyor; "
      "tag + UGV hareketiyle otomatik inis.", target_.x, target_.y, target_.z);
  }

  // panel: drone'un su anki durumu ve neyi bekledigi (Turkce, olculen degerlerle)
  std::string durumAciklama() const
  {
    char b[256];
    const double tag_yas = sim_now_ - last_tag_sim_;
    const double v = ugvSpeed();
    if (ayrilma_bekle_) {
      std::snprintf(b, sizeof(b), "AYRILMA: uav_%d yatayda %.1f m, dikeyde %.1f m (< %.0f / %.0f m): yol veriyor, "
        "yerinde duruyor (%s)", ayrilma_kim_, ayrilma_h_, ayrilma_v_, sep_h_, sep_v_, phaseName());
      return b;
    }
    switch (phase_) {
      case Phase::STANDBY:
        return "suruyle ucuyor (formation_agent); devir (tag gorulunce suru_gorev'den) bekleniyor";
      case Phase::WAIT_DATA:
        return "PX4 / UGV GPS verisi bekleniyor";
      case Phase::CLIMB:
      case Phase::TRANSIT:
      case Phase::HOLD:
        if (engel_kacis_) {return "ENGELDEN KACIYOR: " + kacis_neden_ + " (yukseliyor, UGV GPS ile engelden uzak izleniyor)";}
        if (landing_failed_) {return "inis basarisiz (" + son_neden_ + "); UGV'yi izleyerek bekliyor";}
        if (tilt_hold_) {return "UGV egimli: inis yok, 15 m'de UGV'yi (GPS) izleyerek bekliyor";}
        if (!control_mode_.flag_armed) {return "yerde: kalkmadan once konum tahmininin oturmasi bekleniyor";}
        if (phase_ != Phase::HOLD) {
          std::snprintf(b, sizeof(b), "%s: UGV'nin ustune gidiyor (zeminden %.1f m)%s",
            phase_ == Phase::CLIMB ? "tirmaniyor" : "gecis", groundHeight(),
            retrying_ ? (" | yeniden deneme: " + son_neden_).c_str() : "");
          return b;
        }
        std::snprintf(b, sizeof(b), "UGV ustunde bekliyor (zeminden %.1f m); otomatik inis icin tag %d/%d tespit "
          "(son %.1f s once), UGV %.2f m/s%s", groundHeight(), recentTagDetections(), auto_min_detections_,
          tag_yas, v, auto_blocked_ ? " | engelli: UGV durana kadar" : "");
        return b;
      case Phase::LAND_WAIT:
        std::snprintf(b, sizeof(b), "MATLAB'in ilk plani bekleniyor (%.1f s / %.0f s)", sim_now_ - land_start_sim_,
          land_wait_timeout_);
        return b;
      case Phase::LAND_TRACK:
        std::snprintf(b, sizeof(b), "MATLAB planini izliyor (plan %.1f s once; tag %.1f s once; zeminden %.1f m)",
          plan_ ? sim_now_ - plan_->stamp : -1.0, tag_yas, groundHeight());
        return b;
      case Phase::LAND_FINAL:
        if (ugv_stopped_since_ < 0.0) {
          double along = 0.0, ux = 1.0, uy = 0.0;
          ugvAlongToStop(along, ux, uy);
          std::snprintf(b, sizeof(b), "son yaklasma: UGV frenleniyor (%.2f m/s, bulusma noktasina %.2f m)",
            std::max(v, 0.0), along);
          return b;
        }
        if (tag_arama_ >= 0.0) {
          std::snprintf(b, sizeof(b), "TAG ARANIYOR (%.0f s): tag %.1f s'dir yok; yukselip UGV GPS'ine yoneliyor",
            sim_now_ - tag_arama_, tag_yas);
          return b;
        }
        std::snprintf(b, sizeof(b), "tag'e hizalaniyor: yatay %.2f m (gereken < %.2f), dikey %.2f m (< 0.15); "
          "UGV durali %.0f s (en fazla %.0f)", son_hiza_err_, align_tol_, son_hiza_dz_,
          sim_now_ - ugv_stopped_since_, align_total_);
        return b;
      case Phase::LAND_TOUCH:
        std::snprintf(b, sizeof(b), "konuyor (PX4 Land): pad'in %.2f m ustunde", droneEnu()[2] - padZ());
        return b;
      case Phase::LANDED:
        return std::string("INDI") + (landed_ref_ok_ ? " (UGV ile birlikte hareket GPS ile izleniyor)" : "");
    }
    return "";
  }

  // panel 'Engel' sutunu: inisi su an engelleyen / degistiren durumlar
  std::vector<std::string> engelListesi() const
  {
    std::vector<std::string> e;
    char b[160];
    if (ayrilma_bekle_) {
      std::snprintf(b, sizeof(b), "uav_%d ile carpisma onleniyor: yol veriyor (yatay %.1f m, dikey %.1f m)",
        ayrilma_kim_, ayrilma_h_, ayrilma_v_);
      e.emplace_back(b);
    }
    if (engel_kacis_) {
      e.push_back("engel kacisi: " + kacis_neden_ + " -> yukseliyor, UGV'yi engelden uzak izliyor");
    } else if (sim_now_ - son_engel_t_ < 1.0) {
      e.emplace_back("altinda / yaninda engel var: irtifa korunuyor");
    }
    if (!ugv_ok_ || tilt_hold_) {
      e.emplace_back("landing pad egimli (UGV egimi > 10 derece): inis bekletiliyor");
    }
    return e;
  }

  // /uav_<k>/engel: devirden sonra (inis, kacis, bekleme) alcalmayi durduran / degistiren her neden,
  // yeri ve ne yapildigi; suru_rviz.py RViz'de isaretler, suru_gorev panelde 'Neden alcalmiyor?' yazar
  void publishEngelRaporu()
  {
    if (!engel_pub_ || !local_pos_ || phase_ == Phase::STANDBY || phase_ == Phase::LANDED ||
      phase_ == Phase::WAIT_DATA)
    {
      return;
    }
    const auto & lp = *local_pos_;
    namespace en = move_drone::engel;
    std::array<double, 3> p = en::Durum::nanArr();
    const auto self = suru_.find(target_system_);
    const bool konum = self != suru_.end() && sim_now_ - self->second[3] < 0.5;   // ortak ENU
    if (konum) {p = {self->second[0], self->second[1], self->second[2]};}
    const std::array<double, 3> v_simdi{lp.vy, lp.vx, -lp.vz};
    auto d = obstacleState(engel_kacis_ ? kacis_v_ : v_simdi);
    if (!konum) {d.yatay_nokta = d.asagi_nokta = en::Durum::nanArr();}   // noktalar yanlis yerde olurdu
    const double psi = std::isfinite(lp.heading) ? M_PI / 2.0 - lp.heading : 0.0;
    std::string nedenler = (d.var() || d.asagi || d.yukari) ? en::engelNesneleri(d, p, psi) : std::string();
    auto ekle = [&nedenler](const std::string & n) {nedenler += (nedenler.empty() ? "" : ", ") + n;};
    char b[320];
    if (ayrilma_bekle_) {
      std::array<double, 3> q = en::Durum::nanArr();
      const auto o = suru_.find(ayrilma_kim_);
      if (o != suru_.end()) {q = {o->second[0], o->second[1], o->second[2]};}
      std::snprintf(b, sizeof(b), "uav_%d cok yakin: yatayda %.1f m, dikeyde %.1f m (sinir %.0f / %.0f m); iniste "
        "onun onceligi var.", ayrilma_kim_, ayrilma_h_, ayrilma_v_, sep_h_, sep_v_);
      ekle(en::ekNesne("drone", &q, b));
    }
    const bool egim = !ugv_ok_ || tilt_hold_;
    if (egim) {
      ekle(en::ekNesne("egim", nullptr, "Inecegi UGV'nin pad'i egimli (10 dereceden fazla); egimli pad'e inilmez."));
    }
    std::string baslik, yapilan, devam;
    if (engel_kacis_) {
      baslik = "ENGELDEN KACIYOR";
      yapilan = "Yatayda durdu ve yukseliyor (en az 3 m); ustu kapaliysa engelden uzaga yana kaciyor. UGV'yi "
        "engelden uzak taraftan izliyor.";
      if (retrying_) {yapilan += " Inis yarida kaldi, yeniden denenecek.";}
      devam = "Engel 2 s gorunmeyince UGV'yi izlemeye doner; UGV'nin ustunde 3 s engelsiz kalinca 0.5 m/s ile "
        "15 m'ye iner ve tag gorulunce inis yeniden baslar.";
    } else if (ayrilma_bekle_) {
      baslik = "YOL VERIYOR";
      yapilan = "Bulundugu yerde duruyor: alcalmiyor, ilerlemiyor.";
      std::snprintf(b, sizeof(b), "uav_%d yatayda %.1f m ya da dikeyde %.1f m'den uzaklasinca 1 s sonra kaldigi "
        "yerden devam eder.", ayrilma_kim_, sep_h_ + 0.5, sep_v_ + 0.5);
      devam = b;
    } else if (egim) {
      baslik = "INIS BEKLETILIYOR";
      yapilan = "15 m'de UGV'yi (GPS) izleyerek bekliyor.";
      devam = "Pad yeniden duzlesince (egim 10 derecenin altina inince) tag gorulurse inis kendiliginden baslar.";
    } else if (d.asagi) {
      if (isLanding()) {
        baslik = "ALTINDA ENGEL";
        yapilan = "Inise devam ediyor; engele 2 m'den fazla yaklasirsa inisi birakip yukselecek.";
        devam = "Engel 2 m'den uzak kaldikca inis surer.";
      } else if (track_ugv_ && goal_height_ > hover_height_ + 0.1) {
        baslik = "ALCALMIYOR";
        yapilan = "Engelden sonra 15 m'ye inmesi gerekiyor ama altinda engel var; irtifasini koruyor.";
        devam = "Altinda 3 s boyunca engel gorulmeyince 0.5 m/s ile 15 m'ye iner.";
      } else {
        baslik = "ALTINDA ENGEL";
        yapilan = "Irtifasini koruyor.";
        devam = "Engel altindan cekilince durum normale doner.";
      }
    } else if (!nedenler.empty()) {
      baslik = "ENGEL GORULDU";
      yapilan = "Tepki veriyor (kacis ya da inisin yeniden denenmesi basliyor).";
    }
    std_msgs::msg::String m;
    m.data = en::raporJson(sim_now_, "inis (drone_mission)", p, groundHeight(), nedenler, baslik, yapilan, devam);
    engel_pub_->publish(m);
  }

  void publishDetay()
  {
    if (!detay_pub_ || !local_pos_) {return;}
    std::string engeller = "[";
    for (auto en : engelListesi()) {
      for (auto & c : en) {if (c == '"' || c == '\\') {c = '\'';}}
      engeller += (engeller.size() > 1 ? ", \"" : "\"") + en + "\"";
    }
    engeller += "]";
    const double tag_yas = sim_now_ - last_tag_sim_;
    std::string aciklama = durumAciklama();
    for (auto & c : aciklama) {if (c == '"' || c == '\\') {c = '\'';}}
    char b[1200];
    std::snprintf(b, sizeof(b), "{\"faz\": \"%s\", \"aciklama\": \"%s\", \"tag_yas\": %.1f, \"tag\": \"%s\", "
      "\"irtifa\": %.1f, \"deneme\": %d, \"deneme_max\": %d, \"ugv_uygun\": %s, \"engeller\": %s}",
      phaseName(), aciklama.c_str(), tag_yas > 1e6 ? -1.0 : tag_yas,
      tag_yas > 2.0 ? "-" : (son_tag_kucuk_ ? "kucuk" : "buyuk"), groundHeight(), retries_, retry_max_,
      ugv_ok_ ? "true" : "false", engeller.c_str());
    std_msgs::msg::String m;
    m.data = b;
    detay_pub_->publish(m);
  }

  void publishPhase()
  {
    const std::string ad = phaseName();
    if (ad == published_phase_name_) {
      return;
    }
    published_phase_name_ = ad;
    std_msgs::msg::String m;
    m.data = ad;
    phase_pub_->publish(m);
  }

  void onCommand(const std_msgs::msg::String::SharedPtr msg)
  {
    // "komut [uav_<k>]": hedef verildiyse yalnizca o drone (/drone_command butun drone_mission'larda ortak)
    std::istringstream is(msg->data);
    std::string cmd, hedef;
    is >> cmd >> hedef;
    std::transform(cmd.begin(), cmd.end(), cmd.begin(), ::tolower);
    if (!hedef.empty() && hedef != "uav_" + std::to_string(target_system_)) {
      return;
    }
    if (phase_ == Phase::STANDBY) {               // suru modu: PX4 henuz formation_agent'ta
      RCLCPP_INFO(get_logger(), "'%s' yok sayildi: devir (handover) henuz yapilmadi.", msg->data.c_str());
      return;
    }
    if (cmd == "ugv_ust" && phase_ == Phase::LANDED && swarm_mode_) {
      RCLCPP_INFO(get_logger(), "'ugv_ust' yok sayildi: drone UGV'ye indi.");
      return;
    }

    if (cmd == "ugv_ust") {
      if (isLanding()) {
        publishLandingActive(false);
        selectUgvController("FollowPath");
        plan_.reset();
        // Iptal edilen inis UGV hala giderken hemen yeniden baslamasin.
        auto_blocked_ = true;
        RCLCPP_WARN(get_logger(), "Inis iptal edildi; otomatik inis UGV durana kadar beklemede.");
      }
      releaseUgv();                   // frenleme / bekletme komutu kesilir
      resumeUgvRoute();               // bulusma hedefi verildiyse UGV eski hedefine
      if (!local_pos_ || !startGoAboveUgv()) {
        RCLCPP_WARN(get_logger(), "ugv_ust: hedef hesaplanamadi, komut yok sayildi.");
      }
    } else if (cmd == "birak" && swarm_mode_) {
      // PX4'u suruye (formation_agent 'devral') geri birak: inis durumu sifirlanir, yeni devri bekler
      if (isLanding()) {
        selectUgvController("FollowPath");
      }
      publishLandingActive(false);
      releaseUgv();
      plan_.reset();
      rendezvous_.reset();
      ugv_stop_.reset();
      brake_.reset();
      landing_failed_ = false;
      retrying_ = false;
      retries_ = 0;
      tilt_hold_ = false;
      track_ugv_ = false;
      goal_height_ = -1.0;
      engel_kacis_ = false;
      landed_ref_ok_ = false;
      engage_requested_ = false;
      settle_done_ = false;
      settle_start_ = -1.0;
      arm_bekle_since_ = -1.0;
      auto_blocked_ = false;
      phase_ = Phase::STANDBY;
      RCLCPP_WARN(get_logger(), "[SURU] PX4 suruye birakildi (formation_agent devralacak); yeni devir bekleniyor.");
    } else if (cmd == "otonom_inis") {
      startLanding();
    } else {
      RCLCPP_WARN(get_logger(), "Bilinmeyen komut '%s'. Gecerli: ugv_ust, otonom_inis",
        msg->data.c_str());
    }
  }

  // ---- otomatik inis ----------------------------------------------------------

  static constexpr double kUgvSpeedWindow = 0.5;   // UGV hizi bu pencereden [s]
  static constexpr double kUgvStoppedSpeed = 0.05; // bunun altinda UGV durmus [m/s]

  // Son kUgvSpeedWindow s'deki yatay yer degistirmeden UGV hizi [m/s]
  // (yerinde donerken ~0). Veri yok ya da 1 s'den eskiyse -1.
  double ugvSpeed() const
  {
    if (ugv_track_.size() < 2 || sim_now_ - ugv_track_.back()[0] > 1.0) {
      return -1.0;
    }
    const auto & a = ugv_track_.front();
    const auto & b = ugv_track_.back();
    const double dt = b[0] - a[0];
    if (dt < 0.5 * kUgvSpeedWindow) {
      return -1.0;
    }
    return std::hypot(b[1] - a[1], b[2] - a[2]) / dt;
  }

  int recentTagDetections() const
  {
    return static_cast<int>(std::count_if(tag_times_.begin(), tag_times_.end(),
      [this](double t) {return sim_now_ - t <= auto_tag_window_;}));
  }

  void checkAutoLanding()
  {
    if (phase_ != Phase::TRANSIT && phase_ != Phase::HOLD) {
      return;
    }
    if (landing_failed_ || (retrying_ && std::abs(local_pos_->z - target_.z) > 1.0)) {
      return;                         // tekrar: once bekleme irtifasina cik
    }
    if (engel_kacis_ || (track_ugv_ && goal_height_ > hover_height_ + 1.0)) {
      return;                         // engelden kaciyor / engel sonrasi irtifadan iniyor
    }
    if (!control_mode_.flag_armed || !control_mode_.flag_control_offboard_enabled || !has_clock_) {
      return;
    }
    if (!get_parameter("auto_landing").as_bool()) {
      return;
    }
    if (!ugv_ok_) {                   // egimli UGV: inis yok, hover_height'ta UGV'yi izleyerek bekle
      if (!tilt_hold_) {
        tiltHold("UGV cok egimli");
      }
      return;
    }
    if (tilt_hold_) {
      tilt_hold_ = false;
      RCLCPP_INFO(get_logger(), "[EGIM] UGV duzlukte; tag gorulunce inis baslayacak.");
    }
    const double v = ugvSpeed();
    if (auto_blocked_) {
      if (v >= 0.0 && v < kUgvStoppedSpeed) {
        auto_blocked_ = false;
        RCLCPP_INFO(get_logger(), "UGV durdu, otomatik inis yeniden devrede.");
      }
      return;
    }
    const int n = recentTagDetections();
    if (n >= auto_min_detections_ && v > auto_min_ugv_speed_) {
      RCLCPP_WARN(get_logger(), "[OTO] tag goruluyor (%.1f s'de %d tespit), UGV %.2f m/s -> otonom inis",
        auto_tag_window_, n, v);
      startLanding();
    }
  }

  // ---- otonom inis ----------------------------------------------------------

  bool isLanding() const
  {
    return phase_ == Phase::LAND_WAIT || phase_ == Phase::LAND_TRACK ||
           phase_ == Phase::LAND_FINAL || phase_ == Phase::LAND_TOUCH;
  }

  void startLanding()
  {
    if (!local_pos_ || !control_mode_.flag_armed || !control_mode_.flag_control_offboard_enabled) {
      RCLCPP_WARN(get_logger(), "otonom_inis: drone havada ve offboard'da degil, yok sayildi.");
      return;
    }
    if (!has_clock_) {
      RCLCPP_WARN(get_logger(), "otonom_inis: /clock gelmiyor (plan zamanlamasi icin gerekli).");
      return;
    }
    if (isLanding()) {
      RCLCPP_INFO(get_logger(), "otonom_inis zaten aktif.");
      return;
    }

    // Ilk plan gelene kadar bulundugu yerde, ayni heading'le bekle.
    land_hold_ = Ned{local_pos_->x, local_pos_->y, local_pos_->z};
    yaw_ = std::isfinite(local_pos_->heading) ? local_pos_->heading : yaw_;
    land_start_sim_ = sim_now_;
    retrying_ = false;
    plan_.reset();
    rendezvous_.reset();
    ugv_stop_.reset();
    brake_.reset();
    releaseUgv();
    meet_ = Meet::NONE;
    phase_ = Phase::LAND_WAIT;

    selectUgvController(landing_controller_);
    publishLandingActive(true);
    RCLCPP_WARN(get_logger(), "[INIS] basladi: UGV %s'e alindi, MATLAB planlari bekleniyor.",
      landing_controller_.c_str());
  }

  void onTrajectory(const MultiDOFJointTrajectory::SharedPtr msg)
  {
    const double stamp = msg->header.stamp.sec + msg->header.stamp.nanosec * 1e-9;
    // Son yaklasmada yalnizca son plan (bulusma noktasiyla ayni damga) kabul;
    // farkli topic'lerden gelen mesajlarin sirasi garanti degil.
    if (phase_ != Phase::LAND_WAIT && phase_ != Phase::LAND_TRACK &&
      !(phase_ == Phase::LAND_FINAL && std::abs(stamp - rendezvous_stamp_) < 1e-6))
    {
      return;
    }
    if (stamp < land_start_sim_ || (plan_ && stamp <= plan_->stamp)) {
      return;                       // inisten once ya da eskimis plan
    }
    if (sim_now_ - stamp > max_plan_age_) {
      ++plans_stale_;
      RCLCPP_WARN_THROTTLE(get_logger(), *get_clock(), 1000,
        "Plan %.2f s gec geldi (> %.2f s), atlandi (toplam %d).", sim_now_ - stamp, max_plan_age_, plans_stale_);
      return;
    }

    Plan plan{stamp, {}};
    plan.nodes.reserve(msg->points.size());
    for (const auto & pt : msg->points) {
      if (pt.transforms.empty() || pt.velocities.empty() || pt.accelerations.empty()) {
        RCLCPP_WARN(get_logger(), "Plan noktasi eksik (transform/velocity/acceleration), plan atlandi.");
        return;
      }
      const auto & tr = pt.transforms[0].translation;
      const auto & v = pt.velocities[0].linear;
      const auto & a = pt.accelerations[0].linear;
      const double t = pt.time_from_start.sec + pt.time_from_start.nanosec * 1e-9;
      if (!plan.nodes.empty() && t <= plan.nodes.back().t) {
        RCLCPP_WARN(get_logger(), "Plan zamanlari artan degil, plan atlandi.");
        return;
      }
      plan.nodes.push_back(PlanNode{t, {tr.x, tr.y, tr.z}, {v.x, v.y, v.z}, {a.x, a.y, a.z}});
    }
    if (plan.nodes.size() < 2) {
      RCLCPP_WARN(get_logger(), "Planda en az iki dugum olmali, plan atlandi.");
      return;
    }
    plan_ = std::move(plan);
    ++plans_received_;
  }

  // Plan, sim zamani 'now' icin. Dugumler arasinda kontrol (ivme) dogrusal
  // (optimizer'in first-order-hold varsayimi); konum ve hiz bu ivmenin
  // integrali: optimizer'in modeliyle ayni egri.
  Sample evaluatePlan(double now) const
  {
    const auto & n = plan_->nodes;
    const double tau = now - plan_->stamp;

    if (tau <= n.front().t) {
      return Sample{n.front().p, n.front().v, n.front().a, false};
    }
    if (tau >= n.back().t) {
      // Plan bitti, yenisi gelmedi: son hizla devam (UGV ile birlikte),
      // max_extrapolation_ sonra o noktada bekle.
      const auto & e = n.back();
      const double dt = std::min(tau - e.t, max_extrapolation_);
      Sample s{e.p, e.v, {0.0, 0.0, 0.0}, tau - e.t > max_extrapolation_};
      for (int i = 0; i < 3; ++i) {
        s.p[i] += e.v[i] * dt;
      }
      return s;
    }

    size_t k = 0;
    while (k + 1 < n.size() && n[k + 1].t <= tau) {
      ++k;
    }
    const auto & a0 = n[k];
    const auto & a1 = n[k + 1];
    const double h = a1.t - a0.t;
    const double s = tau - a0.t;
    Sample out{};
    for (int i = 0; i < 3; ++i) {
      const double du = (a1.a[i] - a0.a[i]) / h;
      out.a[i] = a0.a[i] + du * s;
      out.v[i] = a0.v[i] + a0.a[i] * s + du * s * s / 2.0;
      out.p[i] = a0.p[i] + a0.v[i] * s + a0.a[i] * s * s / 2.0 + du * s * s * s / 6.0;
    }
    out.frozen = false;
    return out;
  }

  void logTracking()
  {
    if (!plan_) {
      return;
    }
    const auto smp = evaluatePlan(sim_now_);
    const auto & p = *local_pos_;
    // ENU setpoint -> NED, takip hatasi
    const double ex = smp.p[1] - p.x, ey = smp.p[0] - p.y, ez = -smp.p[2] - p.z;
    const double tau = sim_now_ - plan_->stamp;
    RCLCPP_INFO_THROTTLE(get_logger(), *get_clock(), 1000,
      "[INIS] plan #%d, yas %.2f s, kalan %.2f s%s | takip hatasi %.2f m | setpoint ENU (%.2f, %.2f, %.2f)",
      plans_received_, tau, plan_->nodes.back().t - tau,
      smp.frozen ? " (BITTI, bekleniyor)" : (tau > plan_->nodes.back().t ? " (son hizla devam)" : ""),
      std::sqrt(ex * ex + ey * ey + ez * ez), smp.p[0], smp.p[1], smp.p[2]);
  }

  // ---- son yaklasma ve inis ------------------------------------------------

  // Son yaklasma setpoint'i (yerel ENU)
  struct FinalSetpoint
  {
    std::array<double, 3> p, v, a;
    bool use_v;                   // hiz + ivme ileri beslemesi
  };

  // UGV frenleme profili (MATLAB /landing/ugv_brake)
  struct Brake
  {
    double t0, v0, a, kappa;      // baslangic (sim) [s], hiz [m/s], yavaslama [m/s^2], egrilik [1/m]
  };

  double brakeSpeed() const
  {
    return brake_ ? std::max(0.0, brake_->v0 - brake_->a * (sim_now_ - brake_->t0)) : 0.0;
  }

  // ugv_hold_ iken UGV'ye frenleme profili / sifir hiz (twist_mux: Nav2'den oncelikli)
  void publishUgvHold()
  {
    if (!ugv_hold_) {
      return;
    }
    geometry_msgs::msg::TwistStamped m;
    m.header.stamp = simStamp();
    m.header.frame_id = "base_link";
    const double vc = brakeSpeed();
    m.twist.linear.x = vc;
    m.twist.angular.z = brake_ ? brake_->kappa * vc : 0.0;
    ugv_cmd_pub_->publish(m);
  }

  void releaseUgv()
  {
    if (ugv_hold_) {
      ugv_hold_ = false;
      RCLCPP_INFO(get_logger(), "UGV birakildi: Nav2 hedefine kaldigi yerden devam ediyor.");
    }
  }

  struct PadFix
  {
    double x, y, z, stamp;        // stamp: tag ani (sim) [s]
  };

  static bool anyActive(const GoalStatusArray & msg)
  {
    for (const auto & st : msg.status_list) {
      if (st.status == GoalStatus::STATUS_ACCEPTED || st.status == GoalStatus::STATUS_EXECUTING ||
        st.status == GoalStatus::STATUS_CANCELING)
      {
        return true;
      }
    }
    return false;
  }

  std::array<double, 3> droneEnu() const
  {
    return {local_pos_->y, local_pos_->x, -local_pos_->z};
  }

  builtin_interfaces::msg::Time simStamp() const
  {
    builtin_interfaces::msg::Time t;
    t.sec = static_cast<int32_t>(std::floor(sim_now_));
    t.nanosec = static_cast<uint32_t>((sim_now_ - std::floor(sim_now_)) * 1e9);
    return t;
  }

  void onRendezvous(const PointStamped::SharedPtr msg)
  {
    if (phase_ != Phase::LAND_TRACK) {
      return;
    }
    const double stamp = msg->header.stamp.sec + msg->header.stamp.nanosec * 1e-9;
    if (stamp < land_start_sim_) {
      return;
    }
    rendezvous_ = std::array<double, 3>{msg->point.x, msg->point.y, msg->point.z};
    final_sp_ = FinalSetpoint{*rendezvous_, {0.0, 0.0, 0.0}, {0.0, 0.0, 0.0}, false};
    rendezvous_stamp_ = stamp;
    final_start_sim_ = sim_now_;
    ugv_stopped_since_ = -1.0;
    aligned_since_ = -1.0;
    tag_arama_ = -1.0;
    align_t0_ = -1.0;
    phase_ = Phase::LAND_FINAL;
    RCLCPP_WARN(get_logger(),
      "[SON] bulusma noktasi ENU (%.2f, %.2f, %.2f): UGV oraya hedeflenip durdurulacak, drone pad'e inecek.",
      msg->point.x, msg->point.y, msg->point.z);
  }

  // UGV'nin (kendi odometrisi) durma noktasina yol yonunde kalan mesafesi.
  bool ugvAlongToStop(double & along, double & ux, double & uy) const
  {
    ux = std::cos(ugv_yaw_);
    uy = std::sin(ugv_yaw_);
    along = 0.0;
    if (!ugv_stop_ || ugv_track_.empty()) {
      return false;
    }
    const auto & u = ugv_track_.back();
    along = ((*ugv_stop_)[0] - u[1]) * ux + ((*ugv_stop_)[1] - u[2]) * uy;
    return true;
  }

  void updateFinal()
  {
    // 1) UGV'yi durdur: frenleme profili ya da Nav2 bulusma hedefi
    if (stop_profile_) {
      if (!brake_) {
        if (sim_now_ - final_start_sim_ > 1.0) {
          abortFinal("frenleme profili (/landing/ugv_brake) gelmedi");
          return;
        }
      } else if (!ugv_hold_) {
        ugv_hold_ = true;
        RCLCPP_WARN(get_logger(), "[SON] UGV frenleniyor: %.2f m/s, %.2f m/s^2 (%.1f s, egrilik %.3f 1/m)",
          brake_->v0, brake_->a, brake_->v0 / brake_->a, brake_->kappa);
      }
    } else if (meet_ == Meet::NONE) {
      if (ugv_stop_) {
        sendMeetingGoal();
      } else if (sim_now_ - final_start_sim_ > 1.0) {
        abortFinal("UGV durma noktasi (/landing/ugv_stop) gelmedi");
        return;
      }
    }

    const double v = ugvSpeed();
    const bool ugv_done = stop_profile_ ?
      (brake_ && brakeSpeed() <= 0.0) :
      (meet_ == Meet::DONE || meet_ == Meet::FAILED || meet_ == Meet::NOT_NEEDED);
    double along = 0.0, ux = 1.0, uy = 0.0;
    ugvAlongToStop(along, ux, uy);
    if (ugv_stopped_since_ < 0.0 && ugv_done && v >= 0.0 && v < kUgvStoppedSpeed) {
      ugv_stopped_since_ = sim_now_;
      RCLCPP_WARN(get_logger(), "[SON] UGV durdu (bulusma noktasina %.2f m), drone pad'e hizalaniyor.", along);
    }

    // 2) Drone setpoint'i. Yedek (ve UGV durduktan sonra pad olcumu yoksa):
    // UGV'nin bulusma noktasina kalan yolu kadar geride, pad'in ustunde.
    const auto & R = *rendezvous_;
    FinalSetpoint sp{{R[0] - along * ux, R[1] - along * uy, R[2]},
      {ugv_vx_ * ux, ugv_vx_ * uy, 0.0}, {0.0, 0.0, 0.0}, ugv_stopped_since_ < 0.0};

    if (ugv_stopped_since_ < 0.0) {
      if (stop_profile_ && plan_ && plan_->stamp == rendezvous_stamp_) {
        // son plan: frenleyen pad'e gore, terminal hiz 0; ivme ileri beslemeli
        const auto smp = evaluatePlan(sim_now_);
        sp = FinalSetpoint{smp.p, smp.v, smp.a, !smp.frozen};
      }
      final_sp_ = sp;
      if (sim_now_ - final_start_sim_ > final_timeout_) {
        abortFinal("UGV bulusma noktasinda durmadi");
        return;
      }
      if (stop_profile_) {
        const auto d = droneEnu();
        RCLCPP_INFO_THROTTLE(get_logger(), *get_clock(), 500,
          "[SON] frenleme: UGV %.2f m/s (komut %.2f), bulusma noktasina %.2f m | drone plandan %.2f m",
          std::max(v, 0.0), brakeSpeed(), along, std::hypot(d[0] - sp.p[0], d[1] - sp.p[1]));
      } else {
        RCLCPP_INFO_THROTTLE(get_logger(), *get_clock(), 1000,
          "[SON] UGV bulusma noktasina %.2f m, %.2f m/s | Nav2 hedefi: %s", along, std::max(v, 0.0), meetName());
      }
      return;
    }

    // UGV durdu: hassas inis YALNIZCA tag ile (pad olcumu, MATLAB /landing/pad; buyuk ya da 2 m'den yakinda
    // kucuk tag). Tag kadrajda degilse (taze olcum yok) inilmez: TAG ARAMA -> drone yukselir (kadraj
    // genisler) ve inilen UGV'nin kendi GPS'ine (yoksa bulundugu yerde) yonelir; tag yeniden okununca
    // ona hizalanip alcalir. GPS yalnizca tag'i bulmak icin (hassas inise yetmez).
    if (ugv_stopped_since_ >= 0.0 && align_t0_ < ugv_stopped_since_) {
      align_t0_ = ugv_stopped_since_;
    }
    const auto d = droneEnu();
    if (sim_now_ - ugv_stopped_since_ > align_total_) {
      char r[96];
      std::snprintf(r, sizeof(r), "UGV durali %.0f s, hizalanip inilemedi", sim_now_ - ugv_stopped_since_);
      abortFinal(r);
      return;
    }
    const bool pad_olcum = pad_ && pad_->stamp >= ugv_stopped_since_ - 0.2 && sim_now_ - pad_->stamp < tag_fresh_;
    if (!pad_olcum) {
      if (tag_arama_ < 0.0) {
        tag_arama_ = sim_now_;
        RCLCPP_WARN(get_logger(), "[SON] TAG ARAMA: hedef tag kadrajda degil; yukselip %s yoneliyor.",
          tgt_fix_sub_ ? "inilen UGV'nin GPS'ine" : "bulundugu yerde");
      }
      double gn = 0.0, ge = 0.0;
      if (targetUgvNe(gn, ge)) {
        sp.p[0] = ge;
        sp.p[1] = gn;
      } else {
        sp.p[0] = d[0];
        sp.p[1] = d[1];
      }
      const double tavan = padZ() + tag_search_height_;
      sp.p[2] = std::min(d[2] + 1.0, tavan);       // ~PX4 tirmanma hiziyla, tavana kadar yuksel
      sp.use_v = false;
      final_sp_ = sp;
      aligned_since_ = -1.0;
      if (sim_now_ - tag_arama_ > tag_search_timeout_) {
        abortFinal("tag yeniden bulunamadi (tag arama zaman asimi)");
        return;
      }
      RCLCPP_INFO_THROTTLE(get_logger(), *get_clock(), 1000,
        "[SON] tag araniyor (%.0f s): pad'in %.1f m ustunde, UGV GPS'ine yatay %.1f m",
        sim_now_ - tag_arama_, d[2] - padZ(), std::hypot(d[0] - sp.p[0], d[1] - sp.p[1]));
      return;
    }
    if (tag_arama_ >= 0.0) {
      RCLCPP_WARN(get_logger(), "[SON] tag yeniden okundu (%.0f s arama): pad'e hizalanip alcaliyor.",
        sim_now_ - tag_arama_);
      tag_arama_ = -1.0;
      align_t0_ = sim_now_;                         // hizalama suresi yeniden baslar
    }
    sp.p[0] = pad_->x;
    sp.p[1] = pad_->y;
    sp.p[2] = pad_->z + align_height_;
    sp.use_v = false;
    final_sp_ = sp;
    const double err = std::hypot(d[0] - sp.p[0], d[1] - sp.p[1]);
    const double dz = std::abs(d[2] - sp.p[2]);
    son_hiza_err_ = err;
    son_hiza_dz_ = dz;
    if (dz > 0.5) {
      align_t0_ = sim_now_;                         // hedef yukseklige hala alcaliyor: hizalama suresi islemez
    }
    const double vh = std::hypot(local_pos_->vx, local_pos_->vy);
    if (err < align_tol_ && dz < 0.15 && vh < 0.15) {
      if (aligned_since_ < 0.0) {
        aligned_since_ = sim_now_;
      }
    } else {
      aligned_since_ = -1.0;
    }
    const bool timeout = sim_now_ - align_t0_ > align_timeout_;
    if ((aligned_since_ >= 0.0 && sim_now_ - aligned_since_ > 0.5) || (timeout && err < 2.5 * align_tol_)) {
      commandLand();
      RCLCPP_WARN(get_logger(), "[SON] drone pad'in %.2f m yaninda%s, PX4 Land ile iniliyor.",
        err, timeout ? " (hizalama zaman asimi)" : "");
      return;
    }
    if (timeout) {
      abortFinal("drone pad'e hizalanamadi");
      return;
    }
    RCLCPP_INFO_THROTTLE(get_logger(), *get_clock(), 1000,
      "[SON] hizalaniyor (tag): pad'e yatay %.2f m, dikey fark %.2f m", err, dz);
  }

  void commandLand()
  {
    VehicleCommand msg{};
    msg.command = VehicleCommand::VEHICLE_CMD_NAV_LAND;
    constexpr float kNan = std::numeric_limits<float>::quiet_NaN();
    msg.param1 = 0.0f;
    msg.param2 = 0.0f;
    msg.param4 = kNan;            // yaw: mevcut
    msg.param5 = kNan;            // lat/lon/alt: bulundugu yer
    msg.param6 = kNan;
    msg.param7 = kNan;
    msg.target_system = static_cast<uint8_t>(target_system_);
    msg.target_component = 1;
    msg.source_system = 1;
    msg.source_component = 1;
    msg.from_external = true;
    msg.timestamp = get_clock()->now().nanoseconds() / 1000;
    command_pub_->publish(msg);
    if (phase_ != Phase::LAND_TOUCH) {
      land_start_z_ = droneEnu()[2];  // alcalma bu yukseklikten olculur
      still_since_ = -1.0;
      maybe_since_ = -1.0;
    }
    land_cmd_sim_ = sim_now_;
    landed_since_ = -1.0;
    disarm_cmd_sim_ = -1.0;
    phase_ = Phase::LAND_TOUCH;
  }

  void updateTouch()
  {
    // PX4 Land'e gecmediyse (hala offboard) komutu tekrarla
    if (control_mode_.flag_control_offboard_enabled && sim_now_ - land_cmd_sim_ > 1.0) {
      commandLand();
    }
    if (landed_) {
      if (landed_since_ < 0.0) {
        landed_since_ = sim_now_;
        RCLCPP_INFO(get_logger(), "[SON] PX4 inisi algiladi, disarm bekleniyor.");
      }
    } else {
      landed_since_ = -1.0;
    }
    if (!control_mode_.flag_armed || (landed_since_ >= 0.0 && sim_now_ - landed_since_ > 3.0)) {
      finishLanding();
      return;
    }
    const double h = droneEnu()[2] - padZ();
    const double descent = land_start_z_ - droneEnu()[2];
    const auto & lp = *local_pos_;
    const double speed = std::sqrt(lp.vx * lp.vx + lp.vy * lp.vy + lp.vz * lp.vz);

    // hareketsizlik: Land modunda (offboard degil), yeterince alcalmis, durgun
    const bool in_land = !control_mode_.flag_control_offboard_enabled;
    if (in_land && descent > min_descent_ && speed < still_speed_) {
      if (still_since_ < 0.0) {
        still_since_ = sim_now_;
      }
    } else {
      still_since_ = -1.0;
    }
    if (maybe_landed_) {
      if (maybe_since_ < 0.0) {
        maybe_since_ = sim_now_;
      }
    } else {
      maybe_since_ = -1.0;
    }

    // pad'i kaciriyor mu: tag ile olculen pad'e yatay uzaklik (kucuk tag pad'e 0.5 m'ye kadar gorunur)
    if (retry_max_ != 0 && pad_ && sim_now_ - pad_->stamp < 1.0 && h < 0.6) {
      const auto d = droneEnu();
      const double off = std::hypot(d[0] - pad_->x, d[1] - pad_->y);
      if (off > pad_miss_dist_) {
        char r[96];
        std::snprintf(r, sizeof(r), "pad'in %.2f m yanina konuyor", off);
        retryLanding(r);
        return;
      }
    }
    const char * why = nullptr;
    if (h < disarm_height_) {
      why = "pad'e 10 cm'den yakin";
    } else if (still_since_ >= 0.0 && sim_now_ - still_since_ > still_time_) {
      why = "hareketsiz (pada oturdu)";
    } else if (maybe_since_ >= 0.0 && sim_now_ - maybe_since_ > 1.0) {
      why = "PX4 maybe_landed";
    }
    if (why && sim_now_ - disarm_cmd_sim_ > 0.5) {
      // Zorla disarm (param2 = 21196): PX4 inis algilamadan normal disarm'i reddeder.
      publishVehicleCommand(VehicleCommand::VEHICLE_CMD_COMPONENT_ARM_DISARM, 0.0f, 21196.0f);
      disarm_cmd_sim_ = sim_now_;
      RCLCPP_WARN(get_logger(),
        "[SON] konma: %s (pad tahminine gore %.2f m, %.2f m alcaldi, hiz %.2f m/s): motorlar kapatiliyor.",
        why, h, descent, speed);
      return;
    }
    RCLCPP_INFO_THROTTLE(get_logger(), *get_clock(), 1000,
      "[SON] konuyor: pad tahminine gore %.2f m ustunde, %.2f m alcaldi, hiz %.2f m/s", h, descent, speed);
  }

  // Pad ust yuzeyinin yuksekligi (yerel ENU): UGV durduktan sonra tag ile
  // olculduyse o, yoksa bulusma noktasi - landing_target_height.
  double padZ() const
  {
    if (pad_ && ugv_stopped_since_ >= 0.0 && pad_->stamp >= ugv_stopped_since_ - 0.2) {
      return pad_->z;
    }
    return (rendezvous_ ? (*rendezvous_)[2] : final_sp_.p[2]) - target_height_;
  }

  void finishLanding()
  {
    if (retry_max_ != 0 && droneEnu()[2] < padZ() - 0.3) {
      char r[96];
      std::snprintf(r, sizeof(r), "pad yerine zemine indi (pad'in %.2f m altinda)", padZ() - droneEnu()[2]);
      retryLanding(r);
      return;
    }
    double ofs = 0.0;
    if (retry_max_ != 0 && (gpsOffset(ofs) || targetUgvOffset(ofs)) && ofs > landed_max_offset_) {
      char r[128];
      std::snprintf(r, sizeof(r), "konuldu ama UGV'nin ustunde degil (UGV'nin kendi GPS'ine yatay %.2f m > %.1f m)",
        ofs, landed_max_offset_);
      retryLanding(r);
      return;
    }
    releaseUgv();
    phase_ = Phase::LANDED;
    plan_.reset();
    publishLandingActive(false);
    landed_ref_ok_ = gpsFresh();
    if (landed_ref_ok_) {
      landed_ugv_ll_ = {tgt_fix_->latitude, tgt_fix_->longitude};
      landed_drone_ll_ = {drone_fix_->latitude, drone_fix_->longitude};
    } else if (tgt_fix_sub_) {
      RCLCPP_WARN(get_logger(), "[INIS] UGV'nin ya da drone'un ham GPS'i yok: drone'un UGV ustunde kaldigi izlenemiyor.");
    }
    RCLCPP_WARN(get_logger(), "[INIS] tamamlandi: drone pad'de%s. UGV eski hedefine devam ediyor.",
      landed_ref_ok_ ? " (UGV GPS'ine gore dogrulandi)" : "");
    resumeUgvRoute();
  }

  // inilen UGV'nin kendi GPS'i, PX4 yerel NED'inde (kuzey, dogu); taze degilse false
  bool targetUgvNe(double & n, double & e) const
  {
    if (!tgt_fix_ || !local_pos_ || !local_pos_->xy_global || sim_now_ - tgt_fix_sim_ > 2.0) {
      return false;
    }
    llToEnu(tgt_fix_->latitude, tgt_fix_->longitude, local_pos_->ref_lat, local_pos_->ref_lon, e, n);
    return true;
  }

  // drone - inilen UGV (kendi GPS'i) yatay uzaklik
  bool targetUgvOffset(double & d) const
  {
    double n = 0.0, e = 0.0;
    if (!targetUgvNe(n, e)) {return false;}
    d = std::hypot(local_pos_->x - n, local_pos_->y - e);
    return true;
  }

  // ham GPS'ler taze mi (drone: drone_fix_topic, UGV: target_ugv_fix_topic)
  bool gpsFresh() const
  {
    return drone_fix_ && tgt_fix_ && sim_now_ - drone_fix_sim_ < 2.0 && sim_now_ - tgt_fix_sim_ < 2.0;
  }

  // (lat, lon) b'den a'ya yatay uzaklik [m]
  static double llDist(double lat_a, double lon_a, double lat_b, double lon_b)
  {
    double e = 0.0, n = 0.0;
    llToEnu(lat_a, lon_a, lat_b, lon_b, e, n);
    return std::hypot(e, n);
  }

  // drone (ham GPS) - inilen UGV (kendi GPS'i) yatay uzaklik
  bool gpsOffset(double & d) const
  {
    if (!gpsFresh()) {return false;}
    d = llDist(drone_fix_->latitude, drone_fix_->longitude, tgt_fix_->latitude, tgt_fix_->longitude);
    return true;
  }

  // INDI: drone gercekten UGV'nin ustunde mi (UGV giderken onunla gitmeli). Iki GPS ile (EKF degil:
  // PX4 yerdeyken durgun varsayar, UGV ustunde tasinan drone'un tahmini geride kalir).
  void checkLanded()
  {
    if (retry_max_ == 0 || !tgt_fix_sub_ || !drone_fix_sub_ || !gpsFresh()) {return;}
    if (!landed_ref_ok_) {                  // konarken GPS yoktu: simdi referans al
      landed_ref_ok_ = true;
      landed_ugv_ll_ = {tgt_fix_->latitude, tgt_fix_->longitude};
      landed_drone_ll_ = {drone_fix_->latitude, drone_fix_->longitude};
      return;
    }
    double ofs = 0.0;
    gpsOffset(ofs);
    const double ugv_yol = llDist(tgt_fix_->latitude, tgt_fix_->longitude, landed_ugv_ll_[0], landed_ugv_ll_[1]);
    const double dr_yol = llDist(drone_fix_->latitude, drone_fix_->longitude, landed_drone_ll_[0], landed_drone_ll_[1]);
    char r[160] = "";
    if (ugv_yol > landed_follow_dist_ && dr_yol < 0.5 * ugv_yol) {
      std::snprintf(r, sizeof(r), "INDI sayildi ama UGV %.1f m gitti, drone %.1f m (ham GPS): drone UGV'nin ustunde degil",
        ugv_yol, dr_yol);
    } else if (ofs > landed_max_offset_ + 0.5) {
      std::snprintf(r, sizeof(r), "INDI sayildi ama drone UGV'nin GPS'ine %.1f m uzakta (ham GPS; dustu / pad'de degil)",
        ofs);
    }
    if (r[0] != '\0') {
      retryLanding(r);
    }
  }

  // UGV inise uygun degil (egimli): inisi birak (deneme sayilmaz), UGV'yi izleyerek hover_height'ta bekle
  void tiltHold(const std::string & reason)
  {
    son_neden_ = reason;
    if (isLanding()) {
      publishLandingActive(false);
      selectUgvController("FollowPath");
      plan_.reset();
      rendezvous_.reset();
      ugv_stop_.reset();
      brake_.reset();
      releaseUgv();
      resumeUgvRoute();
    }
    tilt_hold_ = true;
    track_ugv_ = true;
    goal_height_ = std::max(goal_height_, hover_height_);
    RCLCPP_ERROR(get_logger(), "[EGIM BEKLEME] %s -> drone UGV'yi izleyerek %.0f m'de bekliyor, UGV "
      "duzluge cikinca inis yeniden baslayacak.", reason.c_str(), hover_height_);
    if (!startGoAboveUgv()) {
      phase_ = Phase::HOLD;
      target_ = Ned{local_pos_->x, local_pos_->y, local_pos_->z};
    }
  }

  // Basarisiz inis: UGV'yi birak, UGV'yi izleyerek retry_height'a cik, tag gorulunce yeniden in
  void retryLanding(const std::string & reason, bool kacis = false)
  {
    son_neden_ = reason;
    publishLandingActive(false);
    selectUgvController("FollowPath");
    plan_.reset();
    rendezvous_.reset();
    ugv_stop_.reset();
    brake_.reset();
    releaseUgv();
    resumeUgvRoute();
    track_ugv_ = true;
    if (retry_max_ > 0 && retries_ >= retry_max_) {
      landing_failed_ = true;
      retrying_ = false;
      goal_height_ = hover_height_;
      RCLCPP_ERROR(get_logger(), "[INIS BASARISIZ] %s; %d deneme bitti. Drone UGV'yi izleyerek %.0f m'de bekliyor.",
        reason.c_str(), retry_max_, hover_height_);
    } else {
      ++retries_;
      retrying_ = true;
      goal_height_ = retry_height_;
      RCLCPP_ERROR(get_logger(), "[TEKRAR %d/%s] %s -> UGV'yi izleyerek %.0f m'ye yukseliyor, tag gorulunce "
        "inis yeniden baslayacak.", retries_, retry_max_ < 0 ? "sinirsiz" : std::to_string(retry_max_).c_str(),
        reason.c_str(), retry_height_);
    }
    if (kacis) {
      startEscape();
    } else if (!startGoAboveUgv()) {
      phase_ = Phase::HOLD;
      target_ = Ned{local_pos_->x, local_pos_->y, local_pos_->z - 3.0f};
      engage_requested_ = true;       // yerdeyse arm + offboard (yoksa motorlar kapali kalirdi)
      engage_retry_ticks_ = 0;
    }
  }

  // ---- engel (bkz. dosya basi) ----------------------------------------------------------

  // zeminden (UGV'nin bulundugu zemine gore) yukseklik [m]
  double groundHeight() const
  {
    const auto & p = *local_pos_;
    if (ugv_fix_ && p.z_global) {
      return -p.z + static_cast<double>(p.ref_alt) - ugv_fix_->altitude;
    }
    return -p.z;
  }

  // v: hiz (ENU); kacista tetiklendigi andaki hiz kullanilir
  move_drone::engel::Durum obstacleState(const std::array<double, 3> & v) const
  {
    const auto & lp = *local_pos_;
    std::array<double, 3> p{0.0, 0.0, 0.0};
    std::vector<std::array<double, 3>> suru;
    const auto self = suru_.find(target_system_);
    if (self != suru_.end() && sim_now_ - self->second[3] < 0.5) {   // ortak ENU (formation_agent)
      p = {self->second[0], self->second[1], self->second[2]};
      for (const auto & [id, q] : suru_) {
        if (id != target_system_ && sim_now_ - q[3] < 1.0) {suru.push_back({q[0], q[1], q[2]});}
      }
    }
    const double psi = std::isfinite(lp.heading) ? M_PI / 2.0 - lp.heading : 0.0;   // NED yaw -> ENU
    return move_drone::engel::degerlendir(olcum_, engel_ayar_, sim_now_, p, v, psi, groundHeight(), suru);
  }

  // oncelik: priority_order'da once gelen daha oncelikli; listede olmayan (suru drone'u) hep oncelikli
  bool oncelikliMi(int j) const
  {
    const auto bul = [this](int k) {
        return std::find(oncelik_.begin(), oncelik_.end(), static_cast<int64_t>(k)) - oncelik_.begin();
      };
    const auto ben = bul(target_system_), o = bul(j);
    if (o == static_cast<long>(oncelik_.size())) {return true;}
    if (ben == static_cast<long>(oncelik_.size())) {return false;}
    return o < ben;
  }

  // Drone'lar arasi ayrilma (bkz. dosya basi)
  void checkSeparation()
  {
    const bool aktif = control_mode_.flag_armed && !engel_kacis_ && (phase_ == Phase::CLIMB ||
      phase_ == Phase::TRANSIT || phase_ == Phase::HOLD || phase_ == Phase::LAND_WAIT ||
      phase_ == Phase::LAND_TRACK || phase_ == Phase::LAND_FINAL);
    const auto self = suru_.find(target_system_);
    if (!aktif || self == suru_.end() || sim_now_ - self->second[3] > 0.5) {
      if (ayrilma_bekle_) {
        ayrilma_bekle_ = false;
        RCLCPP_INFO(get_logger(), "[AYRILMA] bitti (koruma disi faz / konum yok).");
      }
      return;
    }
    const auto & me = self->second;
    int kim = -1;
    double en_h = 1e9, en_v = 1e9;
    bool cakisma = false, yakin = false;
    for (const auto & [j, q] : suru_) {
      if (j == target_system_ || sim_now_ - q[3] > 1.0) {continue;}
      const auto arm = suru_arm_.find(j);
      if (arm != suru_arm_.end() && !arm->second) {continue;}      // inmis (motorlari kapali)
      const double dh = std::hypot(q[0] - me[0], q[1] - me[1]), dv = std::abs(q[2] - me[2]);
      if (dh < sep_h_ + 0.5 && dv < sep_v_ + 0.5 && oncelikliMi(j)) {yakin = true;}
      if (dh < sep_h_ && dv < sep_v_ && oncelikliMi(j) && dh < en_h) {
        cakisma = true;
        kim = j;
        en_h = dh;
        en_v = dv;
      }
    }
    if (cakisma) {
      ayrilma_temiz_ = -1.0;
      ayrilma_kim_ = kim;
      ayrilma_h_ = en_h;
      ayrilma_v_ = en_v;
      if (!ayrilma_bekle_) {
        ayrilma_bekle_ = true;
        ayrilma_nokta_ = Ned{local_pos_->x, local_pos_->y, local_pos_->z};
        RCLCPP_WARN(get_logger(), "[AYRILMA] uav_%d yatayda %.2f m, dikeyde %.2f m (< %.1f / %.1f m): yol veriyor, "
          "yerinde duruyor (%s).", kim, en_h, en_v, sep_h_, sep_v_, phaseName());
      }
      return;
    }
    if (!ayrilma_bekle_) {return;}
    if (yakin) {                                   // histerezis: +0.5 m disina cikana kadar bekle
      ayrilma_temiz_ = -1.0;
      return;
    }
    if (ayrilma_temiz_ < 0.0) {
      ayrilma_temiz_ = sim_now_;
    } else if (sim_now_ - ayrilma_temiz_ > 1.0) {
      ayrilma_bekle_ = false;
      RCLCPP_WARN(get_logger(), "[AYRILMA] uav_%d uzaklasti: devam ediliyor (%s).", ayrilma_kim_, phaseName());
    }
  }

  void checkObstacle()
  {
    const bool aktif = phase_ == Phase::CLIMB || phase_ == Phase::TRANSIT || phase_ == Phase::HOLD ||
      phase_ == Phase::LAND_WAIT || phase_ == Phase::LAND_TRACK || phase_ == Phase::LAND_FINAL;
    if (!aktif && !engel_kacis_) {
      return;
    }
    const auto & lp = *local_pos_;
    const bool taze = std::any_of(olcum_.begin(), olcum_.end(),
        [this](const auto & o) {return o.t >= 0.0 && sim_now_ - o.t < engel_ayar_.max_yas;});
    if (!taze) {                      // sensor yoksa engel de gorulmez: bunu bilelim
      RCLCPP_ERROR_THROTTLE(get_logger(), *get_clock(), 5000,
        "[ENGEL] mesafe sensorlerinden veri gelmiyor: agac / engel korumasi CALISMIYOR.");
    }
    const std::array<double, 3> v_simdi{lp.vy, lp.vx, -lp.vz};
    const auto d = obstacleState(engel_kacis_ ? kacis_v_ : v_simdi);
    if (d.var() || d.asagi) {son_engel_t_ = sim_now_;}     // alttaki engele dikeyde 3 m kalinca alcalma durur
    if (engel_kacis_) {
      updateEscape(d);
      return;
    }
    if (!d.var()) {
      return;
    }
    kacis_v_ = v_simdi;
    kacis_neden_ = d.aciklama();
    if (isLanding()) {
      retryLanding("ENGEL: " + kacis_neden_, true);
    } else {
      startEscape();
    }
  }

  void startEscape()
  {
    const auto & lp = *local_pos_;
    engel_kacis_ = true;
    kacis_temiz_ = -1.0;
    kacis_z0_ = lp.z;
    track_ugv_ = true;
    target_ = Ned{lp.x, lp.y, lp.z - 2.0};        // yatayda dur, yuksel
    phase_ = Phase::HOLD;
    engage_requested_ = true;                     // yerdeyse ya da mod degistiyse yeniden devral
    engage_retry_ticks_ = 0;
    RCLCPP_ERROR(get_logger(), "[ENGEL KACIS] %s (zeminden %.1f m, hiz %.1f m/s): yatayda durup engel "
      "temizlenene kadar yukseliyor.", kacis_neden_.c_str(), groundHeight(), std::hypot(kacis_v_[0], kacis_v_[1]));
  }

  // Kacarken de inilecek UGV'nin GPS'i yatayda izlenir: hedef UGV'nin ustundeki bekleme noktasi, ama
  // engele dogru bilesen atilir (engel yanda / arkadaysa serbest) ve drone'un en fazla kacis_takip_adim_
  // (4 m) onune konur: yavas izler, tirmanma surer, engele yaklasilmaz.
  void escapeTrackUgv(const move_drone::engel::Durum & d)
  {
    const auto & lp = *local_pos_;
    const auto t = ugvTargetNed();
    if (!t) {return;}
    double dx = t->x - lp.x, dy = t->y - lp.y;
    if (d.yatay && std::isfinite(d.yon)) {
      const double ox = std::sin(d.yon), oy = std::cos(d.yon);     // engele dogru, NED (x kuzey, y dogu)
      const double ileri = dx * ox + dy * oy;
      if (ileri > 0.0) {
        dx -= ileri * ox;
        dy -= ileri * oy;
      }
    }
    const double n = std::hypot(dx, dy);
    if (n > kacis_takip_adim_) {
      dx *= kacis_takip_adim_ / n;
      dy *= kacis_takip_adim_ / n;
    }
    target_.x = lp.x + dx;
    target_.y = lp.y + dy;
  }

  void updateEscape(const move_drone::engel::Durum & d)
  {
    const auto & lp = *local_pos_;
    if (d.var()) {
      kacis_temiz_ = -1.0;
      if (!d.yukari && groundHeight() < kacis_max_) {
        target_.z = std::min(target_.z, lp.z - 2.0);            // yukari bos: yukselmeye devam
        escapeTrackUgv(d);
      } else if (d.yatay && std::isfinite(d.yon)) {             // yukari kapali / tavan: yana kac
        target_.x = lp.x - 2.0 * std::sin(d.yon);
        target_.y = lp.y - 2.0 * std::cos(d.yon);
        target_.z = lp.z;
      }
      RCLCPP_WARN_THROTTLE(get_logger(), *get_clock(), 1000, "[ENGEL KACIS] %s | zeminden %.1f m",
        d.aciklama().c_str(), groundHeight());
      return;
    }
    // en az kacis_min_tirmanma_ (3 m) yuksel: yalnizca geri sekip uzaklasinca 'temiz' sayilirsa ayni engele
    // yeniden gidilir ve kacis / gecis dongusu uzar (testte 9 dongu); yukari kapaliysa beklenmez
    escapeTrackUgv(d);                                          // engel gorunmuyor: UGV'yi izle
    if (lp.z > kacis_z0_ - kacis_min_tirmanma_ + 0.3 && !d.yukari && groundHeight() < kacis_max_) {
      target_.z = std::min(target_.z, kacis_z0_ - kacis_min_tirmanma_);   // 0.3 m pay: PX4 hedefe asimptotik
      kacis_temiz_ = -1.0;                                                 // yaklasir, tam esitlik 30 s surebiliyor
      return;
    }
    if (kacis_temiz_ < 0.0) {
      kacis_temiz_ = sim_now_;
      return;
    }
    if (sim_now_ - kacis_temiz_ < 2.0) {
      return;
    }
    engel_kacis_ = false;
    goal_height_ = std::max({goal_height_, hover_height_, groundHeight()});
    RCLCPP_WARN(get_logger(), "[ENGEL] temizlendi: zeminden %.1f m'de UGV'yi izlemeye donuluyor; engelsiz "
      "kalinca %.0f m'ye inilecek.", groundHeight(), hover_height_);
    if (!startGoAboveUgv()) {
      phase_ = Phase::HOLD;
      target_ = Ned{lp.x, lp.y, lp.z};
    }
  }

  // INIS_BEKLE / INIS_TAKIP: tag kaybi, plan gelmemesi; true: yeniden deneme baslatildi
  bool landingWatchdog()
  {
    if (retry_max_ == 0) {
      return false;
    }
    char r[96] = "";
    const double since_tag = sim_now_ - std::max(last_tag_sim_, land_start_sim_);
    if (since_tag > tag_lost_timeout_) {
      std::snprintf(r, sizeof(r), "hedef tag %.1f s'dir gorulmuyor", since_tag);
    } else if (phase_ == Phase::LAND_WAIT && sim_now_ - land_start_sim_ > land_wait_timeout_) {
      std::snprintf(r, sizeof(r), "MATLAB'dan %.0f s'dir ilk plan gelmedi", sim_now_ - land_start_sim_);
    } else if (phase_ == Phase::LAND_TRACK && plan_) {
      const double over = (sim_now_ - plan_->stamp) - plan_->nodes.back().t;
      if (over > plan_stale_timeout_) {
        std::snprintf(r, sizeof(r), "son plan biteli %.1f s, MATLAB yeni plan gondermiyor", over);
      }
    }
    if (r[0] == '\0') {
      return false;
    }
    retryLanding(r);
    return true;
  }

  void abortFinal(const char * reason)
  {
    if (retry_max_ != 0) {
      retryLanding(std::string("son yaklasma iptal: ") + reason);
      return;
    }
    RCLCPP_ERROR(get_logger(), "[SON] iptal: %s. Drone UGV'nin ustune donuyor, UGV eski hedefine devam ediyor.",
      reason);
    publishLandingActive(false);
    selectUgvController("FollowPath");
    plan_.reset();
    auto_blocked_ = true;
    releaseUgv();
    resumeUgvRoute();
    if (!startGoAboveUgv()) {
      phase_ = Phase::HOLD;           // hedef yoksa bulundugu yerde
      target_ = Ned{local_pos_->x, local_pos_->y, local_pos_->z};
    }
  }

  // Eski Nav2 yolunun (x, y)'ye en yakin noktasi
  size_t nearestIndex(const nav_msgs::msg::Path & path, double x, double y) const
  {
    size_t best = 0;
    double bd = std::numeric_limits<double>::infinity();
    for (size_t i = 0; i < path.poses.size(); ++i) {
      const auto & q = path.poses[i].pose.position;
      const double d = std::hypot(q.x - x, q.y - y);
      if (d < bd) {
        bd = d;
        best = i;
      }
    }
    return best;
  }

  // Eski yolun (x, y) yakinindaki yonu (1 m ilerisine dogru)
  double pathYawNear(double x, double y) const
  {
    if (!orig_path_ || orig_path_->poses.size() < 2) {
      return ugv_yaw_;
    }
    const auto & P = orig_path_->poses;
    size_t i = nearestIndex(*orig_path_, x, y);
    size_t j = i;
    while (j + 1 < P.size() && std::hypot(P[j].pose.position.x - P[i].pose.position.x,
      P[j].pose.position.y - P[i].pose.position.y) < 1.0)
    {
      ++j;
    }
    if (j == i) {
      i = i > 0 ? i - 1 : 0;
      j = std::min(i + 1, P.size() - 1);
    }
    return std::atan2(P[j].pose.position.y - P[i].pose.position.y,
      P[j].pose.position.x - P[i].pose.position.x);
  }

  PoseStamped makePose(double x, double y, double yaw) const
  {
    PoseStamped ps;
    ps.header.frame_id = "map";
    ps.header.stamp = simStamp();
    ps.pose.position.x = x;
    ps.pose.position.y = y;
    ps.pose.orientation.z = std::sin(yaw / 2.0);
    ps.pose.orientation.w = std::cos(yaw / 2.0);
    return ps;
  }

  // UGV'ye calisan Nav2 hedefinin yerine bulusma noktasini ver (ayni navigator:
  // preempt). Nav2 hedefe varinca (SUCCEEDED) UGV durur.
  void sendMeetingGoal()
  {
    const auto & S = *ugv_stop_;
    const auto goal = makePose(S[0], S[1], pathYawNear(S[0], S[1]));
    const int seq = ++meet_seq_;
    if (through_active_ || to_pose_active_) {
      meet_through_ = through_active_;
      preempted_ = true;              // eski yol (orig_path_) artik guncellenmez
      meet_ = Meet::SENT;
      if (meeting_tol_ <= 0.0 || !params_client_->service_is_ready()) {
        if (meeting_tol_ > 0.0) {
          RCLCPP_WARN(get_logger(), "[SON] controller_server parametre servisi yok, tolerans degistirilmedi.");
        }
        sendMeetingGoalNow(goal, seq);
        return;
      }
      // once toleransi oku ve degistir, sonra hedefi gonder
      params_client_->get_parameters({kTolParam},
        [this, goal, seq](std::shared_future<std::vector<rclcpp::Parameter>> f) {
          const auto v = f.get();
          if (!v.empty() && v[0].get_type() == rclcpp::ParameterType::PARAMETER_DOUBLE) {
            orig_tol_ = v[0].as_double();
          }
          params_client_->set_parameters({rclcpp::Parameter(kTolParam, meeting_tol_)},
          [this, goal, seq](std::shared_future<std::vector<rcl_interfaces::msg::SetParametersResult>> f2) {
            const auto r = f2.get();
            tol_overridden_ = !r.empty() && r[0].successful;
            if (tol_overridden_) {
              RCLCPP_INFO(get_logger(), "[SON] Nav2 xy_goal_tolerance %.2f -> %.2f m (bulusma hedefi icin)",
                orig_tol_, meeting_tol_);
            } else {
              RCLCPP_WARN(get_logger(), "[SON] Nav2 xy_goal_tolerance degistirilemedi.");
            }
            if (seq == meet_seq_ && meet_ == Meet::SENT) {
              sendMeetingGoalNow(goal, seq);
            } else {
              restoreGoalTolerance();     // bu arada iptal edildi
            }
          });
        });
    } else {
      meet_ = Meet::NOT_NEEDED;
      RCLCPP_WARN(get_logger(), "[SON] UGV'nin calisan Nav2 hedefi yok; durmasi bekleniyor.");
    }
  }

  void sendMeetingGoalNow(const PoseStamped & goal, int seq)
  {
    if (meet_through_) {
      NavigateThroughPoses::Goal g;
      g.poses = {goal};
      auto opts = rclcpp_action::Client<NavigateThroughPoses>::SendGoalOptions();
      opts.goal_response_callback = [this, seq](auto gh) {if (!gh) {onMeetResult(seq, false);}};
      opts.result_callback = [this, seq](const auto & r) {
          onMeetResult(seq, r.code == rclcpp_action::ResultCode::SUCCEEDED);
        };
      nav_through_->async_send_goal(g, opts);
    } else {
      NavigateToPose::Goal g;
      g.pose = goal;
      auto opts = rclcpp_action::Client<NavigateToPose>::SendGoalOptions();
      opts.goal_response_callback = [this, seq](auto gh) {if (!gh) {onMeetResult(seq, false);}};
      opts.result_callback = [this, seq](const auto & r) {
          onMeetResult(seq, r.code == rclcpp_action::ResultCode::SUCCEEDED);
        };
      nav_to_pose_->async_send_goal(g, opts);
    }
    RCLCPP_WARN(get_logger(), "[SON] UGV'ye bulusma hedefi verildi: map (%.2f, %.2f) [%s]",
      goal.pose.position.x, goal.pose.position.y,
      meet_through_ ? "navigate_through_poses" : "navigate_to_pose");
  }

  void restoreGoalTolerance()
  {
    if (!tol_overridden_) {
      return;
    }
    tol_overridden_ = false;
    const double v = orig_tol_;
    params_client_->set_parameters({rclcpp::Parameter(kTolParam, v)},
      [this, v](std::shared_future<std::vector<rcl_interfaces::msg::SetParametersResult>> f) {
        const auto r = f.get();
        if (!r.empty() && r[0].successful) {
          RCLCPP_INFO(get_logger(), "Nav2 xy_goal_tolerance eski degerine dondu: %.2f m", v);
        } else {
          RCLCPP_WARN(get_logger(), "Nav2 xy_goal_tolerance geri alinamadi (%.2f m olmali).", v);
        }
      });
  }

  void onMeetResult(int seq, bool succeeded)
  {
    if (seq != meet_seq_ || meet_ != Meet::SENT) {
      return;                         // eski / iptal edilmis hedef
    }
    meet_ = succeeded ? Meet::DONE : Meet::FAILED;
    restoreGoalTolerance();
    if (succeeded) {
      RCLCPP_WARN(get_logger(), "[SON] UGV bulusma noktasina vardi (Nav2 goal SUCCEEDED).");
    } else {
      RCLCPP_WARN(get_logger(), "[SON] UGV bulusma hedefi basarisiz; UGV durunca bulundugu yerde inilecek.");
    }
  }

  // Bulusma hedefi verildiyse UGV'yi eski hedefine gonder: through_poses ise
  // eski yolun kalanindan ara noktalarla (rota korunur), to_pose ise son nokta.
  void resumeUgvRoute()
  {
    if (!preempted_) {
      return;
    }
    preempted_ = false;
    ++meet_seq_;                      // bekleyen bulusma sonucu artik onemsiz
    meet_ = Meet::NONE;
    restoreGoalTolerance();
    if (!orig_path_ || orig_path_->poses.size() < 2 || ugv_track_.empty()) {
      RCLCPP_WARN(get_logger(), "UGV'nin eski yolu bilinmiyor, devam hedefi gonderilemedi.");
      return;
    }
    const auto & P = orig_path_->poses;
    const auto & u = ugv_track_.back();
    const size_t i0 = nearestIndex(*orig_path_, u[1], u[2]);
    double rem = 0.0;
    for (size_t i = i0; i + 1 < P.size(); ++i) {
      rem += std::hypot(P[i + 1].pose.position.x - P[i].pose.position.x,
        P[i + 1].pose.position.y - P[i].pose.position.y);
    }
    if (rem < 1.0) {
      RCLCPP_INFO(get_logger(), "UGV'nin eski yolunun sonu %.2f m'de; devam hedefi gerekmiyor.", rem);
      return;
    }
    auto last = P.back();
    last.header.frame_id = "map";
    last.header.stamp = simStamp();
    const auto & lq = last.pose.orientation;
    if (std::abs(lq.x * lq.x + lq.y * lq.y + lq.z * lq.z + lq.w * lq.w - 1.0) > 0.1) {
      const auto & a = P[P.size() - 2].pose.position;
      last.pose.orientation = makePose(0, 0, std::atan2(last.pose.position.y - a.y,
        last.pose.position.x - a.x)).pose.orientation;
    }

    if (!meet_through_) {
      NavigateToPose::Goal g;
      g.pose = last;
      nav_to_pose_->async_send_goal(g);
      RCLCPP_WARN(get_logger(), "UGV eski hedefine gonderildi: map (%.2f, %.2f), kalan yol %.1f m",
        last.pose.position.x, last.pose.position.y, rem);
      return;
    }
    NavigateThroughPoses::Goal g;
    double acc = 0.0;
    for (size_t i = i0 + 1; i + 1 < P.size(); ++i) {
      acc += std::hypot(P[i].pose.position.x - P[i - 1].pose.position.x,
        P[i].pose.position.y - P[i - 1].pose.position.y);
      if (acc >= resume_spacing_ && rem - acc > 0.5 * resume_spacing_) {
        const auto & a = P[i].pose.position;
        const auto & b = P[std::min(i + 1, P.size() - 1)].pose.position;
        g.poses.push_back(makePose(a.x, a.y, std::atan2(b.y - a.y, b.x - a.x)));
        rem -= acc;
        acc = 0.0;
      }
    }
    g.poses.push_back(last);
    nav_through_->async_send_goal(g);
    RCLCPP_WARN(get_logger(), "UGV eski rotasina devam ediyor: %zu noktali navigate_through_poses, son nokta map (%.2f, %.2f)",
      g.poses.size(), last.pose.position.x, last.pose.position.y);
  }

  const char * meetName() const
  {
    switch (meet_) {
      case Meet::NONE: return "henuz verilmedi";
      case Meet::SENT: return "gidiyor";
      case Meet::DONE: return "SUCCEEDED";
      case Meet::FAILED: return "basarisiz";
      case Meet::NOT_NEEDED: return "gerekmedi";
    }
    return "?";
  }

  void selectUgvController(const std::string & name)
  {
    std_msgs::msg::String m;
    m.data = name;
    controller_pub_->publish(m);
  }

  void publishLandingActive(bool active)
  {
    std_msgs::msg::Bool m;
    m.data = active;
    active_pub_->publish(m);
  }

  // PX4 yerel konumunu MATLAB icin standart mesajlara cevirir (ENU).
  void onLocalPosition(const VehicleLocalPosition::SharedPtr msg)
  {
    local_pos_ = *msg;
    if (!has_clock_ || !msg->xy_valid || !msg->z_valid) {
      return;
    }

    nav_msgs::msg::Odometry od;
    od.header.stamp.sec = static_cast<int32_t>(std::floor(sim_now_));
    od.header.stamp.nanosec = static_cast<uint32_t>((sim_now_ - std::floor(sim_now_)) * 1e9);
    od.header.frame_id = "px4_local_enu";
    od.child_frame_id = "x500";
    od.pose.pose.position.x = msg->y;          // NED -> ENU
    od.pose.pose.position.y = msg->x;
    od.pose.pose.position.z = -msg->z;
    const double yaw_enu = M_PI / 2.0 - msg->heading;
    od.pose.pose.orientation.z = std::sin(yaw_enu / 2.0);
    od.pose.pose.orientation.w = std::cos(yaw_enu / 2.0);
    od.twist.twist.linear.x = msg->vy;
    od.twist.twist.linear.y = msg->vx;
    od.twist.twist.linear.z = -msg->vz;
    drone_state_pub_->publish(od);

    if (msg->xy_global && msg->z_global &&
      (!ref_sent_ || msg->ref_lat != last_ref_lat_ || msg->ref_lon != last_ref_lon_))
    {
      NavSatFix ref;
      ref.header.stamp = od.header.stamp;
      ref.header.frame_id = "px4_local_enu";
      ref.latitude = msg->ref_lat;
      ref.longitude = msg->ref_lon;
      ref.altitude = msg->ref_alt;
      ref.status.status = sensor_msgs::msg::NavSatStatus::STATUS_FIX;
      ref_pub_->publish(ref);
      ref_sent_ = true;
      last_ref_lat_ = msg->ref_lat;
      last_ref_lon_ = msg->ref_lon;
    }
  }

  void publishOffboardControlMode()
  {
    OffboardControlMode msg{};
    msg.position = true;
    msg.velocity = false;
    msg.acceleration = false;
    msg.attitude = false;
    msg.body_rate = false;
    msg.timestamp = get_clock()->now().nanoseconds() / 1000;
    offboard_pub_->publish(msg);
  }

  void publishSetpoint()
  {
    constexpr float kNan = std::numeric_limits<float>::quiet_NaN();

    TrajectorySetpoint msg{};
    msg.velocity = {kNan, kNan, kNan};
    msg.acceleration = {kNan, kNan, kNan};

    if (ayrilma_bekle_) {                         // baska drone'a yol veriyor: yerinde dur
      msg.position = {static_cast<float>(ayrilma_nokta_.x), static_cast<float>(ayrilma_nokta_.y),
        static_cast<float>(ayrilma_nokta_.z)};
    } else if (phase_ == Phase::LAND_TRACK && plan_) {
      // ENU -> NED; konum + hiz + ivme feedforward (trajectory_tracking.cpp gibi)
      const auto s = evaluatePlan(sim_now_);
      msg.position = {static_cast<float>(s.p[1]), static_cast<float>(s.p[0]),
        static_cast<float>(-s.p[2])};
      if (!s.frozen) {
        msg.velocity = {static_cast<float>(s.v[1]), static_cast<float>(s.v[0]),
          static_cast<float>(-s.v[2])};
        msg.acceleration = {static_cast<float>(s.a[1]), static_cast<float>(s.a[0]),
          static_cast<float>(-s.a[2])};
      }
    } else if (phase_ == Phase::LAND_FINAL || phase_ == Phase::LAND_TOUCH || phase_ == Phase::LANDED) {
      const auto & sp = final_sp_;
      msg.position = {static_cast<float>(sp.p[1]), static_cast<float>(sp.p[0]),
        static_cast<float>(-sp.p[2])};
      if (sp.use_v) {
        msg.velocity = {static_cast<float>(sp.v[1]), static_cast<float>(sp.v[0]),
          static_cast<float>(-sp.v[2])};
        msg.acceleration = {static_cast<float>(sp.a[1]), static_cast<float>(sp.a[0]),
          static_cast<float>(-sp.a[2])};
      }
    } else if (phase_ == Phase::LAND_WAIT) {
      msg.position = {static_cast<float>(land_hold_.x), static_cast<float>(land_hold_.y),
        static_cast<float>(land_hold_.z)};
    } else if (phase_ == Phase::TRANSIT) {
      msg.position = {static_cast<float>(transit_sp_.x), static_cast<float>(transit_sp_.y),
        static_cast<float>(transit_sp_.z)};
    } else if (phase_ == Phase::CLIMB) {
      msg.position = {static_cast<float>(climb_x_), static_cast<float>(climb_y_),
        static_cast<float>(target_.z)};
    } else {
      msg.position = {static_cast<float>(target_.x), static_cast<float>(target_.y),
        static_cast<float>(target_.z)};
    }
    msg.yaw = yaw_;
    msg.timestamp = get_clock()->now().nanoseconds() / 1000;
    setpoint_pub_->publish(msg);

    if (setpoint_count_ < 10) {
      ++setpoint_count_;
    }
  }

  void publishVehicleCommand(uint16_t command, float param1, float param2 = 0.0f)
  {
    VehicleCommand msg{};
    msg.param1 = param1;
    msg.param2 = param2;
    msg.command = command;
    msg.target_system = static_cast<uint8_t>(target_system_);
    msg.target_component = 1;
    msg.source_system = 1;
    msg.source_component = 1;
    msg.from_external = true;
    msg.timestamp = get_clock()->now().nanoseconds() / 1000;
    command_pub_->publish(msg);
  }

  const char * phaseName() const
  {
    switch (phase_) {
      case Phase::STANDBY: return "SURU_BEKLE";
      case Phase::WAIT_DATA: return "BEKLE";
      case Phase::CLIMB:
      case Phase::TRANSIT:
      case Phase::HOLD:
        if (engel_kacis_) {return "ENGEL_KACIS";}
        if (landing_failed_) {return "INIS_BASARISIZ";}
        if (tilt_hold_) {return "EGIM_BEKLEME";}
        if (retrying_) {return phase_ == Phase::HOLD ? "TEKRAR_BEKLEME" : "TEKRAR_YUKSELIS";}
        return phase_ == Phase::CLIMB ? "TIRMAN" : (phase_ == Phase::TRANSIT ? "GECIS" : "BEKLEME");
      case Phase::LAND_WAIT: return "INIS_BEKLE";
      case Phase::LAND_TRACK: return "INIS_TAKIP";
      case Phase::LAND_FINAL: return "SON_YAKLASMA";
      case Phase::LAND_TOUCH: return "KONMA";
      case Phase::LANDED: return "INDI";
    }
    return "?";
  }

  rclcpp::Publisher<OffboardControlMode>::SharedPtr offboard_pub_;
  rclcpp::Publisher<TrajectorySetpoint>::SharedPtr setpoint_pub_;
  rclcpp::Publisher<VehicleCommand>::SharedPtr command_pub_;
  rclcpp::Publisher<std_msgs::msg::Bool>::SharedPtr active_pub_;
  rclcpp::Publisher<NavSatFix>::SharedPtr ref_pub_;
  rclcpp::Publisher<nav_msgs::msg::Path>::SharedPtr ugv_plan_pub_;
  rclcpp::Publisher<std_msgs::msg::String>::SharedPtr controller_pub_;
  rclcpp::Publisher<nav_msgs::msg::Odometry>::SharedPtr drone_state_pub_;
  rclcpp::Subscription<VehicleLocalPosition>::SharedPtr local_pos_sub_;
  rclcpp::Subscription<VehicleControlMode>::SharedPtr control_mode_sub_;
  rclcpp::Subscription<NavSatFix>::SharedPtr ugv_fix_sub_;
  rclcpp::Subscription<std_msgs::msg::String>::SharedPtr command_sub_;
  rclcpp::Subscription<rosgraph_msgs::msg::Clock>::SharedPtr clock_sub_;
  std::chrono::steady_clock::time_point saat_abone_t_;

  void aboneSaat()
  {
    clock_sub_.reset();
    clock_sub_ = create_subscription<rosgraph_msgs::msg::Clock>(
      "/clock", rclcpp::ClockQoS(),
      [this](const rosgraph_msgs::msg::Clock::SharedPtr msg) {
        sim_now_ = msg->clock.sec + msg->clock.nanosec * 1e-9;
        has_clock_ = true;
      });
    saat_abone_t_ = std::chrono::steady_clock::now();
  }

  // ROS kesfi /clock yayincisini kacirdiysa (cok surec ayni anda acilinca) 5 s'de bir yeniden abone ol
  void saatKontrol()
  {
    if (has_clock_ || std::chrono::steady_clock::now() - saat_abone_t_ < std::chrono::seconds(5)) {return;}
    RCLCPP_WARN(get_logger(), "/clock gelmiyor: aboneligi yeniden kuruyorum (ROS kesfi kacirmis olabilir).");
    aboneSaat();
  }
  rclcpp::Subscription<nav_msgs::msg::Path>::SharedPtr ugv_plan_sub_;
  rclcpp::Subscription<MultiDOFJointTrajectory>::SharedPtr trajectory_sub_;
  rclcpp::Subscription<AprilTagDetectionArray>::SharedPtr tag_sub_;
  rclcpp::Subscription<nav_msgs::msg::Odometry>::SharedPtr ugv_odom_sub_;
  rclcpp::TimerBase::SharedPtr timer_;

  rclcpp::Clock steady_clock_{RCL_STEADY_TIME};

  std::optional<VehicleLocalPosition> local_pos_;
  VehicleControlMode control_mode_{};
  std::optional<NavSatFix> ugv_fix_;
  rclcpp::Time ugv_fix_time_{0, 0, RCL_STEADY_TIME};
  double ugv_fix_sim_{-1e9};

  Phase phase_{Phase::WAIT_DATA};
  Phase published_phase_{Phase::LANDED};
  bool swarm_mode_{false};
  std::string handover_name_;
  rclcpp::Subscription<std_msgs::msg::String>::SharedPtr handover_sub_;
  rclcpp::node_interfaces::OnSetParametersCallbackHandle::SharedPtr param_cb_;
  rclcpp::Publisher<std_msgs::msg::String>::SharedPtr phase_pub_;
  Ned target_{0.0, 0.0, 0.0};
  double climb_x_{0.0};
  double climb_y_{0.0};
  float yaw_{0.0f};

  bool engage_requested_{false};
  int engage_retry_ticks_{0};
  int setpoint_count_{0};

  // otonom inis
  double sim_now_{0.0};
  bool has_clock_{false};
  double land_start_sim_{0.0};
  Ned land_hold_{0.0, 0.0, 0.0};
  std::optional<Plan> plan_;
  int plans_received_{0};
  int plans_stale_{0};
  double max_plan_age_{0.5};
  std::string landing_controller_{"FollowPath"};
  bool ref_sent_{false};
  double last_ref_lat_{0.0};
  double last_ref_lon_{0.0};
  double max_extrapolation_{2.0};

  // son yaklasma ve inis
  rclcpp::Subscription<PointStamped>::SharedPtr rendezvous_sub_;
  rclcpp::Subscription<PointStamped>::SharedPtr ugv_stop_sub_;
  rclcpp::Subscription<PointStamped>::SharedPtr pad_sub_;
  rclcpp::Subscription<VehicleLandDetected>::SharedPtr land_detected_sub_;
  rclcpp::Subscription<GoalStatusArray>::SharedPtr status_to_pose_sub_;
  rclcpp::Subscription<GoalStatusArray>::SharedPtr status_through_sub_;
  rclcpp_action::Client<NavigateToPose>::SharedPtr nav_to_pose_;
  rclcpp_action::Client<NavigateThroughPoses>::SharedPtr nav_through_;
  std::optional<std::array<double, 3>> rendezvous_;  // bulusma noktasi, yerel ENU
  std::optional<std::array<double, 2>> ugv_stop_;    // UGV base_link durma noktasi, map
  std::optional<PadFix> pad_;                         // tag ile olculen pad, yerel ENU
  std::optional<nav_msgs::msg::Path> orig_path_;      // bulusma hedefinden onceki Nav2 yolu
  FinalSetpoint final_sp_{{0.0, 0.0, 0.0}, {0.0, 0.0, 0.0}, {0.0, 0.0, 0.0}, false};
  rclcpp::Subscription<std_msgs::msg::Float64MultiArray>::SharedPtr ugv_brake_sub_;
  rclcpp::Publisher<geometry_msgs::msg::TwistStamped>::SharedPtr ugv_cmd_pub_;
  std::optional<Brake> brake_;
  bool stop_profile_{true};
  bool ugv_hold_{false};
  double ugv_wz_{0.0};
  double rendezvous_stamp_{-1.0};
  Meet meet_{Meet::NONE};
  int meet_seq_{0};
  bool meet_through_{false};
  bool preempted_{false};
  bool to_pose_active_{false};
  bool through_active_{false};
  bool landed_{false};
  double ugv_yaw_{0.0};
  double ugv_vx_{0.0};
  double final_start_sim_{0.0};
  double ugv_stopped_since_{-1.0};
  double align_height_{1.0}, align_total_{40.0}, son_hiza_err_{-1.0}, son_hiza_dz_{-1.0};
  bool son_tag_kucuk_{false};
  std::string son_neden_;
  rclcpp::Publisher<std_msgs::msg::String>::SharedPtr detay_pub_;
  rclcpp::TimerBase::SharedPtr detay_timer_;
  rclcpp::Publisher<std_msgs::msg::String>::SharedPtr engel_pub_;
  rclcpp::TimerBase::SharedPtr engel_timer_;
  double tag_arama_{-1.0}, align_t0_{-1.0}, tag_fresh_{0.5}, tag_search_height_{8.0}, tag_search_timeout_{20.0};
  double aligned_since_{-1.0};
  double land_cmd_sim_{0.0};
  double landed_since_{-1.0};
  double align_tol_{0.10};
  double align_timeout_{6.0};
  double final_timeout_{25.0};
  double resume_spacing_{5.0};
  // bulusma hedefi icin Nav2 goal toleransi
  static constexpr const char * kTolParam = "general_goal_checker.xy_goal_tolerance";
  rclcpp::AsyncParametersClient::SharedPtr params_client_;
  double meeting_tol_{0.05};
  double orig_tol_{0.25};
  bool tol_overridden_{false};
  double disarm_height_{0.10};
  double still_time_{1.0};
  double still_speed_{0.1};
  double min_descent_{0.25};
  double land_start_z_{0.0};
  double still_since_{-1.0};
  double maybe_since_{-1.0};
  bool maybe_landed_{false};
  double target_height_{0.5};
  double disarm_cmd_sim_{-1.0};

  // otomatik inis
  std::deque<double> tag_times_;                   // tag tespit anlari (sim) [s]
  std::deque<std::array<double, 3>> ugv_track_;    // UGV (t, x, y), map
  bool auto_blocked_{false};
  double auto_min_ugv_speed_{-1.0};
  double auto_tag_window_{0.5};
  int auto_min_detections_{3};

  double hover_height_{15.0};
  double offset_right_{5.0};
  double offset_forward_{0.0};
  double tolerance_{0.5};
  double fix_timeout_{3.0};
  int target_system_{1};
  int tag_id_{-1};                                    // -1: her tag
  int small_tag_id_{-1};
  int retry_max_{-1}, retries_{0};
  double retry_height_{15.0}, tag_lost_timeout_{3.0}, plan_stale_timeout_{3.0}, land_wait_timeout_{10.0};
  double pad_miss_dist_{0.45}, goal_height_{-1.0}, last_tag_sim_{-1e9};
  bool track_ugv_{false}, retrying_{false}, landing_failed_{false};
  bool ugv_ok_{true}, tilt_hold_{false};
  std::string published_phase_name_;
  // engel
  std::vector<move_drone::engel::Olcum> olcum_;
  move_drone::engel::Ayar engel_ayar_;
  std::map<int, std::array<double, 4>> suru_;    // id -> (ENU konum, alinma ani)
  std::map<int, bool> suru_arm_;                   // id -> motorlar acik mi (inmis drone'lar yok sayilir)
  // drone'lar arasi ayrilma
  double sep_h_{2.0}, sep_v_{2.0}, ayrilma_temiz_{-1.0}, ayrilma_h_{0.0}, ayrilma_v_{0.0};
  std::vector<int64_t> oncelik_;
  bool ayrilma_bekle_{false};
  int ayrilma_kim_{-1};
  Ned ayrilma_nokta_{0.0, 0.0, 0.0};
  std::vector<rclcpp::Subscription<sensor_msgs::msg::LaserScan>::SharedPtr> range_subs_;
  std::vector<rclcpp::Subscription<swarm_interfaces::msg::SwarmState>::SharedPtr> swarm_subs_;
  bool engel_kacis_{false};
  double kacis_temiz_{-1.0}, son_engel_t_{-1e9}, kacis_max_{45.0}, kacis_z0_{0.0}, kacis_min_tirmanma_{3.0},
    kacis_takip_adim_{4.0};
  double transit_speed_{5.0};
  double settle_start_{-1.0}, settle_ok_since_{-1.0}, arm_bekle_since_{-1.0}, arm_timeout_{30.0};
  bool settle_done_{false};
  // inisin dogrulanmasi (inilen UGV'nin kendi GPS'i)
  rclcpp::Subscription<NavSatFix>::SharedPtr tgt_fix_sub_;
  std::optional<NavSatFix> tgt_fix_;
  double tgt_fix_sim_{-1e9}, landed_max_offset_{2.0}, landed_follow_dist_{2.0};
  bool landed_ref_ok_{false};
  rclcpp::Subscription<NavSatFix>::SharedPtr drone_fix_sub_;
  std::optional<NavSatFix> drone_fix_;
  double drone_fix_sim_{-1e9};
  std::array<double, 2> landed_ugv_ll_{0.0, 0.0}, landed_drone_ll_{0.0, 0.0};   // inis anindaki GPS'ler
  Ned transit_sp_{0.0, 0.0, 0.0};                 // GECIS tavsan noktasi (NED)
  std::array<double, 3> kacis_v_{0.0, 0.0, 0.0};
  std::string kacis_neden_;
  double landing_timeout_{90.0};
  rclcpp::Subscription<std_msgs::msg::Bool>::SharedPtr ugv_ok_sub_;
};

}  // namespace move_drone

int main(int argc, char ** argv)
{
  rclcpp::init(argc, argv);
  rclcpp::spin(std::make_shared<move_drone::DroneMission>());
  rclcpp::shutdown();
  return 0;
}
