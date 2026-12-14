// ugv_formation_agent: UGV surusunde bir takipcinin formasyon kontrolcusu (her takipcide bir tane,
// aracin namespace'inde calisir).
//
// Lider (Nav2 ile surulen UGV) ve takipci ayni haritada: her UGV'nin navsat datum'u Gazebo
// dunyasinin orijini, 'map' = dunya ENU. Liderin global odometrisinden (<lider>/odometry/global)
// kendi slotu hesaplanir:
//   slot = p_L + R(theta_L) [offset_x, offset_y]     (offset liderin govde frame'inde: x ileri, y sol)
//   slotun yonu = theta_L, ileri hizi v_r = v_L - w_L offset_y, donus hizi w_r = w_L
// Diferansiyel surus araci yana kayamaz; slot Kanayama izleme kontrolcusuyle izlenir:
//   e = R(-theta) (slot - p),  e_theta = theta_L - theta
//   v = v_r cos(e_theta) + kx e_x
//   w = w_r + v_r ky e_y + kth sin(e_theta)
// Kanayama kucuk hatalar icindir. Lider hareket ederken slot uzaksa (> 1 m ya da yon farki > 60
// derece: formasyon degisikligi, liderin yerinde donmesi) 'yaklasiyor' kipi: aracin l_p onundeki
// nokta q, slotun karsilik gelen noktasina q* = slot + l_p e_theta_L cekilir (tek integrator gibi):
//   u = q*' + k_p (q* - q)  (|u| <= |v_L| + catchup_speed),  v = e_theta . u,  w = e_perp . u / l_p
//   w siniri asilirsa u (v ve w birlikte) kuculur: tutarsiz kirpma salinim uretiyordu. l_p 1.0 m, k_p 0.5:
//   0.4 m / 0.8'de w hemen doyup arkadaki arac zikzak yapiyordu (hizli degil, guvenli ve tam oturma).
//   Geri gidis en fazla reverse_max (0.3 m/s).
// Slota yaklasinca (< 0.5 m ve < 30 derece) yeniden Kanayama. Komutlar ivme (accel_max 0.5 m/s^2) ve acisal
// ivme (alpha_max 1.5 rad/s^2) ile yumusatilir; sonra carpisma onleme (CBF).
// Lider dururken takipci slotundan uzaksa (baslangic, yeniden kurulum) once slota gider
// (donup surer, gerekirse geri), sonra liderin yonune doner.
//
// Formasyon calisirken degisebilir: /ugv_suru/formasyon (swarm_interfaces/UgvFormation, kalici;
// RViz'deki 'UGV Formasyon' paneli yayinlar). Baslangic formasyonu formation_names/_x/_y
// parametreleriyle de verilebilir.
// Atama (auto_assign): formasyon bir yer kumesi; takipciler kimin nereye gidecegini, liderin
// frame'inde konumlarina gore toplam yer degistirme (karesi) en az olacak sekilde secer. Her ajan
// ayni hesabi ayni veriyle yapar (mesajlasma yok; permutasyonlar sabit sirada, ilk en iyi kazanir).
// Yeni formasyon gelince ya da lider yerinde buyuk bir donus yapinca (> 100 derece) yeniden
// atanir; mevcut atama %20'den az kotuyse degismez (titreme olmasin). Birbirinin onunden gecmesi
// gereken atamalar (CBF ile kilitlenir) boylece olusmaz. Aldigi yer <ns>/formasyon_slotu'na
// (geometry_msgs/PointStamped, kalici; x ileri, y sol) yazilir.
//
// Carpisma onleme (CBF, kontrol bariyer fonksiyonu): pad'ler 1 m x 1 m. Her arac, govdesinin
// yonunde +-circle_offset (0.25 m) noktalarina konmus iki daireyle (circle_radius 0.56 m) temsil
// edilir; ikisi birlikte 1 m'lik pad'i kaplar. Iki aracin her daire cifti arasinda
// D = 2 r + safety_margin korunur:
//   h = |c_k - c_m|^2 - D^2 >= 0,  h' >= -gamma h,  c_k' = v e_theta + k l w e_perp
//   -> 2 (c_k - c_m).e_theta v + 2 k l (c_k - c_m).e_perp w >= 2 (c_k - c_m).c_m' - gamma h
// Kisitlar hem ileri hizda (v) hem donuste (w) dogrusal: komsuya dogru donmek de kisitlanir.
// (v, w), nominale en yakin (v-v0)^2 + c_w (w-w0)^2 olacak sekilde secilir (2 degiskenli kucuk QP:
// aday noktalar = nominal, kisit sinirlarina izdusumler, sinir kesisimleri). Uygun nokta yoksa en
// az ihlal eden secilir. Lider ve diger takipciler (others) komsudur; lider yol vermez (Nav2),
// takipciler verir. Simetrik kilitlenmeyi (iki takipci ayni anda ayni sekilde yol vermeye calisip
// birbirini durdurur ya da yan yana slotlarindan uzaklasir) kirmak icin oncelik: takipcilerden adi
// en kucuk olan donus sapmasina yuksek agirlik verir (yonunu korur, gerekirse yavaslar), digerleri
// dusuk (donerek yol verir). Kinematik testte (yan degistirme, liderin yerinde donmesi, sutun /
// genis V gecisleri) oncelikle hic temas yok ve hepsi slotuna oturdu; simetrik agirliklarla
// donus ya da yan degistirme kilitleniyordu.
// Kilit (hold_topic, std_msgs/Bool, kalici; varsayilan /ugv_suru/kilit): true iken lider durunca
// takipci de oldugu yerde durur, slota gitme / hizalanma manevrasi yapmaz (ustune drone iniyor
// olabilir). Lider hareket ederken kilit fark etmez: formasyon izlenir.
//
// Cikis: <ns>/cmd_vel (TwistStamped; twist_mux 'external' girisi, Nav2'nin kullandigi giris).
//   ros2 run move_drone ugv_formation_agent --ros-args -r __ns:=/a200_0001 -p offset_y:=0.5

#include <algorithm>
#include <array>
#include <chrono>
#include <cmath>
#include <limits>
#include <map>
#include <memory>
#include <string>
#include <vector>

#include "geometry_msgs/msg/point_stamped.hpp"
#include "geometry_msgs/msg/twist_stamped.hpp"
#include "nav_msgs/msg/odometry.hpp"
#include "rclcpp/rclcpp.hpp"
#include "std_msgs/msg/bool.hpp"
#include "swarm_interfaces/msg/ugv_formation.hpp"

using namespace std::chrono_literals;

namespace move_drone
{

struct Pose2
{
  double x{0.0}, y{0.0}, th{0.0}, v{0.0}, w{0.0}, t{-1.0};
};

static double wrapPi(double a) {return std::atan2(std::sin(a), std::cos(a));}

static std::string bare(const std::string & ns)
{
  return ns.empty() || ns[0] != '/' ? ns : ns.substr(1);
}

class UgvFormationAgent : public rclcpp::Node
{
public:
  UgvFormationAgent()
  : Node("ugv_formation_agent")
  {
    if (!has_parameter("use_sim_time")) {declare_parameter<bool>("use_sim_time", true);}
    set_parameter(rclcpp::Parameter("use_sim_time", true));
    leader_ns_ = declare_parameter<std::string>("leader_ns", "/a200_0000");
    ox_ = declare_parameter<double>("offset_x", -2.0);
    oy_ = declare_parameter<double>("offset_y", 1.0);
    kx_ = declare_parameter<double>("kx", 1.0);
    ky_ = declare_parameter<double>("ky", 1.5);
    kth_ = declare_parameter<double>("kth", 2.0);
    v_max_ = declare_parameter<double>("v_max", 1.3);
    w_max_ = declare_parameter<double>("w_max", 1.5);
    circle_l_ = declare_parameter<double>("circle_offset", 0.25);     // daireler govdede +-l [m]
    circle_r_ = declare_parameter<double>("circle_radius", 0.56);     // pad'in yarisini kaplar [m]
    margin_ = declare_parameter<double>("safety_margin", 0.25);        // daireler arasi bosluk [m]
    cbf_gamma_ = declare_parameter<double>("cbf_gamma", 0.6);         // [1/s]
    cbf_range_ = declare_parameter<double>("cbf_range", 5.0);         // bu mesafedeki araclar [m]
    cw_ = declare_parameter<double>("cbf_turn_weight", -1.0);         // donus sapmasinin agirligi
                                                                      // (< 0: oncelige gore 6.0 / 2.0)
    lp_ = declare_parameter<double>("approach_lookahead", 1.0);       // yaklasma kipi: l_p [m]
    kp_ = declare_parameter<double>("approach_gain", 0.5);            // yaklasma kipi: k_p [1/s]
    catchup_ = declare_parameter<double>("catchup_speed", 0.3);       // yaklasma: liderden en fazla bu kadar hizli
    rev_max_ = declare_parameter<double>("reverse_max", 0.3);         // yaklasma: geri gidis siniri [m/s]
    acc_max_ = declare_parameter<double>("accel_max", 0.5);           // [m/s^2]
    alpha_max_ = declare_parameter<double>("alpha_max", 1.5);         // [rad/s^2]
    safe_dist_ = 2.0 * circle_r_ + margin_;
    const auto others = declare_parameter<std::vector<std::string>>("others", std::vector<std::string>{});
    const auto hold_topic = declare_parameter<std::string>("hold_topic", "/ugv_suru/kilit");
    const auto formation_topic = declare_parameter<std::string>("formation_topic", "/ugv_suru/formasyon");
    f_names_ = declare_parameter<std::vector<std::string>>("formation_names", std::vector<std::string>{});
    f_x_ = declare_parameter<std::vector<double>>("formation_x", std::vector<double>{});
    f_y_ = declare_parameter<std::vector<double>>("formation_y", std::vector<double>{});
    auto_assign_ = declare_parameter<bool>("auto_assign", true);
    if (f_x_.size() != f_names_.size() || f_y_.size() != f_names_.size()) {
      f_names_.clear();
    }
    for (auto & n : f_names_) {n = bare(n);}
    perm_.resize(f_names_.size());
    for (size_t i = 0; i < perm_.size(); ++i) {perm_[i] = static_cast<int>(i);}

    me_ns_ = get_namespace();
    const auto latched = rclcpp::QoS(1).transient_local().reliable();
    hold_sub_ = create_subscription<std_msgs::msg::Bool>(
      hold_topic, latched,
      [this](const std_msgs::msg::Bool::SharedPtr m) {
        if (m->data != hold_) {
          RCLCPP_WARN(get_logger(), "kilit %s", m->data ? "ACIK: lider durunca yerimde dururum" : "kapali");
        }
        hold_ = m->data;
      });
    formation_sub_ = create_subscription<swarm_interfaces::msg::UgvFormation>(
      formation_topic, latched,
      std::bind(&UgvFormationAgent::onFormation, this, std::placeholders::_1));
    leader_sub_ = create_subscription<nav_msgs::msg::Odometry>(
      leader_ns_ + "/odometry/global", 10,
      [this](const nav_msgs::msg::Odometry::SharedPtr m) {leader_ = toPose(*m);});
    own_sub_ = create_subscription<nav_msgs::msg::Odometry>(
      "odometry/global", 10, [this](const nav_msgs::msg::Odometry::SharedPtr m) {own_ = toPose(*m);});
    for (const auto & o : others) {
      if (bare(o) == bare(leader_ns_) || bare(o) == bare(me_ns_)) {continue;}   // lider ayrica dinleniyor
      other_subs_.push_back(create_subscription<nav_msgs::msg::Odometry>(
          o + "/odometry/global", 10,
          [this, o](const nav_msgs::msg::Odometry::SharedPtr m) {others_[o] = toPose(*m);}));
    }
    if (cw_ < 0.0) {                               // oncelik: takipciler arasinda adi en kucuk olan
      bool first = true;
      for (const auto & o : others) {
        if (bare(o) != bare(leader_ns_) && bare(o) < bare(me_ns_)) {first = false;}
      }
      // yol veren: 0.25 idi; one yaklasirken yavaslamak yerine yana kirip zikzak yapiyordu. 2.0: once yavaslar,
      // simetrik kilitlenmede yine de once o doner (6.0'a gore)
      cw_ = first ? 6.0 : 2.0;
      priority_ = first ? "yuksek: yonunu korur, gerekirse yavaslar" : "yol verir: once yavaslar, gerekirse doner";
    } else {
      priority_ = "elle verildi";
    }
    cmd_pub_ = create_publisher<geometry_msgs::msg::TwistStamped>("cmd_vel", 10);
    slot_pub_ = create_publisher<geometry_msgs::msg::PointStamped>("formasyon_slotu", latched);
    publishSlot();
    timer_ = create_wall_timer(50ms, std::bind(&UgvFormationAgent::loop, this));
    RCLCPP_INFO(get_logger(), "%s: lider %s'in %.1f m %s, %.1f m %s tarafinda | carpisma onleme: merkezler "
      "arasi >= %.2f m (2 daire/arac, %zu komsu + lider), oncelik %s | formasyon: %s", me_ns_.c_str(),
      leader_ns_.c_str(), std::abs(ox_),
      ox_ < 0 ? "arkasinda" : "onunde", std::abs(oy_), oy_ >= 0 ? "sol" : "sag", safe_dist_,
      other_subs_.size(), priority_.c_str(), formation_topic.c_str());
  }

private:
  Pose2 toPose(const nav_msgs::msg::Odometry & m)
  {
    const auto & q = m.pose.pose.orientation;
    Pose2 p;
    p.x = m.pose.pose.position.x;
    p.y = m.pose.pose.position.y;
    p.th = std::atan2(2.0 * (q.w * q.z + q.x * q.y), 1.0 - 2.0 * (q.y * q.y + q.z * q.z));
    p.v = m.twist.twist.linear.x;                  // govde frame'inde
    p.w = m.twist.twist.angular.z;
    p.t = now().seconds();
    return p;
  }

  void onFormation(const swarm_interfaces::msg::UgvFormation::SharedPtr m)
  {
    const size_t n = std::min({m->names.size(), m->x.size(), m->y.size()});
    f_names_.clear();
    for (size_t i = 0; i < n; ++i) {f_names_.push_back(bare(m->names[i]));}
    f_x_.assign(m->x.begin(), m->x.begin() + n);
    f_y_.assign(m->y.begin(), m->y.begin() + n);
    auto_assign_ = m->auto_assign;
    perm_.resize(n);
    for (size_t i = 0; i < n; ++i) {perm_[i] = static_cast<int>(i);}   // karsilastirma: ada gore
    pending_assign_ = true;
    RCLCPP_WARN(get_logger(), "YENI FORMASYON alindi (%zu yer, atama %s)", n, auto_assign_ ? "otomatik" : "ada gore");
  }

  // Yerleri takipcilere dagit (bkz. dosya basi). Veri eksikse ada gore.
  void assign()
  {
    pending_assign_ = false;
    assign_heading_ = leader_.th;
    const auto me = bare(me_ns_);
    const auto it = std::find(f_names_.begin(), f_names_.end(), me);
    if (it == f_names_.end()) {return;}
    const size_t me_i = static_cast<size_t>(it - f_names_.begin());
    const size_t n = f_names_.size();
    std::vector<int> best = perm_;
    if (auto_assign_) {
      // takipcilerin liderin frame'indeki konumlari
      const double t = now().seconds();
      const double cL = std::cos(leader_.th), sL = std::sin(leader_.th);
      std::vector<std::array<double, 2>> rel(n);
      bool ok = true;
      for (size_t i = 0; i < n; ++i) {
        const Pose2 * P = nullptr;
        if (f_names_[i] == me) {
          P = &own_;
        } else {
          for (const auto & [name, o] : others_) {
            if (bare(name) == f_names_[i]) {P = &o;}
          }
        }
        if (!P || P->t < 0 || t - P->t > 1.0) {ok = false; break;}
        const double dx = P->x - leader_.x, dy = P->y - leader_.y;
        rel[i] = {cL * dx + sL * dy, -sL * dx + cL * dy};
      }
      if (ok && n <= 7) {
        auto cost = [&](const std::vector<int> & p) {
            double c = 0.0;
            for (size_t i = 0; i < n; ++i) {
              const double ex = rel[i][0] - f_x_[p[i]], ey = rel[i][1] - f_y_[p[i]];
              c += ex * ex + ey * ey;
            }
            return c;
          };
        std::vector<int> p(n);
        for (size_t i = 0; i < n; ++i) {p[i] = static_cast<int>(i);}
        double best_cost = std::numeric_limits<double>::infinity();
        std::vector<int> cand;
        do {
          const double c = cost(p);
          if (c < best_cost - 1e-9) {best_cost = c; cand = p;}
        } while (std::next_permutation(p.begin(), p.end()));
        const double cur = cost(perm_);
        if (best_cost < 0.8 * cur - 0.5) {best = cand;}       // %20'den iyi degilse mevcut kalsin
      } else if (!ok) {
        RCLCPP_WARN(get_logger(), "atama: takipcilerin konumu eksik, ada gore dagitildi");
      }
    }
    perm_ = best;
    const double nx = f_x_[perm_[me_i]], ny = f_y_[perm_[me_i]];
    if (std::abs(nx - ox_) > 1e-6 || std::abs(ny - oy_) > 1e-6) {
      RCLCPP_WARN(get_logger(), "SLOTUM: (%.2f, %.2f) -> (%.2f, %.2f) [ileri, sol]", ox_, oy_, nx, ny);
    }
    ox_ = nx;
    oy_ = ny;
    publishSlot();
  }

  void publishSlot()
  {
    geometry_msgs::msg::PointStamped m;
    m.header.stamp = now();
    m.header.frame_id = bare(leader_ns_);
    m.point.x = ox_;
    m.point.y = oy_;
    slot_pub_->publish(m);
  }

  void loop()
  {
    const double t = now().seconds();
    double v = 0.0, w = 0.0;
    if (leader_.t < 0 || own_.t < 0 || t - leader_.t > 1.0 || t - own_.t > 1.0) {
      RCLCPP_WARN_THROTTLE(get_logger(), *get_clock(), 3000, "Lider ya da kendi odometrim yok/eski; duruyorum.");
      publish(0.0, 0.0);
      last_v_ = 0.0;
      last_w_ = 0.0;
      return;
    }
    // yeniden atama: yeni formasyon ya da liderin yerinde buyuk donusu
    if (auto_assign_ && !f_names_.empty() && std::abs(leader_.v) < 0.2 &&
      std::abs(wrapPi(leader_.th - assign_heading_)) > 100.0 * M_PI / 180.0)
    {
      pending_assign_ = true;
    }
    if (pending_assign_) {assign();}
    const double cL = std::cos(leader_.th), sL = std::sin(leader_.th);
    const double sx = leader_.x + cL * ox_ - sL * oy_;
    const double sy = leader_.y + sL * ox_ + cL * oy_;
    const double dx = sx - own_.x, dy = sy - own_.y;
    const double c = std::cos(own_.th), s = std::sin(own_.th);
    const double ex = c * dx + s * dy, ey = -s * dx + c * dy;
    const double eth = wrapPi(leader_.th - own_.th);
    const double dist = std::hypot(dx, dy);
    const double vr = leader_.v - leader_.w * oy_;
    const double wr = leader_.w;

    if (hold_ && std::abs(vr) < 0.05 && std::abs(wr) < 0.05) {
      mode_ = "kilitli";                           // lider durdu, ustume drone iniyor olabilir
    } else if (std::abs(vr) < 0.05 && std::abs(wr) < 0.05 && dist > 0.25) {
      // lider duruyor, slotumdan uzagim: slota don-sur (arkadaysa geri giderek)
      double bearing = std::atan2(dy, dx) - own_.th;
      double dir = 1.0;
      if (std::cos(bearing) < 0.0) {bearing += M_PI; dir = -1.0;}
      bearing = wrapPi(bearing);
      w = kth_ * bearing;
      v = std::abs(bearing) < 0.5 ? dir * std::min(kx_ * dist, 0.6) : 0.0;
      mode_ = "slota gidiyor";
    } else if (std::abs(vr) < 0.05 && std::abs(wr) < 0.05) {
      w = std::abs(eth) > 0.05 ? kth_ * eth : 0.0;  // slottayim: liderin yonune don
      mode_ = std::abs(eth) > 0.05 ? "hizalaniyor" : "slotta bekliyor";
    } else {
      // uzak slot: yaklasma kipi (histerezisli), yakinda Kanayama
      if (dist > 1.0 || std::abs(eth) > 60.0 * M_PI / 180.0) {
        approach_ = true;
      } else if (dist < 0.5 && std::abs(eth) < 30.0 * M_PI / 180.0) {
        approach_ = false;
      }
      if (approach_) {
        // slotun hizi: s' = v_L e_L + w_L J R o
        const double rox = cL * ox_ - sL * oy_, roy = sL * ox_ + cL * oy_;
        const double svx = leader_.v * cL - leader_.w * roy, svy = leader_.v * sL + leader_.w * rox;
        const double qx = own_.x + lp_ * c, qy = own_.y + lp_ * s;            // aracin onundeki nokta
        const double tqx = sx + lp_ * cL, tqy = sy + lp_ * sL;                 // slotun karsiligi
        double ux = svx - leader_.w * lp_ * sL + kp_ * (tqx - qx);
        double uy = svy + leader_.w * lp_ * cL + kp_ * (tqy - qy);
        const double vmax_y = std::min(v_max_, std::abs(leader_.v) + catchup_);
        const double un = std::hypot(ux, uy);
        if (un > vmax_y) {ux *= vmax_y / un; uy *= vmax_y / un;}
        v = c * ux + s * uy;
        w = (-s * ux + c * uy) / lp_;
        if (std::abs(w) > w_max_) {                  // v ve w birlikte kuculur (yon tutarli)
          const double k = w_max_ / std::abs(w);
          v *= k;
          w *= k;
        }
        v = std::max(v, -rev_max_);
        mode_ = "slota yaklasiyor";
      } else {
        v = vr * std::cos(eth) + kx_ * ex;
        w = wr + vr * ky_ * ey + kth_ * std::sin(eth);
        mode_ = "formasyonda";
      }
    }
    v = std::clamp(v, -v_max_, v_max_);
    w = std::clamp(w, -w_max_, w_max_);
    // yumusatma: ivme ve acisal ivme siniri, bir onceki NOMINAL komuta gore. (CBF'nin duzelttigi komut
    // saklanirsa yumusatma onu bir sonraki adima tasiyip araci CBF ciktisina kilitliyordu: takipciler
    // -1.3 m/s geri / 0 m/s'de takili kaldi.) CBF asagida guvenlik icin aninda mudahale eder.
    if (last_cmd_t_ > 0.0) {
      const double dt = std::clamp(t - last_cmd_t_, 0.0, 0.2);
      v = std::clamp(v, last_v_ - acc_max_ * dt, last_v_ + acc_max_ * dt);
      w = std::clamp(w, last_w_ - alpha_max_ * dt, last_w_ + alpha_max_ * dt);
    }
    last_v_ = v;
    last_w_ = w;
    last_cmd_t_ = t;

    // carpisma onleme: (v, w) CBF kisitlarini saglayan, nominale en yakin komut
    const double v_nom = v, w_nom = w;
    safeCommand(v, w, t);
    publish(v, w);
    if (std::abs(v - v_nom) > 0.02 || std::abs(w - w_nom) > 0.05) {
      RCLCPP_WARN_THROTTLE(get_logger(), *get_clock(), 1000,
        "CARPISMA ONLEME: %s merkezler %.2f m (daire sinir %.2f m) -> v %.2f -> %.2f m/s, w %.2f -> %.2f rad/s%s",
        nearest_.c_str(), dmin_, safe_dist_, v_nom, v, w_nom, w, infeasible_ ? " (uygun komut yok: en az ihlal)" : "");
    }
    RCLCPP_INFO_THROTTLE(get_logger(), *get_clock(), 2000,
      "[%s] slota uzaklik %.2f m (ileri %.2f, yan %.2f), yon farki %.1f derece | v %.2f m/s, w %.2f rad/s | "
      "en yakin %s %.2f m", mode_.c_str(), dist, ex, ey, eth * 180.0 / M_PI, v, w, nearest_.c_str(), dmin_);
  }

  struct Halfplane
  {
    double av, aw, b;                              // av v + aw w >= b
  };

  // Bir aracin iki dairesi (on k=+1, arka k=-1): konum ve (o aracin v, w'siyle) hizi
  void circles(const Pose2 & P, double cx[2], double cy[2], double vx[2], double vy[2]) const
  {
    const double c = std::cos(P.th), s = std::sin(P.th);
    for (int i = 0; i < 2; ++i) {
      const double k = i == 0 ? 1.0 : -1.0;
      cx[i] = P.x + k * circle_l_ * c;
      cy[i] = P.y + k * circle_l_ * s;
      vx[i] = P.v * c - k * circle_l_ * P.w * s;
      vy[i] = P.v * s + k * circle_l_ * P.w * c;
    }
  }

  // CBF: kendi dairelerim x komsunun daireleri icin dogrusal kisitlar; nominale en yakin (v, w)
  void safeCommand(double & v, double & w, double t)
  {
    std::vector<Halfplane> H;
    dmin_ = std::numeric_limits<double>::infinity();
    nearest_ = "-";
    const double c = std::cos(own_.th), s = std::sin(own_.th);
    double ox[2], oy[2], ovx[2], ovy[2];
    circles(own_, ox, oy, ovx, ovy);
    auto consider = [&](const std::string & name, const Pose2 & o) {
        if (o.t < 0 || t - o.t > 1.0) {return;}
        const double dc = std::hypot(own_.x - o.x, own_.y - o.y);
        if (dc < dmin_) {dmin_ = dc; nearest_ = bare(name);}
        if (dc > cbf_range_) {return;}
        double nx[2], ny[2], nvx[2], nvy[2];
        circles(o, nx, ny, nvx, nvy);
        for (int i = 0; i < 2; ++i) {
          const double k = i == 0 ? 1.0 : -1.0;
          for (int j = 0; j < 2; ++j) {
            const double dx = ox[i] - nx[j], dy = oy[i] - ny[j];
            const double h = dx * dx + dy * dy - safe_dist_ * safe_dist_;
            H.push_back({2.0 * (dx * c + dy * s),
                2.0 * k * circle_l_ * (-dx * s + dy * c),
                2.0 * (dx * nvx[j] + dy * nvy[j]) - cbf_gamma_ * h});
          }
        }
      };
    consider(leader_ns_, leader_);
    for (const auto & [name, o] : others_) {consider(name, o);}
    infeasible_ = false;
    if (H.empty()) {return;}
    // kutu sinirlari
    H.push_back({1.0, 0.0, -v_max_});
    H.push_back({-1.0, 0.0, -v_max_});
    H.push_back({0.0, 1.0, -w_max_});
    H.push_back({0.0, -1.0, -w_max_});
    // izotropik koordinatlar: u = (v, sqrt(cw) w); kisit av v + (aw / sqrt(cw)) u2 >= b
    const double sq = std::sqrt(cw_);
    const double u0[2] = {v, sq * w};
    std::vector<std::array<double, 3>> A;          // (a1, a2, b)
    for (const auto & h : H) {A.push_back({h.av, h.aw / sq, h.b});}
    auto viol = [&](const double u[2]) {
        double m = 0.0;
        for (const auto & a : A) {
          const double n = std::hypot(a[0], a[1]);
          if (n < 1e-9) {m = std::max(m, a[2]); continue;}
          m = std::max(m, (a[2] - a[0] * u[0] - a[1] * u[1]) / n);
        }
        return m;
      };
    std::vector<std::array<double, 2>> cand{{u0[0], u0[1]}, {0.0, 0.0}};
    for (size_t i = 0; i < A.size(); ++i) {
      const double n2 = A[i][0] * A[i][0] + A[i][1] * A[i][1];
      if (n2 < 1e-12) {continue;}
      const double r = (A[i][2] - A[i][0] * u0[0] - A[i][1] * u0[1]) / n2;   // sinira izdusum
      cand.push_back({u0[0] + r * A[i][0], u0[1] + r * A[i][1]});
      for (size_t j = i + 1; j < A.size(); ++j) {                           // iki sinirin kesisimi
        const double det = A[i][0] * A[j][1] - A[i][1] * A[j][0];
        if (std::abs(det) < 1e-9) {continue;}
        cand.push_back({(A[i][2] * A[j][1] - A[i][1] * A[j][2]) / det,
            (A[i][0] * A[j][2] - A[i][2] * A[j][0]) / det});
      }
    }
    double best_cost = std::numeric_limits<double>::infinity(), best_viol = best_cost;
    std::array<double, 2> best{0.0, 0.0};
    for (const auto & u : cand) {
      const double vi = viol(u.data());
      const double cost = (u[0] - u0[0]) * (u[0] - u0[0]) + (u[1] - u0[1]) * (u[1] - u0[1]);
      const bool ok = vi <= 1e-6;
      if (ok ? (best_viol > 1e-6 || cost < best_cost) : (best_viol > 1e-6 && vi < best_viol)) {
        best = u;
        best_cost = cost;
        best_viol = vi;
      }
    }
    infeasible_ = best_viol > 1e-6;
    v = std::clamp(best[0], -v_max_, v_max_);
    w = std::clamp(best[1] / sq, -w_max_, w_max_);
  }

  void publish(double v, double w)
  {
    geometry_msgs::msg::TwistStamped m;
    m.header.stamp = now();
    m.header.frame_id = "base_link";
    m.twist.linear.x = v;
    m.twist.angular.z = w;
    cmd_pub_->publish(m);
  }

  std::string leader_ns_, me_ns_, mode_{"-"}, nearest_{"-"}, priority_;
  double ox_, oy_, kx_, ky_, kth_, v_max_, w_max_, safe_dist_, cbf_gamma_, cbf_range_;
  double circle_l_, circle_r_, margin_, cw_, lp_, kp_;
  double catchup_{0.3}, rev_max_{0.3}, acc_max_{0.5}, alpha_max_{1.5};
  double last_v_{0.0}, last_w_{0.0}, last_cmd_t_{-1.0};
  bool approach_{false};
  std::vector<std::string> f_names_;                // formasyondaki takipciler (bastaki '/' yok)
  std::vector<double> f_x_, f_y_;                   // yerler (liderin govde frame'i)
  std::vector<int> perm_;                           // takipci i -> yer perm_[i]
  bool auto_assign_{true}, pending_assign_{false};
  double assign_heading_{0.0};
  rclcpp::Publisher<geometry_msgs::msg::PointStamped>::SharedPtr slot_pub_;
  double dmin_{0.0};
  bool infeasible_{false};
  Pose2 leader_, own_;
  std::map<std::string, Pose2> others_;
  bool hold_{false};
  rclcpp::Subscription<std_msgs::msg::Bool>::SharedPtr hold_sub_;
  rclcpp::Subscription<swarm_interfaces::msg::UgvFormation>::SharedPtr formation_sub_;
  rclcpp::Subscription<nav_msgs::msg::Odometry>::SharedPtr leader_sub_, own_sub_;
  std::vector<rclcpp::Subscription<nav_msgs::msg::Odometry>::SharedPtr> other_subs_;
  rclcpp::Publisher<geometry_msgs::msg::TwistStamped>::SharedPtr cmd_pub_;
  rclcpp::TimerBase::SharedPtr timer_;
};

}  // namespace move_drone

int main(int argc, char ** argv)
{
  rclcpp::init(argc, argv);
  rclcpp::spin(std::make_shared<move_drone::UgvFormationAgent>());
  rclcpp::shutdown();
  return 0;
}
