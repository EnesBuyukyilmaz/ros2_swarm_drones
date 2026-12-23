// Mesafe sensorleriyle engel degerlendirmesi (formation_agent ve drone_mission ortak).
//
// Sensorler (x500_gimbal model.sdf, mesafe_link; ROS: /uav_<k>/mesafe/<ad>, suru_kamera.launch.py):
//   asagi   dumduz asagi (3 isin)                 ileri   45 derece ileri-asagi (3 isin)
//   yatay   yatay halka: 360 derece, 15 derecede bir (24 isin) x 3 katman (-11.5, 0, +11.5 derece)
//   yukari  dumduz yukari (3 isin)
// Tur topic adinin sonundan anlasilir (turBul).
//
// Kurallar:
//   yatay   hareket yonunun +-koni (45 derece) icindeki isinlarda esik hiza gore buyur:
//             esik = taban + v * tepki + v^2 / (2 fren)     (1 m/s ~4.2 m, 8 m/s ~21.7 m)
//           digerlerinde esik = taban (3 m): drone engele yatayda ~3 m'ye kadar yaklasir (hizliyken
//           fren payi kadar once tepki verir, ~3 m'de durur). Drone zemine alt_min'den (4 m) yakinsa bakilmaz (inis:
//           UGV'ler ve pad'ler). Vurulan nokta drone'dan yatay_alt'tan (3 m) asagidaysa ya da zeminden
//           alt_pay'den alcaksa yatay engel sayilmaz: alt katman (-11.5 derece) hizla buyuyen esikte
//           (10 m/s ~29 m) uzaktaki agac tepesini / zemini 'onde engel' sanip drone'u her seferinde 3 m
//           yukselten kacis dongusune sokuyordu. Alttakini asagi / ileri-asagi sensorleri izler.
//   asagi / ileri-asagi: isinin vurdugu noktanin zeminden yuksekligi (yer_yuk - r sin(egim))
//           alt_pay'den (3 m) buyukse altta engel var (agac tepesi vb.; zemin, UGV ve pad sayilmaz).
//           Engel gorulse de dikeyde alt_dur'a (3 m) kadar alcalinir:
//             asagi       -> engele dikeyde alt_dur'dan (3 m) yakin: alcalma yasak
//             asagi_yakin -> engele dikeyde alt_yakin'dan (2 m) yakin: yukselinmeli (1 m/s alcalirken
//                            tepki gecikmesiyle ~1 m kayma payi)
//           Drone zemine alt_min'den yakinsa bakilmaz.
//   yukari  r < taban: yukselmek tehlikeli (engelden kacarken yukselmek yerine yana kacilir).
//   Vurulan nokta suruden bir drone'un dron_yaricap (1.5 m yatay, 2.5 m dikey) yakinindaysa engel
//   sayilmaz (paralel inislerde drone'lar birbirine birkac metre yaklasiyor).
// Tum yonler ortak ENU'da: x dogu, y kuzey, z yukari; psi_enu govdenin yaw'i (doguya gore CCW).
//
// Insan icin rapor (raporJson): engelin dunyadaki noktasi, drone'a gore yeri (burnuna gore: onunde,
// sag onunde, tam altinda ...), yerden yuksekligi ve duz cumleler: neden, ne yapiyor, ne zaman devam
// eder. formation_agent (inise alcalirken) ve drone_mission (iniste) /uav_<k>/engel'e 2 Hz yayinlar;
// suru_rviz.py engeli RViz'de isaretler, suru_gorev panelin 'Neden alcalmiyor?' kutusuna yazar.
#pragma once

#include <algorithm>
#include <array>
#include <cstdio>
#include <cmath>
#include <limits>
#include <string>
#include <vector>

#include "sensor_msgs/msg/laser_scan.hpp"

namespace move_drone::engel
{

enum class Tur { ASAGI, ILERI_ASAGI, YATAY, YUKARI };

inline Tur turBul(const std::string & topic)
{
  auto biter = [&](const char * s) {
      const std::string e(s);
      return topic.size() >= e.size() && topic.compare(topic.size() - e.size(), e.size(), e) == 0;
    };
  if (biter("yatay")) {return Tur::YATAY;}
  if (biter("yukari")) {return Tur::YUKARI;}
  if (biter("ileri")) {return Tur::ILERI_ASAGI;}
  return Tur::ASAGI;
}

struct Ayar
{
  double taban{3.0};          // her yonde en kucuk guvenli mesafe [m]
  double tepki{1.0};          // tepki suresi [s] (sensor 5-10 Hz + PX4 + kontrol)
  double fren{3.0};           // frenleme ivmesi [m/s^2]
  double koni{0.785};         // hareket yonu konisi [rad]
  double alt_pay{3.0};        // zeminden bu kadar yuksek nesne engel [m]
  double alt_min{4.0};        // drone zemine bundan yakinsa (inis) bakilmaz [m]
  double alt_dur{3.0};        // alttaki engele dikeyde bundan yakin: alcalma durur [m]
  double alt_yakin{2.0};      // alttaki engele dikeyde bundan yakin: yuksel [m]
  double yatay_alt{3.0};      // yatay halka: drone'dan bundan asagida vurulan nokta yatay engel degil [m]
  double max_yas{0.6};        // olcum en fazla bu kadar eski [s]
  double v_min{0.3};          // bunun altinda hiz esigi buyutmez [m/s]
  double katman_min{-0.2}, katman_adim{0.2};   // yatay halkanin dikey katmanlari [rad] (model.sdf)
  double dron_yatay{1.5}, dron_dikey{2.5};     // suru drone'larinin etrafi [m]
};

struct Olcum
{
  Tur tur{Tur::ASAGI};
  double t{-1.0};
  sensor_msgs::msg::LaserScan m;
};

struct Durum
{
  bool yatay{false}, asagi{false}, asagi_yakin{false}, yukari{false};
  double mesafe{std::numeric_limits<double>::infinity()};   // en tehlikeli isinin menzili
  double esik{0.0};
  double yon{std::numeric_limits<double>::quiet_NaN()};      // en tehlikeli yatay engelin yonu (ENU) [rad]
  double alt_mesafe{std::numeric_limits<double>::infinity()}, alt_yukseklik{0.0};   // asagidaki engel
  // rapor icin: vurulan noktalar (ortak ENU), yatay engelin yerden yuksekligi, alttakinin dikey uzakligi
  std::array<double, 3> yatay_nokta{nanArr()}, asagi_nokta{nanArr()};
  double yatay_yukseklik{std::numeric_limits<double>::quiet_NaN()};
  double alt_dikey{std::numeric_limits<double>::infinity()};
  double yukari_mesafe{std::numeric_limits<double>::infinity()};
  static std::array<double, 3> nanArr()
  {
    const double n = std::numeric_limits<double>::quiet_NaN();
    return {n, n, n};
  }
  bool var() const {return yatay || asagi_yakin;}      // kacmak / yukselmek gerekir
  std::string aciklama() const
  {
    char b[160];
    int n = 0;
    if (yatay) {
      n += std::snprintf(b + n, sizeof(b) - n, "yatay engel %.1f m (esik %.1f m, yon %.0f derece) ", mesafe,
        esik, yon * 180.0 / M_PI);
    }
    if (asagi) {
      n += std::snprintf(b + n, sizeof(b) - n, "%s %.1f m (zeminden %.1f m yuksek) ",
        asagi_yakin ? "asagida YAKIN engel" : "asagida engel", alt_mesafe, alt_yukseklik);
    }
    if (yukari) {
      n += std::snprintf(b + n, sizeof(b) - n, "yukari kapali ");
    }
    if (n == 0) {std::snprintf(b, sizeof(b), "engel yok");} else {b[n - 1] = '\0';}
    return b;
  }
};

inline double sar(double a) {return std::atan2(std::sin(a), std::cos(a));}

// p: drone (ENU), v: hiz (ENU), psi_enu: govde yaw'i, yer_yuk: zeminden (UGV'ye gore) yukseklik,
// suru: diger drone'larin konumlari (ENU)
inline Durum degerlendir(
  const std::vector<Olcum> & olc, const Ayar & a, double simdi, const std::array<double, 3> & p,
  const std::array<double, 3> & v, double psi_enu, double yer_yuk,
  const std::vector<std::array<double, 3>> & suru)
{
  Durum d;
  const double hiz = std::hypot(v[0], v[1]);
  const double hareket = std::atan2(v[1], v[0]);
  const double v_esik = a.taban + hiz * a.tepki + hiz * hiz / (2.0 * a.fren);
  double en_kotu = 0.0;                  // r / esik'in tersi: en buyuk 'esik - r' orani
  for (const auto & o : olc) {
    if (o.t < 0.0 || simdi - o.t > a.max_yas || o.m.ranges.empty()) {continue;}
    const auto & m = o.m;
    const int nh = m.angle_increment > 0.0f ?
      std::max(1, static_cast<int>(std::lround((m.angle_max - m.angle_min) / m.angle_increment)) + 1) : 1;
    for (size_t i = 0; i < m.ranges.size(); ++i) {
      const double r = m.ranges[i];
      if (!std::isfinite(r) || r < m.range_min || r > m.range_max) {continue;}
      const double ah = m.angle_min + (static_cast<int>(i) % nh) * m.angle_increment;   // sensorde yatay aci
      // isinin govdedeki yonu (FLU) -> ENU; dikey aci (yukari +)
      double el = 0.0, az_govde = ah;
      if (o.tur == Tur::ASAGI) {el = -M_PI / 2;} else if (o.tur == Tur::YUKARI) {el = M_PI / 2;} else if (
        o.tur == Tur::ILERI_ASAGI) {el = -M_PI / 4;} else {
        el = a.katman_min + (static_cast<int>(i) / nh) * a.katman_adim;
      }
      if (o.tur != Tur::YATAY) {az_govde = 0.0;}
      const double az = psi_enu + az_govde;
      const double rh = r * std::cos(el);
      const std::array<double, 3> h{p[0] + rh * std::cos(az), p[1] + rh * std::sin(az), p[2] + r * std::sin(el)};
      bool dron = false;
      for (const auto & q : suru) {
        if (std::hypot(h[0] - q[0], h[1] - q[1]) < a.dron_yatay && std::abs(h[2] - q[2]) < a.dron_dikey) {
          dron = true;
          break;
        }
      }
      if (dron) {continue;}
      if (o.tur == Tur::YUKARI) {
        if (r < a.taban) {
          d.yukari = true;
          d.yukari_mesafe = std::min(d.yukari_mesafe, r);
        }
        continue;
      }
      if (yer_yuk < a.alt_min) {continue;}
      if (o.tur == Tur::YATAY) {
        const double dz = r * std::sin(el);                    // vurulan nokta drone'a gore (yukari +)
        if (dz < -a.yatay_alt || yer_yuk + dz < a.alt_pay) {continue;}
        const bool konide = hiz > a.v_min && std::abs(sar(az - hareket)) < a.koni;
        const double esik = konide ? v_esik : a.taban;
        if (r < esik && (esik - r) / esik > en_kotu) {
          en_kotu = (esik - r) / esik;
          d.yatay = true;
          d.mesafe = r;
          d.esik = esik;
          d.yon = sar(az);
          d.yatay_nokta = h;
          d.yatay_yukseklik = yer_yuk + dz;
        }
      } else {
        const double yukseklik = yer_yuk + r * std::sin(el);     // vurulan noktanin zeminden yuksekligi
        const double dikey = -r * std::sin(el);                 // engelin drone'un ne kadar altinda oldugu
        if (yukseklik > a.alt_pay && dikey < a.alt_dur) {
          d.asagi = true;
          if (dikey < a.alt_yakin) {d.asagi_yakin = true;}
          d.alt_mesafe = std::min(d.alt_mesafe, r);
          d.alt_yukseklik = std::max(d.alt_yukseklik, yukseklik);
          if (dikey < d.alt_dikey) {
            d.alt_dikey = dikey;
            d.asagi_nokta = h;
          }
        }
      }
    }
  }
  return d;
}

// ---- insan icin rapor -------------------------------------------------------------------

// Bir yonun drone'a gore yeri (drone'un burnuna gore), kucuk harfle: "onunde", "sag onunde", "solunda" ...
inline std::string yerAdi(double yon_enu, double psi_enu)
{
  const double a = sar(yon_enu - psi_enu) * 180.0 / M_PI;      // + sol
  const double m = std::abs(a);
  if (m <= 22.5) {return "onunde";}
  if (m <= 67.5) {return a > 0 ? "sol onunde" : "sag onunde";}
  if (m <= 112.5) {return a > 0 ? "solunda" : "saginda";}
  if (m <= 157.5) {return a > 0 ? "sol arkasinda" : "sag arkasinda";}
  return "arkasinda";
}

inline std::string buyukBas(std::string s)
{
  if (!s.empty() && s[0] >= 'a' && s[0] <= 'z') {s[0] = static_cast<char>(s[0] - 'a' + 'A');}
  return s;
}

inline std::string jsonMetin(std::string s)
{
  for (auto & c : s) {
    if (c == '"' || c == '\\') {c = '\'';}
    if (c == '\n') {c = ' ';}
  }
  return "\"" + s + "\"";
}

inline std::string jsonNokta(const std::array<double, 3> & q)
{
  if (!std::isfinite(q[0]) || !std::isfinite(q[1]) || !std::isfinite(q[2])) {return "null";}   // konum bilinmiyor
  char b[96];
  std::snprintf(b, sizeof(b), "[%.2f, %.2f, %.2f]", q[0], q[1], q[2]);
  return b;
}

// Rapordaki tek bir neden: tur (alt | yan | ust | drone | egim), istege bagli nokta (ortak ENU), cumle
inline std::string ekNesne(const std::string & tur, const std::array<double, 3> * nokta, const std::string & cumle)
{
  std::string s = "{\"tur\": " + jsonMetin(tur);
  if (nokta && std::isfinite((*nokta)[0]) && std::isfinite((*nokta)[1]) && std::isfinite((*nokta)[2])) {
    s += ", \"nokta\": " + jsonNokta(*nokta);
  }
  return s + ", \"cumle\": " + jsonMetin(cumle) + "}";
}

// Engel durumunun nedenleri (engel listesi icin JSON nesneleri, virgulle)
inline std::string engelNesneleri(const Durum & d, const std::array<double, 3> & p, double psi_enu)
{
  std::string s;
  char b[320];
  auto ekle = [&s](const std::string & n) {s += (s.empty() ? "" : ", ") + n;};
  if (d.asagi) {
    const double dx = d.asagi_nokta[0] - p[0], dy = d.asagi_nokta[1] - p[1];
    const double yan = std::hypot(dx, dy);
    const std::string yer = !std::isfinite(yan) ? std::string("altinda") : yan < 1.0 ? std::string("tam altinda") :
      yerAdi(std::atan2(dy, dx), psi_enu) + " asagisinda (" + std::to_string(static_cast<int>(std::lround(yan))) +
      " m yanda)";
    std::snprintf(b, sizeof(b), "%s bir engel var (agac tepesi olabilir): drone'un %.1f m asagisinda, yerden %.1f m "
      "yuksekte.%s", buyukBas(yer).c_str(), d.alt_dikey, d.alt_yukseklik,
      d.asagi_yakin ? " Cok yakin (2 m'den az)." : "");
    ekle(ekNesne("alt", &d.asagi_nokta, b));
  }
  if (d.yatay) {
    std::snprintf(b, sizeof(b), "%s %.1f m'de bir engel var (yerden %.1f m yuksekte); bu hizda en az %.1f m "
      "uzak durmali.", buyukBas(yerAdi(d.yon, psi_enu)).c_str(), d.mesafe,
      std::isfinite(d.yatay_yukseklik) ? d.yatay_yukseklik : 0.0, d.esik);
    ekle(ekNesne("yan", &d.yatay_nokta, b));
  }
  if (d.yukari) {
    std::snprintf(b, sizeof(b), "Ustu de kapali: %.1f m yukarisinda bir engel var, yukselemiyor.", d.yukari_mesafe);
    ekle(ekNesne("ust", nullptr, b));
  }
  return s;
}

// /uav_<k>/engel mesaji. nedenler: engelNesneleri() + baska nedenler (ekNesne), virgulle.
// baslik bos ve neden yoksa "var": false.
inline std::string raporJson(
  double t, const std::string & kaynak, const std::array<double, 3> & p, double yer_yuk,
  const std::string & nedenler, const std::string & baslik, const std::string & yapilan,
  const std::string & devam)
{
  const bool var = !nedenler.empty() || !baslik.empty();
  char b[160];
  std::snprintf(b, sizeof(b), "{\"t\": %.2f, \"kaynak\": %s, \"var\": %s, \"drone\": %s, \"zemin\": %.1f", t,
    jsonMetin(kaynak).c_str(), var ? "true" : "false", jsonNokta(p).c_str(), yer_yuk);
  std::string s = b;
  if (var) {
    s += ", \"baslik\": " + jsonMetin(baslik) + ", \"engeller\": [" + nedenler + "], \"yapilan\": " +
      jsonMetin(yapilan) + ", \"devam\": " + jsonMetin(devam);
  }
  return s + "}";
}

}  // namespace move_drone::engel
