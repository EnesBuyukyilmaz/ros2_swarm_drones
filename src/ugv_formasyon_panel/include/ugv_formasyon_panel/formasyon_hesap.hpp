// UGV formasyon panelinin hesap mantigi (Qt'siz): hazir sekiller, carpisma kontrolu, en kisa yol atamasi.
#pragma once

#include <algorithm>
#include <cmath>
#include <limits>
#include <numeric>
#include <string>
#include <vector>

namespace ugv_formasyon_panel
{

// Takipcinin lidere gore yeri, liderin govde frame'inde: x ileri (eksi: arkada), y sol (eksi: sag) [m]
struct Slot
{
  double x{0.0}, y{0.0};
};

// ugv_formation_agent'in carpisma onleyicisiyle ayni arac modeli: her arac govdesinin yonunde
// +-0.25 m'deki iki daireyle (r 0.56 m, 1 m'lik pad'i kaplar) temsil edilir; daireler arasi en az
// 2 x 0.56 + 0.25 = 1.37 m. Formasyonda araclar ayni yone bakar.
constexpr double kDaireOfset = 0.25;
constexpr double kGuvenli = 1.37;
constexpr double kRed = kGuvenli + 0.10;     // bunun altinda formasyon uygulanmaz (araclar surekli itisir)
constexpr double kUyari = kGuvenli + 0.40;   // bunun altinda uyari: carpisma onleyici sik devreye girer

// Ayni yone bakan iki aracin daireleri arasindaki en kisa mesafe
inline double daireMesafe(const Slot & a, const Slot & b)
{
  double best = std::numeric_limits<double>::infinity();
  for (int i : {-1, 1}) {
    for (int j : {-1, 1}) {
      best = std::min(best, std::hypot(a.x + i * kDaireOfset - (b.x + j * kDaireOfset), a.y - b.y));
    }
  }
  return best;
}

// En yakin arac cifti (lider dahil: indeks -1 = lider, (0, 0))
struct Cift
{
  double mesafe{std::numeric_limits<double>::infinity()};
  int i{-1}, j{-1};
};

inline Cift enYakinCift(const std::vector<Slot> & s)
{
  Cift c;
  for (int i = -1; i < static_cast<int>(s.size()); ++i) {
    for (int j = i + 1; j < static_cast<int>(s.size()); ++j) {
      const Slot a = i < 0 ? Slot{} : s[i];
      const double d = daireMesafe(a, s[j]);
      if (d < c.mesafe) {
        c = Cift{d, i, j};
      }
    }
  }
  return c;
}

inline const std::vector<std::string> & sekilAdlari()
{
  static const std::vector<std::string> adlar{
    "V (arkada)", "Sutun", "Genis V", "Yan yana", "Kademe (sag arka)", "Ters V (onde)"};
  return adlar;
}

// n takipci icin hazir sekil. Sira: 1. takipci sol / onde, 2. sag, 3. ikinci sira sol ...
inline std::vector<Slot> hazirSekil(const std::string & ad, size_t n)
{
  std::vector<Slot> s;
  for (size_t k = 0; k < n; ++k) {
    const double sira = static_cast<double>(k / 2 + 1);       // 1, 1, 2, 2, ...
    const double yan = (k % 2 == 0) ? 1.0 : -1.0;              // sol, sag
    const double kk = static_cast<double>(k + 1);
    if (ad == "Sutun") {
      s.push_back({-2.5 * kk, 0.0});
    } else if (ad == "Genis V") {
      s.push_back({-3.0 * sira, 2.0 * sira * yan});
    } else if (ad == "Yan yana") {
      s.push_back({0.0, 2.0 * sira * yan});
    } else if (ad == "Kademe (sag arka)") {
      s.push_back({-2.0 * kk, -1.5 * kk});
    } else if (ad == "Ters V (onde)") {
      s.push_back({2.5 * sira, 1.0 * sira * yan});
    } else {                                                   // V (arkada)
      s.push_back({-2.0 * sira, 1.0 * sira * yan});
    }
  }
  return s;
}

// En kisa yol atamasi: atama[i] = i. aracin alacagi slotun indeksi; toplam kare yer degistirme en
// kucuk (bu tur atamada araclarin duz yollari birbirini kesmez). Arac sayisi kucuk: tum permutasyonlar.
inline std::vector<int> ata(const std::vector<Slot> & simdiki, const std::vector<Slot> & slotlar)
{
  const size_t n = std::min(simdiki.size(), slotlar.size());
  std::vector<int> p(n), best(n);
  std::iota(p.begin(), p.end(), 0);
  best = p;
  double best_cost = std::numeric_limits<double>::infinity();
  do {
    double cost = 0.0;
    for (size_t i = 0; i < n; ++i) {
      const double dx = simdiki[i].x - slotlar[p[i]].x, dy = simdiki[i].y - slotlar[p[i]].y;
      cost += dx * dx + dy * dy;
    }
    if (cost < best_cost - 1e-9) {
      best_cost = cost;
      best = p;
    }
  } while (std::next_permutation(p.begin(), p.end()));
  return best;
}

}  // namespace ugv_formasyon_panel
