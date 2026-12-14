// formasyon_hesap.hpp denemesi: ./formasyon_hesap_deneme  (hata varsa cikis kodu 1)
#include <cstdio>

#include "ugv_formasyon_panel/formasyon_hesap.hpp"

using ugv_formasyon_panel::Slot;

static int hata = 0;
static void bekle(bool kosul, const char * ne)
{
  std::printf("%s %s\n", kosul ? "[tamam]" : "[HATA] ", ne);
  if (!kosul) {++hata;}
}

int main()
{
  namespace f = ugv_formasyon_panel;
  // V (-2, +-1): lider-takipci ve takipci-takipci daireleri 1.37 m'nin ustunde
  const auto v = f::hazirSekil("V (arkada)", 2);
  bekle(v.size() == 2 && v[0].x == -2.0 && v[0].y == 1.0 && v[1].y == -1.0, "V sekli (-2, +1), (-2, -1)");
  const auto c = f::enYakinCift(v);
  std::printf("   V en yakin cift %d-%d: %.2f m\n", c.i, c.j, c.mesafe);
  bekle(c.mesafe >= f::kRed, "V uygulanabilir");
  // cok sikisik: takipci liderin 1 m arkasinda
  const auto sik = std::vector<Slot>{{-1.0, 0.0}, {-2.0, -2.0}};
  const auto cs = f::enYakinCift(sik);
  std::printf("   sikisik en yakin cift %d-%d: %.2f m\n", cs.i, cs.j, cs.mesafe);
  bekle(cs.mesafe < f::kRed && cs.i == -1 && cs.j == 0, "liderin 1 m arkasi reddedilir");
  for (const auto & ad : f::sekilAdlari()) {
    const auto s = f::hazirSekil(ad, 4);
    const auto e = f::enYakinCift(s);
    std::printf("   %-18s 4 takipci, en yakin daireler %.2f m\n", ad.c_str(), e.mesafe);
    bekle(e.mesafe >= f::kRed, ("hazir sekil uygulanabilir: " + ad).c_str());
  }
  // atama: sol/sag takas istenirse araclar yer degistirmez, en yakin slotu alir
  const std::vector<Slot> simdi{{-2.0, 1.0}, {-2.0, -1.0}};
  const std::vector<Slot> hedef{{-2.0, -1.0}, {-2.0, 1.0}};
  const auto a = f::ata(simdi, hedef);
  bekle(a[0] == 1 && a[1] == 0, "takas yerine herkes kendi tarafindaki slota");
  // sutun: soldaki arac one (-2.5), sagdaki arkaya (-5) degil; hangisi yakinsa
  const std::vector<Slot> simdi2{{-2.0, 1.0}, {-4.5, -1.0}};
  const auto a2 = f::ata(simdi2, f::hazirSekil("Sutun", 2));
  bekle(a2[0] == 0 && a2[1] == 1, "sutun: one yakin olan one");
  return hata ? 1 : 0;
}
