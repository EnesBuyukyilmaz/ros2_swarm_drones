#include <algorithm>
#include <QColor>
#include "ugv_formasyon_panel/ugv_formasyon_panel.hpp"

#include <QDoubleSpinBox>
#include <QHBoxLayout>
#include <QHeaderView>
#include <QVBoxLayout>

#include <cmath>
#include <sstream>

#include "pluginlib/class_list_macros.hpp"
#include "rviz_common/config.hpp"
#include "rviz_common/display_context.hpp"
#include "rviz_common/ros_integration/ros_node_abstraction_iface.hpp"

namespace ugv_formasyon_panel
{

namespace
{
constexpr int kAracSutun = 0, kXSutun = 1, kYSutun = 2, kAldigiSutun = 3, kKonumSutun = 4;
constexpr double kOdomTaze = 2.0;                          // [s]

// tablodaki spinbox'lar 2 ondalikli: karsilastirma da ayni cozunurlukte
double yuvarla(double v)
{
  return std::round(v * 100.0) / 100.0;
}

QString yer(double x, double y)
{
  return QString("%1, %2").arg(x, 0, 'f', 2).arg(y, 0, 'f', 2);
}

std::vector<std::string> bol(const std::string & s)
{
  std::vector<std::string> out;
  std::stringstream ss(s);
  std::string t;
  while (std::getline(ss, t, ',')) {
    t.erase(0, t.find_first_not_of(" /"));
    t.erase(t.find_last_not_of(' ') + 1);
    if (!t.empty()) {out.push_back(t);}
  }
  return out;
}
}  // namespace

UgvFormasyonPanel::UgvFormasyonPanel(QWidget * parent)
: rviz_common::Panel(parent)
{
  auto * kok = new QVBoxLayout(this);
  baslik_ = new QLabel;
  kok->addWidget(baslik_);

  auto * satir = new QHBoxLayout;
  satir->addWidget(new QLabel("Hazir sekil:"));
  sekil_ = new QComboBox;
  sekil_->addItem("(sec)");
  for (const auto & ad : sekilAdlari()) {sekil_->addItem(QString::fromStdString(ad));}
  sekil_->setToolTip("Secilen sekil tabloyu doldurur; uygulamak icin 'Uygula'.\n"
    "Ters V (onde): takipciler liderin onunde, liderin yolunu bilmeden gider.");
  satir->addWidget(sekil_, 1);
  kok->addLayout(satir);

  tablo_ = new QTableWidget(0, 5);
  tablo_->setHorizontalHeaderLabels({"Arac", "Ileri x [m]", "Sol y [m]", "Aldigi yer", "Simdi (x, y)"});
  tablo_->verticalHeader()->setVisible(false);
  tablo_->horizontalHeader()->setSectionResizeMode(QHeaderView::Stretch);
  tablo_->setToolTip("Yerler liderin govde frame'inde: x ileri (eksi: arkada), y sol (eksi: sag).\n"
    "'Aldigi yer': aracin gercekten gittigi yer (otomatik atamada farkli satirinki olabilir).\n"
    "'Simdi': aracin lidere gore su anki yeri.");
  kok->addWidget(tablo_);
  arac_ = new QTableWidget(0, 8);
  arac_->setHorizontalHeaderLabels({"UGV", "Roll", "Pitch", "Yaw", "Egim", "Hiz", "Ivme (ileri)", "Ivme (yatay)"});
  arac_->horizontalHeader()->setSectionResizeMode(QHeaderView::Stretch);
  arac_->verticalHeader()->setVisible(false);
  arac_->setEditTriggers(QAbstractItemView::NoEditTriggers);
  arac_->setToolTip("Roll/pitch/yaw, toplam egim (govde z ekseninin dikeyle acisi) ve ivme IMU'dan (yercekimi cikarilmis), hiz EKF odometrisinden");
  arac_->setMinimumHeight(110);                        // panel kucukken tablo ezilip kaybolmasin
  arac_->setMaximumHeight(130);
  kok->addWidget(new QLabel("<b>Arac durumu</b> (IMU: roll/pitch/yaw/egim derece, egim > 10 derece kirmizi, ivme m/s^2; hiz m/s)"));
  kok->addWidget(arac_);

  ata_ = new QCheckBox("En kisa yer degistirmeye sahip olacak sekilde formasyona gecsin");
  ata_->setToolTip("Acik: tablodaki yerler bir kume olarak gider; araclar toplam yer degistirmesi en kisa\n"
    "olacak sekilde yerleri aralarinda paylasir (birbirinin onunden gecmezler). 'Aldigi yer' bu yuzden\n"
    "baska bir satirinki olabilir. Kapali: her arac kendi satirindaki yere gider.");
  ata_->setChecked(true);
  kok->addWidget(ata_);

  auto * dugmeler = new QHBoxLayout;
  uygula_ = new QPushButton("Formasyonu degistir");
  uygula_->setToolTip("Tablodaki formasyonu araclara gonderir; araclar yeni yerlerine gider.\n"
    "Tabloda degisiklik yokken pasif.");
  geri_ = new QPushButton("Tablodaki degisiklikleri geri al");
  geri_->setToolTip("Tabloyu mevcut formasyona geri dondurur. Tabloda degisiklik yokken pasif.");
  dugmeler->addWidget(uygula_);
  dugmeler->addWidget(geri_);
  kok->addLayout(dugmeler);

  durum_ = new QLabel;
  durum_->setWordWrap(true);
  kok->addWidget(durum_);
  aktif_ = new QLabel("Mevcut formasyonda araclarin olmasi gereken yerler: (bilgi bekleniyor)");
  aktif_->setWordWrap(true);
  kok->addWidget(aktif_);
  kok->addStretch(1);

  connect(sekil_, QOverload<int>::of(&QComboBox::activated), this, &UgvFormasyonPanel::onSekilSec);
  connect(uygula_, &QPushButton::clicked, this, &UgvFormasyonPanel::onUygula);
  connect(geri_, &QPushButton::clicked, this, &UgvFormasyonPanel::onAktifiGeriYukle);
  connect(ata_, &QCheckBox::toggled, this, [this](bool) {bilgi_.clear(); kontrolEt(); dugmeleriGuncelle();});

  kurTablo();
  const auto ilk = hazirSekil("V (arkada)", takipciler_.size());
  tabloyaYaz(ilk);
  tabanAyarla(ilk, ata_->isChecked());

  zamanlayici_ = new QTimer(this);
  connect(zamanlayici_, &QTimer::timeout, this, &UgvFormasyonPanel::onZamanlayici);
  zamanlayici_->start(500);
}

void UgvFormasyonPanel::onInitialize()
{
  node_ = getDisplayContext()->getRosNodeAbstraction().lock()->get_raw_node();
  kurRos();
}

void UgvFormasyonPanel::kurTablo()
{
  baslik_->setText(QString("<b>UGV formasyonu</b> &mdash; lider %1, %2 takipci; yerler liderin govde "
    "frame'inde (x ileri, y sol)").arg(QString::fromStdString(lider_)).arg(takipciler_.size()));
  tablo_yaziliyor_ = true;
  tablo_->setRowCount(static_cast<int>(takipciler_.size()));
  for (int r = 0; r < static_cast<int>(takipciler_.size()); ++r) {
    auto * ad = new QTableWidgetItem(QString::fromStdString(takipciler_[r]));
    ad->setFlags(ad->flags() & ~Qt::ItemIsEditable);
    tablo_->setItem(r, kAracSutun, ad);
    for (int c : {kXSutun, kYSutun}) {
      auto * sb = new QDoubleSpinBox;
      sb->setRange(-15.0, 15.0);
      sb->setSingleStep(0.25);
      sb->setDecimals(2);
      connect(sb, QOverload<double>::of(&QDoubleSpinBox::valueChanged), this, &UgvFormasyonPanel::onTabloDegisti);
      tablo_->setCellWidget(r, c, sb);
    }
    for (int c : {kAldigiSutun, kKonumSutun}) {
      auto * it = new QTableWidgetItem("-");
      it->setFlags(it->flags() & ~Qt::ItemIsEditable);
      tablo_->setItem(r, c, it);
    }
  }
  tablo_yaziliyor_ = false;
}

void UgvFormasyonPanel::kurRos()
{
  if (!node_) {return;}
  const auto latched = rclcpp::QoS(1).transient_local().reliable();
  pub_ = node_->create_publisher<swarm_interfaces::msg::UgvFormation>(topic_, latched);
  aktif_sub_ = node_->create_subscription<swarm_interfaces::msg::UgvFormation>(
    topic_, latched, [this](const swarm_interfaces::msg::UgvFormation::SharedPtr m) {
      std::lock_guard<std::mutex> l(mtx_);
      aktif_msg_ = *m;
      aktif_var_ = true;
      aktif_yeni_ = true;
    });
  odom_subs_.clear();
  slot_subs_.clear();
  std::vector<std::string> hepsi{lider_};
  hepsi.insert(hepsi.end(), takipciler_.begin(), takipciler_.end());
  for (const auto & ad : hepsi) {
    odom_subs_.push_back(node_->create_subscription<nav_msgs::msg::Odometry>(
        "/" + ad + "/odometry/global", 10, [this, ad](const nav_msgs::msg::Odometry::SharedPtr m) {
          const auto & q = m->pose.pose.orientation;
          Poz p;
          p.x = m->pose.pose.position.x;
          p.y = m->pose.pose.position.y;
          p.th = std::atan2(2.0 * (q.w * q.z + q.x * q.y), 1.0 - 2.0 * (q.y * q.y + q.z * q.z));
          p.v = std::hypot(m->twist.twist.linear.x, m->twist.twist.linear.y);
          p.t = steady_.now();
          p.var = true;
          std::lock_guard<std::mutex> l(mtx_);
          poz_[ad] = p;
        }));
  }
  imu_subs_.clear();
  for (const auto & ad : hepsi) {
    imu_subs_.push_back(node_->create_subscription<sensor_msgs::msg::Imu>(
        "/" + ad + "/sensors/imu_0/data", rclcpp::SensorDataQoS(), [this, ad](const sensor_msgs::msg::Imu::SharedPtr m) {
          const auto & q = m->orientation;
          if (q.w == 0.0 && q.x == 0.0 && q.y == 0.0 && q.z == 0.0) {return;}
          const double roll = std::atan2(2.0 * (q.w * q.x + q.y * q.z), 1.0 - 2.0 * (q.x * q.x + q.y * q.y));
          const double pitch = std::asin(std::clamp(2.0 * (q.w * q.y - q.z * q.x), -1.0, 1.0));
          const double yaw = std::atan2(2.0 * (q.w * q.z + q.x * q.y), 1.0 - 2.0 * (q.y * q.y + q.z * q.z));
          const double egim = std::acos(std::clamp(1.0 - 2.0 * (q.x * q.x + q.y * q.y), -1.0, 1.0));
          // govde ivmesi -> dunya (R q), yercekimi cikar; ileri: govde x'inin yataydaki yonunde
          const double ax = m->linear_acceleration.x, ay = m->linear_acceleration.y, az = m->linear_acceleration.z;
          const double r00 = 1 - 2 * (q.y * q.y + q.z * q.z), r01 = 2 * (q.x * q.y - q.w * q.z), r02 = 2 * (q.x * q.z + q.w * q.y);
          const double r10 = 2 * (q.x * q.y + q.w * q.z), r11 = 1 - 2 * (q.x * q.x + q.z * q.z), r12 = 2 * (q.y * q.z - q.w * q.x);
          const double wx = r00 * ax + r01 * ay + r02 * az, wy = r10 * ax + r11 * ay + r12 * az;
          const double hn = std::hypot(r00, r10);
          const double a_ileri = hn > 1e-6 ? (wx * r00 + wy * r10) / hn : 0.0;
          std::lock_guard<std::mutex> l(mtx_);
          auto & u = imu_[ad];
          const double k = u.var ? 0.1 : 1.0;          // yumusatma (IMU gurultulu)
          u.roll = roll * 180.0 / M_PI;
          u.pitch = pitch * 180.0 / M_PI;
          u.yaw = yaw * 180.0 / M_PI;
          u.egim = egim * 180.0 / M_PI;
          u.a_ileri += k * (a_ileri - u.a_ileri);
          u.a_yatay += k * (std::hypot(wx, wy) - u.a_yatay);
          u.t = steady_.now();
          u.var = true;
        }));
  }
  for (const auto & ad : takipciler_) {
    slot_subs_.push_back(node_->create_subscription<geometry_msgs::msg::PointStamped>(
        "/" + ad + "/formasyon_slotu", latched, [this, ad](const geometry_msgs::msg::PointStamped::SharedPtr m) {
          std::lock_guard<std::mutex> l(mtx_);
          secilen_[ad] = Slot{m->point.x, m->point.y};
        }));
  }
}

std::vector<Slot> UgvFormasyonPanel::tablodanSlotlar() const
{
  std::vector<Slot> s;
  for (int r = 0; r < tablo_->rowCount(); ++r) {
    const auto * x = qobject_cast<QDoubleSpinBox *>(tablo_->cellWidget(r, kXSutun));
    const auto * y = qobject_cast<QDoubleSpinBox *>(tablo_->cellWidget(r, kYSutun));
    s.push_back({x ? x->value() : 0.0, y ? y->value() : 0.0});
  }
  return s;
}

void UgvFormasyonPanel::tabloyaYaz(const std::vector<Slot> & slotlar)
{
  tablo_yaziliyor_ = true;
  for (int r = 0; r < tablo_->rowCount() && r < static_cast<int>(slotlar.size()); ++r) {
    if (auto * x = qobject_cast<QDoubleSpinBox *>(tablo_->cellWidget(r, kXSutun))) {x->setValue(slotlar[r].x);}
    if (auto * y = qobject_cast<QDoubleSpinBox *>(tablo_->cellWidget(r, kYSutun))) {y->setValue(slotlar[r].y);}
  }
  tablo_yaziliyor_ = false;
  kontrolEt();
  dugmeleriGuncelle();
}

bool UgvFormasyonPanel::simdikiYerler(std::vector<Slot> & out) const
{
  std::lock_guard<std::mutex> l(mtx_);
  out.clear();
  const auto now = steady_.now();
  const auto L = poz_.find(lider_);
  if (L == poz_.end() || !L->second.var || (now - L->second.t).seconds() > kOdomTaze) {return false;}
  const double c = std::cos(L->second.th), s = std::sin(L->second.th);
  bool hepsi = true;
  for (const auto & ad : takipciler_) {
    const auto P = poz_.find(ad);
    if (P == poz_.end() || !P->second.var || (now - P->second.t).seconds() > kOdomTaze) {
      out.push_back({std::nan(""), std::nan("")});
      hepsi = false;
      continue;
    }
    const double dx = P->second.x - L->second.x, dy = P->second.y - L->second.y;
    out.push_back({c * dx + s * dy, -s * dx + c * dy});
  }
  return hepsi;
}

void UgvFormasyonPanel::kontrolEt()
{
  // Carpisma kontrolu: sorun varsa uyari, yoksa yalnizca son islemin sonucu (bos olabilir)
  const auto s = tablodanSlotlar();
  const auto c = enYakinCift(s);
  auto ad = [this](int i) {return i < 0 ? lider_ + " (lider)" : takipciler_[i];};
  const QString cift = QString::fromStdString(ad(c.i) + " - " + ad(c.j));
  sikisik_ = s.empty() || c.mesafe < kRed;
  if (s.empty()) {
    durum_->setText("Takipci yok.");
  } else if (c.mesafe < kRed) {
    durum_->setText(QString("<span style='color:#d33'><b>Cok sikisik:</b> %1 arasi %2 m (en az %3 m). "
      "Pad'ler 1 m; araclar surekli birbirini iter, uygulanmaz.</span>")
      .arg(cift).arg(c.mesafe, 0, 'f', 2).arg(kRed, 0, 'f', 2));
  } else if (c.mesafe < kUyari) {
    durum_->setText(QString("<span style='color:#c80'>Sinira yakin: %1 arasi %2 m (rahat: %3 m). "
      "Uygulanabilir; carpisma onleyici sik devreye girer.</span>")
      .arg(cift).arg(c.mesafe, 0, 'f', 2).arg(kUyari, 0, 'f', 2));
  } else {
    durum_->setText(bilgi_);
  }
}

void UgvFormasyonPanel::tabanAyarla(const std::vector<Slot> & slotlar, bool ata)
{
  taban_.clear();
  for (const auto & k : slotlar) {taban_.push_back({yuvarla(k.x), yuvarla(k.y)});}
  taban_ata_ = ata;
  dugmeleriGuncelle();
}

bool UgvFormasyonPanel::degisiklikVar() const
{
  const auto s = tablodanSlotlar();
  if (s.size() != taban_.size()) {return true;}
  for (size_t i = 0; i < s.size(); ++i) {
    if (std::abs(yuvarla(s[i].x) - taban_[i].x) > 1e-6 || std::abs(yuvarla(s[i].y) - taban_[i].y) > 1e-6) {
      return true;
    }
  }
  return ata_->isChecked() != taban_ata_;
}

void UgvFormasyonPanel::dugmeleriGuncelle()
{
  if (!uygula_ || !geri_ || !ata_) {return;}
  const bool fark = degisiklikVar();
  uygula_->setEnabled(fark && !sikisik_);
  geri_->setEnabled(fark);
}

void UgvFormasyonPanel::onSekilSec(int index)
{
  if (index <= 0) {return;}
  bilgi_.clear();
  tabloyaYaz(hazirSekil(sekil_->itemText(index).toStdString(), takipciler_.size()));
}

void UgvFormasyonPanel::onTabloDegisti()
{
  if (tablo_yaziliyor_) {return;}
  bilgi_.clear();
  sekil_->setCurrentIndex(0);
  kontrolEt();
  dugmeleriGuncelle();
}

void UgvFormasyonPanel::onUygula()
{
  if (!pub_) {
    durum_->setText("ROS baglantisi yok (panel henuz baslamadi).");
    return;
  }
  swarm_interfaces::msg::UgvFormation m;
  m.header.stamp = node_->now();
  m.header.frame_id = lider_;
  m.leader = lider_;
  const auto s = tablodanSlotlar();
  for (size_t i = 0; i < takipciler_.size() && i < s.size(); ++i) {
    m.names.push_back(takipciler_[i]);
    m.x.push_back(s[i].x);
    m.y.push_back(s[i].y);
  }
  m.auto_assign = ata_->isChecked();
  pub_->publish(m);
  tabanAyarla(s, m.auto_assign);                         // artik mevcut formasyon bu
  bilgi_ = QString("<span style='color:#2a2'><b>Formasyon degistirildi</b>: araclar yeni yerlerine "
    "gidiyor (%1).</span>").arg(m.auto_assign ? "en kisa yer degistirme" : "her arac kendi satirina");
  kontrolEt();
}

void UgvFormasyonPanel::onAktifiGeriYukle()
{
  // 'Tablodaki degisiklikleri geri al'
  bilgi_.clear();
  tabloyuTabanaGetir();
}

void UgvFormasyonPanel::tabloyuTabanaGetir()
{
  ata_->blockSignals(true);
  ata_->setChecked(taban_ata_);
  ata_->blockSignals(false);
  tabloyaYaz(taban_);
}

void UgvFormasyonPanel::onZamanlayici()
{
  std::vector<Slot> simdi;
  simdikiYerler(simdi);
  std::map<std::string, Slot> secilen;
  bool yeni = false;
  swarm_interfaces::msg::UgvFormation a;
  {
    std::lock_guard<std::mutex> l(mtx_);
    secilen = secilen_;
    yeni = aktif_yeni_;
    aktif_yeni_ = false;
    a = aktif_msg_;
  }
  for (int r = 0; r < tablo_->rowCount() && r < static_cast<int>(takipciler_.size()); ++r) {
    const auto it = secilen.find(takipciler_[r]);
    tablo_->item(r, kAldigiSutun)->setText(it == secilen.end() ? "-" : yer(it->second.x, it->second.y));
    const bool var = r < static_cast<int>(simdi.size()) && !std::isnan(simdi[r].x);
    tablo_->item(r, kKonumSutun)->setText(var ? yer(simdi[r].x, simdi[r].y) : "odometri yok");
  }

  // Mevcut formasyon degisti mi: yeni /ugv_suru/formasyon mesaji, ya da (hic mesaj yokken)
  // araclarin bildirdigi baslangic yerleri. Tabloda degisiklik yoksa tablo da yeniye gecer.
  std::vector<Slot> yeniTaban;
  bool yeniAta = taban_ata_, guncelle = false;
  if (yeni) {
    yeniTaban.assign(takipciler_.size(), Slot{});
    for (size_t r = 0; r < takipciler_.size(); ++r) {
      for (size_t i = 0; i < a.names.size() && i < a.x.size() && i < a.y.size(); ++i) {
        if (a.names[i] == takipciler_[r]) {yeniTaban[r] = {a.x[i], a.y[i]};}
      }
    }
    yeniAta = a.auto_assign;
    guncelle = true;
  } else if (!aktif_var_ && !taban_araclardan_) {
    bool hepsi = !takipciler_.empty();
    for (const auto & t : takipciler_) {
      const auto it = secilen.find(t);
      if (it == secilen.end()) {hepsi = false; break;}
      yeniTaban.push_back(it->second);
    }
    if (hepsi) {
      taban_araclardan_ = true;
      guncelle = true;
    }
  }
  if (guncelle) {
    const bool duzenleniyor = degisiklikVar();
    tabanAyarla(yeniTaban, yeniAta);
    if (!duzenleniyor && degisiklikVar()) {tabloyuTabanaGetir();}
  }

  // Arac durumu: her UGV'nin IMU acilari / egimi, hizi (EKF odometrisi) ve ivmesi (IMU)
  {
    std::map<std::string, Imu> imu;
    std::map<std::string, Poz> poz;
    {
      std::lock_guard<std::mutex> l(mtx_);
      imu = imu_;
      poz = poz_;
    }
    std::vector<std::string> hepsi{lider_};
    hepsi.insert(hepsi.end(), takipciler_.begin(), takipciler_.end());
    arac_->setRowCount(static_cast<int>(hepsi.size()));
    const auto simdi_t = steady_.now();
    for (int r = 0; r < static_cast<int>(hepsi.size()); ++r) {
      const auto & ad = hepsi[r];
      const auto iu = imu.find(ad);
      const auto po = poz.find(ad);
      const bool iv = iu != imu.end() && iu->second.var && (simdi_t - iu->second.t).seconds() < 2.0;
      const bool pv = po != poz.end() && po->second.var && (simdi_t - po->second.t).seconds() < 2.0;
      auto sayi = [](bool v, double x, int b) {return v ? QString::number(x, 'f', b) : QString("-");};
      const QStringList h{QString::fromStdString(ad) + (r == 0 ? " (lider)" : ""),
        sayi(iv, iv ? iu->second.roll : 0.0, 1), sayi(iv, iv ? iu->second.pitch : 0.0, 1),
        sayi(iv, iv ? iu->second.yaw : 0.0, 1), sayi(iv, iv ? iu->second.egim : 0.0, 1),
        sayi(pv, pv ? po->second.v : 0.0, 2), sayi(iv, iv ? iu->second.a_ileri : 0.0, 2),
        sayi(iv, iv ? iu->second.a_yatay : 0.0, 2)};
      for (int c = 0; c < 8; ++c) {
        auto * it = arac_->item(r, c);
        if (!it) {
          it = new QTableWidgetItem;
          arac_->setItem(r, c, it);
        }
        it->setText(h[c]);
        it->setBackground(iv && iu->second.egim > 10.0 ? QColor(250, 210, 200) : QColor(Qt::transparent));
      }
    }
  }

  // Alt satir: araclarin mevcut formasyonda bulunmasi gereken yerler (her aracin bildirdigi slot)
  QStringList p;
  for (const auto & t : takipciler_) {
    const auto it = secilen.find(t);
    p << QString("%1 (%2)").arg(QString::fromStdString(t))
      .arg(it == secilen.end() ? QString("-") : yer(it->second.x, it->second.y));
  }
  aktif_->setText(QString("Mevcut formasyonda araclarin olmasi gereken yerler: %1")
    .arg(secilen.empty() ? QString("(bilgi bekleniyor)") : p.join(", ")));
}

void UgvFormasyonPanel::save(rviz_common::Config config) const
{
  rviz_common::Panel::save(config);
  std::string t;
  for (size_t i = 0; i < takipciler_.size(); ++i) {t += (i ? "," : "") + takipciler_[i];}
  config.mapSetValue("Lider", QString::fromStdString(lider_));
  config.mapSetValue("Takipciler", QString::fromStdString(t));
  config.mapSetValue("Topic", QString::fromStdString(topic_));
  config.mapSetValue("OtomatikAta", ata_->isChecked());
  const auto s = tablodanSlotlar();
  for (size_t i = 0; i < s.size(); ++i) {
    config.mapSetValue(QString("X%1").arg(i), s[i].x);
    config.mapSetValue(QString("Y%1").arg(i), s[i].y);
  }
}

void UgvFormasyonPanel::load(const rviz_common::Config & config)
{
  rviz_common::Panel::load(config);
  QString q;
  bool degisti = false;
  if (config.mapGetString("Lider", &q) && !q.isEmpty()) {lider_ = q.toStdString(); degisti = true;}
  if (config.mapGetString("Takipciler", &q)) {
    const auto t = bol(q.toStdString());
    if (!t.empty()) {takipciler_ = t; degisti = true;}
  }
  if (config.mapGetString("Topic", &q) && !q.isEmpty()) {topic_ = q.toStdString(); degisti = true;}
  if (degisti) {kurTablo();}
  std::vector<Slot> s = hazirSekil("V (arkada)", takipciler_.size());
  for (size_t i = 0; i < s.size(); ++i) {
    float x = 0.0f, y = 0.0f;
    if (config.mapGetFloat(QString("X%1").arg(i), &x) && config.mapGetFloat(QString("Y%1").arg(i), &y)) {
      s[i] = {x, y};
    }
  }
  tabloyaYaz(s);
  bool ata = true;
  if (config.mapGetBool("OtomatikAta", &ata)) {
    ata_->blockSignals(true);
    ata_->setChecked(ata);
    ata_->blockSignals(false);
  }
  tabanAyarla(s, ata_->isChecked());
  if (degisti && node_) {kurRos();}
}

}  // namespace ugv_formasyon_panel

PLUGINLIB_EXPORT_CLASS(ugv_formasyon_panel::UgvFormasyonPanel, rviz_common::Panel)
