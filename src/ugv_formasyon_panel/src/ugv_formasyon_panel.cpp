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

  ata_ = new QCheckBox("Otomatik ata (en kisa yol: araclar birbirinin onunden gecmez)");
  ata_->setChecked(true);
  kok->addWidget(ata_);

  auto * dugmeler = new QHBoxLayout;
  uygula_ = new QPushButton("Uygula");
  geri_ = new QPushButton("Aktif formasyonu yukle");
  geri_->setToolTip("Tabloyu yururlukteki formasyona geri dondurur (kaydedilmemis degisiklikler gider).");
  dugmeler->addWidget(uygula_);
  dugmeler->addWidget(geri_);
  kok->addLayout(dugmeler);

  durum_ = new QLabel;
  durum_->setWordWrap(true);
  kok->addWidget(durum_);
  aktif_ = new QLabel("Yururlukte: (henuz formasyon mesaji yok; araclar baslangic ayarinda)");
  aktif_->setWordWrap(true);
  kok->addWidget(aktif_);
  kok->addStretch(1);

  connect(sekil_, QOverload<int>::of(&QComboBox::activated), this, &UgvFormasyonPanel::onSekilSec);
  connect(uygula_, &QPushButton::clicked, this, &UgvFormasyonPanel::onUygula);
  connect(geri_, &QPushButton::clicked, this, &UgvFormasyonPanel::onAktifiGeriYukle);
  connect(ata_, &QCheckBox::toggled, this, [this](bool) {kullanici_duzenledi_ = true;});

  kurTablo();
  tabloyaYaz(hazirSekil("V (arkada)", takipciler_.size()));
  kontrolEt();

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
          p.t = steady_.now();
          p.var = true;
          std::lock_guard<std::mutex> l(mtx_);
          poz_[ad] = p;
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
  const auto s = tablodanSlotlar();
  const auto c = enYakinCift(s);
  auto ad = [this](int i) {return i < 0 ? lider_ + " (lider)" : takipciler_[i];};
  const QString cift = QString::fromStdString(ad(c.i) + " - " + ad(c.j));
  if (s.empty()) {
    durum_->setText("Takipci yok.");
    uygula_->setEnabled(false);
  } else if (c.mesafe < kRed) {
    durum_->setText(QString("<span style='color:#d33'><b>Cok sikisik:</b> %1 arasi %2 m (en az %3 m). "
      "Pad'ler 1 m; araclar surekli birbirini iter, uygulanmaz.</span>")
      .arg(cift).arg(c.mesafe, 0, 'f', 2).arg(kRed, 0, 'f', 2));
    uygula_->setEnabled(false);
  } else if (c.mesafe < kUyari) {
    durum_->setText(QString("<span style='color:#c80'>Sinira yakin: %1 arasi %2 m (rahat: %3 m). "
      "Uygulanabilir; carpisma onleyici sik devreye girer.</span>")
      .arg(cift).arg(c.mesafe, 0, 'f', 2).arg(kUyari, 0, 'f', 2));
    uygula_->setEnabled(true);
  } else {
    durum_->setText(QString("<span style='color:#2a2'>Uygun: en yakin %1 arasi %2 m.</span>")
      .arg(cift).arg(c.mesafe, 0, 'f', 2));
    uygula_->setEnabled(true);
  }
}

void UgvFormasyonPanel::onSekilSec(int index)
{
  if (index <= 0) {return;}
  kullanici_duzenledi_ = true;
  tabloyaYaz(hazirSekil(sekil_->itemText(index).toStdString(), takipciler_.size()));
}

void UgvFormasyonPanel::onTabloDegisti()
{
  if (tablo_yaziliyor_) {return;}
  kullanici_duzenledi_ = true;
  sekil_->setCurrentIndex(0);
  kontrolEt();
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
  kullanici_duzenledi_ = false;
  durum_->setText(QString("<span style='color:#2a2'><b>Uygulandi</b> (%1): araclar yeni yerlerine "
    "gidiyor; carpisma onleyici acik.</span>").arg(m.auto_assign ? "otomatik atama" : "satirdaki yerler"));
}

void UgvFormasyonPanel::onAktifiGeriYukle()
{
  swarm_interfaces::msg::UgvFormation a;
  {
    std::lock_guard<std::mutex> l(mtx_);
    if (!aktif_var_) {
      durum_->setText("Yururlukte bir formasyon mesaji yok.");
      return;
    }
    a = aktif_msg_;
  }
  std::vector<Slot> s(takipciler_.size());
  for (size_t r = 0; r < takipciler_.size(); ++r) {
    for (size_t i = 0; i < a.names.size() && i < a.x.size() && i < a.y.size(); ++i) {
      if (a.names[i] == takipciler_[r]) {s[r] = {a.x[i], a.y[i]};}
    }
  }
  tabloyaYaz(s);
  ata_->blockSignals(true);
  ata_->setChecked(a.auto_assign);
  ata_->blockSignals(false);
  kullanici_duzenledi_ = false;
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
  if (yeni) {
    QStringList p;
    for (size_t i = 0; i < a.names.size() && i < a.x.size() && i < a.y.size(); ++i) {
      p << QString("%1 (%2)").arg(QString::fromStdString(a.names[i])).arg(yer(a.x[i], a.y[i]));
    }
    aktif_->setText(QString("Yururlukte: %1%2").arg(p.join(", "))
      .arg(a.auto_assign ? " | otomatik atama" : ""));
    if (!kullanici_duzenledi_) {onAktifiGeriYukle();}
  }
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
  kullanici_duzenledi_ = false;
  if (degisti && node_) {kurRos();}
}

}  // namespace ugv_formasyon_panel

PLUGINLIB_EXPORT_CLASS(ugv_formasyon_panel::UgvFormasyonPanel, rviz_common::Panel)
