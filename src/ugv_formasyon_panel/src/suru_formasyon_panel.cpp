// Suru formasyonu paneli (bkz. suru_formasyon_panel.hpp)
#include "ugv_formasyon_panel/suru_formasyon_panel.hpp"

#include <QAbstractItemView>
#include <QHeaderView>
#include <QVBoxLayout>

#include <algorithm>
#include <cctype>
#include <cmath>
#include <limits>
#include <vector>

#include "pluginlib/class_list_macros.hpp"
#include "rviz_common/display_context.hpp"
#include "rviz_common/ros_integration/ros_node_abstraction_iface.hpp"

namespace ugv_formasyon_panel
{

namespace
{
using SwarmState = swarm_interfaces::msg::SwarmState;
constexpr double kTaze = 2.0;                              // bundan eski durum: veri yok [s]
enum Sutun { kDrone = 0, kRol, kX, kY, kUzak, kSimdi, kSutunSayisi };

QString sayi(double v)
{
  return QString::number(v, 'f', 2);
}

QString rolAdi(const SwarmState & m, bool lider)
{
  switch (m.mode) {
    case SwarmState::MODE_IDLE: return "yerde";
    case SwarmState::MODE_HOVER: return "havada (formasyon oncesi)";
    case SwarmState::MODE_FORMATION: return lider ? "lider" : "takipci";
    case SwarmState::MODE_LAND: return "iniyor";
    case SwarmState::MODE_HOME: return "eve donuyor";
    case SwarmState::MODE_RELEASED: return "inis (drone_mission)";
    case SwarmState::MODE_SOLO: return QString("inise ayrildi, %1 m").arg(m.p.z, 0, 'f', 0);
    default: return QString("mod %1").arg(m.mode);
  }
}
}  // namespace

SuruFormasyonPanel::SuruFormasyonPanel(QWidget * parent)
: rviz_common::Panel(parent)
{
  auto * kok = new QVBoxLayout(this);
  baslik_ = new QLabel("<b>Suru formasyonu</b> &mdash; drone durumu bekleniyor");
  baslik_->setWordWrap(true);
  kok->addWidget(baslik_);

  tablo_ = new QTableWidget(0, kSutunSayisi);
  tablo_->setHorizontalHeaderLabels(
    {"Drone", "Rol", "Ileri x [m]", "Sol y [m]", "Lidere uzaklik [m]", "Simdi (x, y)"});
  tablo_->verticalHeader()->setVisible(false);
  tablo_->horizontalHeader()->setSectionResizeMode(QHeaderView::Stretch);
  tablo_->setEditTriggers(QAbstractItemView::NoEditTriggers);
  tablo_->setSelectionMode(QAbstractItemView::NoSelection);
  tablo_->setToolTip("Ileri x / Sol y: drone'un formasyonda lidere gore olmasi gereken yeri, formasyonun\n"
    "yonune gore (x ileri, eksi arkada; y sol, eksi sag). Sekil ve aralik formation_agent'tan gelir.\n"
    "Lidere uzaklik: bu yerin lidere yatay uzakligi. Simdi: drone'un lidere gore su anki yeri.");
  kok->addWidget(tablo_);

  alt_ = new QLabel;
  alt_->setWordWrap(true);
  kok->addWidget(alt_);
  kok->addStretch(1);

  zamanlayici_ = new QTimer(this);
  connect(zamanlayici_, &QTimer::timeout, this, &SuruFormasyonPanel::onZamanlayici);
  zamanlayici_->start(500);
}

void SuruFormasyonPanel::onInitialize()
{
  node_ = getDisplayContext()->getRosNodeAbstraction().lock()->get_raw_node();
  dronelariTara();
}

void SuruFormasyonPanel::dronelariTara()
{
  if (!node_) {return;}
  const std::string on = "/swarm/uav_", son = "/state";
  for (const auto & [ad, tipler] : node_->get_topic_names_and_types()) {
    (void)tipler;
    if (ad.size() <= on.size() + son.size() || ad.compare(0, on.size(), on) != 0 ||
      ad.compare(ad.size() - son.size(), son.size(), son) != 0)
    {
      continue;
    }
    const std::string no = ad.substr(on.size(), ad.size() - on.size() - son.size());
    if (no.empty() || !std::all_of(no.begin(), no.end(), [](unsigned char c) {return std::isdigit(c) != 0;})) {
      continue;
    }
    const int id = std::stoi(no);
    if (subs_.count(id)) {continue;}
    subs_[id] = node_->create_subscription<SwarmState>(
      ad, rclcpp::SensorDataQoS(), [this, id](const SwarmState::SharedPtr m) {
        const auto t = steady_.now();
        std::lock_guard<std::mutex> l(mtx_);
        kayit_[id] = Kayit{*m, t};
      });
  }
}

void SuruFormasyonPanel::onZamanlayici()
{
  if (tarama_++ % 4 == 0) {dronelariTara();}               // 2 s'de bir yeni drone'lara bak
  std::map<int, Kayit> k;
  {
    std::lock_guard<std::mutex> l(mtx_);
    k = kayit_;
  }
  const auto now = steady_.now();
  std::map<int, const SwarmState *> taze;
  for (const auto & [id, r] : k) {
    if ((now - r.t).seconds() <= kTaze) {taze[id] = &r.m;}
  }

  // lider: formasyondakilerin bildirdigi (cogunluk)
  std::map<int, int> oy;
  for (const auto & [id, m] : taze) {
    if (m->mode == SwarmState::MODE_FORMATION && m->leader_id) {++oy[m->leader_id];}
  }
  int lider = 0, en = 0;
  for (const auto & [l, n] : oy) {
    if (n > en) {en = n; lider = l;}
  }
  const SwarmState * L = (lider && taze.count(lider)) ? taze.at(lider) : nullptr;

  // sira: liderin formasyon sirasi ('order'), sonra kalanlar numara sirasiyla
  std::vector<int> sira;
  auto ekle = [&sira, &k](int j) {
      if (k.count(j) && std::find(sira.begin(), sira.end(), j) == sira.end()) {sira.push_back(j);}
    };
  if (lider) {ekle(lider);}
  if (L) {
    for (const auto j : L->order) {ekle(j);}
  }
  for (const auto & [id, r] : k) {ekle(id);}

  struct Yer
  {
    int id;
    double x, y;
  };
  std::vector<Yer> formasyon;
  tablo_->setRowCount(static_cast<int>(sira.size()));
  for (size_t r = 0; r < sira.size(); ++r) {
    const int id = sira[r];
    const auto & m = k.at(id).m;
    auto hucre = [this, r](int c, const QString & t) {
        auto * it = tablo_->item(static_cast<int>(r), c);
        if (!it) {
          it = new QTableWidgetItem;
          tablo_->setItem(static_cast<int>(r), c, it);
        }
        it->setText(t);
      };
    hucre(kDrone, QString("uav_%1").arg(id));
    if (!taze.count(id)) {
      hucre(kRol, "veri yok");
      for (int c : {kX, kY, kUzak, kSimdi}) {hucre(c, "-");}
      continue;
    }
    const bool ben_lider = (id == lider);
    hucre(kRol, rolAdi(m, ben_lider));
    if (m.mode == SwarmState::MODE_FORMATION && (ben_lider || m.leader_id == lider)) {
      // slot ofseti dunyada o = p - xi; formasyonun yonune (bu drone'un psi'si) gore d = R(-psi) o
      double fx = 0.0, fy = 0.0;
      if (!ben_lider) {
        const double ox = m.p.x - m.xi.x, oy2 = m.p.y - m.xi.y;
        const double c = std::cos(m.psi), s = std::sin(m.psi);
        fx = c * ox + s * oy2;
        fy = -s * ox + c * oy2;
      }
      hucre(kX, sayi(fx));
      hucre(kY, sayi(fy));
      hucre(kUzak, sayi(std::hypot(fx, fy)));
      formasyon.push_back({id, fx, fy});
    } else {
      for (int c : {kX, kY, kUzak}) {hucre(c, "-");}
    }
    if (L) {
      const double c = std::cos(L->psi), s = std::sin(L->psi);
      const double dx = m.p.x - L->p.x, dy = m.p.y - L->p.y;
      hucre(kSimdi, QString("%1, %2").arg(sayi(c * dx + s * dy)).arg(sayi(-s * dx + c * dy)));
    } else {
      hucre(kSimdi, "-");
    }
  }

  baslik_->setText(QString("<b>Suru formasyonu</b> &mdash; %1, %2 drone (formasyonda %3); yerler "
    "formasyonun yonune gore (x ileri, y sol)")
    .arg(lider ? QString("lider uav_%1").arg(lider) : QString("lider yok"))
    .arg(k.size()).arg(formasyon.size()));

  // formasyonda olmasi gereken yerlere gore en yakin iki drone
  if (formasyon.size() >= 2) {
    double dmin = std::numeric_limits<double>::infinity();
    int a = 0, b = 0;
    for (size_t i = 0; i < formasyon.size(); ++i) {
      for (size_t j = i + 1; j < formasyon.size(); ++j) {
        const double d = std::hypot(formasyon[i].x - formasyon[j].x, formasyon[i].y - formasyon[j].y);
        if (d < dmin) {dmin = d; a = formasyon[i].id; b = formasyon[j].id;}
      }
    }
    alt_->setText(QString("Formasyonda en yakin iki drone: uav_%1 - uav_%2 arasi %3 m.")
      .arg(a).arg(b).arg(sayi(dmin)));
  } else {
    alt_->clear();
  }
}

}  // namespace ugv_formasyon_panel

PLUGINLIB_EXPORT_CLASS(ugv_formasyon_panel::SuruFormasyonPanel, rviz_common::Panel)
