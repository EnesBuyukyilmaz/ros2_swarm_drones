// Demo senaryolari paneli (bkz. demo_panel.hpp)
#include "ugv_formasyon_panel/demo_panel.hpp"

#include <QGridLayout>
#include <QHBoxLayout>
#include <QJsonArray>
#include <QJsonDocument>
#include <QJsonObject>
#include <QMessageBox>
#include <QVBoxLayout>

#include <utility>
#include <vector>

#include "rviz_common/display_context.hpp"

namespace ugv_formasyon_panel
{

namespace
{
// ad, dugme yazisi, ipucu (ne olur / ne izlenir)
const std::vector<std::pair<std::string, std::pair<QString, QString>>> kSenaryolar = {
  {"carpisma", {"1. Suru ici carpisma onleme",
      "Formasyon cizgi -> sutun -> daire -> eski sekil (25 s arayla). Drone'larin yollari kesisir;\n"
      "birbirine 2.5 m'den fazla yaklasmadan yavaslayip yol verirler (CBF). En iyi an: cizgi -> sutun."}},
  {"ayrilma", {"2. Inis sirasinda ayrilma (2 m <-> 6 m)",
      "Inis sirasinda drone'lar arasi ayrilma esigini 6 m'ye cikarir (gorunsun diye; tekrar basinca 2 m).\n"
      "Paralel inislerde onceligi dusuk drone yerinde durur: 'uav_X ile carpisma onleniyor: yol veriyor'."}},
  {"katman", {"3. Seyir katmanindan guvenli ayrilma",
      "Bir sonraki inise ayrilmayi izler: drone once dikey ~4 m iner, sonra yatay gider\n"
      "(diger drone'larin arasindan gecmez). Gazebo'da yandan gorunum."}},
  {"agac_alt", {"4. Asagida agac: alcalma durur",
      "Inise alcalan bir drone'un onune/altina yapay agac konur (tepesi drone'un ~10 m altinda).\n"
      "Drone agaca dikeyde 3 m kala alcalmayi keser, agac gecilince devam eder. Agac 90 s sonra silinir."}},
  {"agac_on", {"5. Onde agac: engel kacisi",
      "Inise alcalan bir drone'un 25+ m onune ucus irtifasini kesen yapay agac konur.\n"
      "Drone engele dogru ilerlemeyi keser, yukselir, agacin ustunden gecer. Agac 90 s sonra silinir."}},
  {"egim", {"6. Egimli landing pad",
      "Bir sonraki devirde egim esigi 30 s 0.5 dereceye iner: butun UGV'ler 'egimli' gorunur,\n"
      "inen drone'lar 15 m'de EGIM_BEKLEME; 30 s sonra inisler kendiliginden devam eder."}},
  {"pad_disi", {"7. Pad disina inis kurtarmasi",
      "Bir sonraki inen drone 5 s sonra UGV'nin 3.5 m yanina (yere) tasinir: drone_mission ham GPS'ten\n"
      "fark eder ('INIS GERI ALINDI'), drone kalkar, tag'i bulur ve yeniden iner."}},
  {"tag_kaybi", {"8. Tag kaybi ve yeniden deneme",
      "Bir sonraki INIS_TAKIP'te o drone'un AprilTag'i 6 s durdurulur: 'TEKRAR n/sinirsiz',\n"
      "15 m'ye cikar, tag'i gorunce yeniden iner."}},
};

QString renk(const std::string & durum)
{
  if (durum == "bekliyor") {return "#b36b00";}
  if (durum == "calisiyor") {return "#c0392b";}
  if (durum == "bitti") {return "#2a8a2a";}
  return "#666666";
}

QString yazi(const std::string & durum)
{
  if (durum == "bekliyor") {return "KURULDU, bekliyor";}
  if (durum == "calisiyor") {return "CALISIYOR";}
  if (durum == "bitti") {return "bitti";}
  return "hazir";
}
}  // namespace

DemoPanel::DemoPanel(QWidget * parent)
: rviz_common::Panel(parent)
{
  auto * kok = new QVBoxLayout;
  faz_ = new QLabel("<b>Demo senaryolari</b>: demo_yonetici bekleniyor (gorev.sh calisiyor mu?)");
  faz_->setWordWrap(true);
  kok->addWidget(faz_);

  auto * kisa = new QHBoxLayout;
  inis_ = new QPushButton("Inisleri baslat");
  inis_->setToolTip("Inisleri baslatir (UGV'ye yaklasirken) ya da suruye yeniden katilmis drone'lari yeniden indirir.");
  katil_ = new QPushButton("Kalk ve katil");
  katil_->setToolTip("UGV'lere inmis butun drone'lar kalkip suruye katilir (sonra yeniden iniş baslatilabilir).");
  eve_ = new QPushButton("Eve don");
  temizle_ = new QPushButton("Agaclari sil");
  temizle_->setToolTip("Yapay agaclari hemen siler (yoksa 90 s sonra kendiliginden).");
  for (auto * b : {inis_, katil_, eve_, temizle_}) {kisa->addWidget(b);}
  kok->addLayout(kisa);
  connect(inis_, &QPushButton::clicked, this, [this]() {gonder("inis");});
  connect(katil_, &QPushButton::clicked, this, [this]() {gonder("kalk_katil");});
  connect(temizle_, &QPushButton::clicked, this, [this]() {gonder("agac_temizle");});
  connect(eve_, &QPushButton::clicked, this, [this]() {
      if (QMessageBox::question(this, "Eve don", "Butun drone'lar islerini birakip eve donsun mu?") ==
      QMessageBox::Yes) {gonder("eve_don");}
    });

  auto * izgara = new QGridLayout;
  int r = 0;
  for (const auto & [ad, b] : kSenaryolar) {
    Satir s;
    s.dugme = new QPushButton(b.first);
    s.dugme->setToolTip(b.second);
    s.dugme->setStyleSheet("text-align: left; padding: 3px 6px;");
    s.durum = new QLabel(yazi("hazir"));
    s.durum->setMinimumWidth(120);
    s.varsayilan = b.second.section('\n', 0, 0);
    s.aciklama = new QLabel(s.varsayilan);
    s.aciklama->setWordWrap(true);
    s.aciklama->setStyleSheet("color: #555555;");
    izgara->addWidget(s.dugme, r, 0);
    izgara->addWidget(s.durum, r, 1);
    izgara->addWidget(s.aciklama, r, 2);
    const std::string isim = ad;
    connect(s.dugme, &QPushButton::clicked, this, [this, isim]() {onSenaryo(isim);});
    satirlar_[ad] = s;
    ++r;
  }
  izgara->setColumnStretch(2, 1);
  kok->addLayout(izgara);

  kok->addWidget(new QLabel("<b>Son mesajlar</b>"));
  log_ = new QPlainTextEdit;
  log_->setReadOnly(true);
  log_->setMaximumBlockCount(200);
  log_->setMinimumHeight(120);
  kok->addWidget(log_, 1);
  setLayout(kok);

  zamanlayici_ = new QTimer(this);
  connect(zamanlayici_, &QTimer::timeout, this, &DemoPanel::onZamanlayici);
  zamanlayici_->start(300);
}

void DemoPanel::onInitialize()
{
  node_ = getDisplayContext()->getRosNodeAbstraction().lock()->get_raw_node();
  const auto latched = rclcpp::QoS(1).transient_local().reliable();
  pub_ = node_->create_publisher<std_msgs::msg::String>("/demo/komut", 10);
  sub_ = node_->create_subscription<std_msgs::msg::String>(
    "/demo/durum", latched, [this](const std_msgs::msg::String::SharedPtr m) {
      std::lock_guard<std::mutex> l(mtx_);
      son_durum_ = m->data;
      yeni_ = true;
      son_alinma_ = steady_.now();
    });
}

void DemoPanel::gonder(const std::string & komut)
{
  if (!pub_) {return;}
  std_msgs::msg::String m;
  m.data = komut;
  pub_->publish(m);
}

void DemoPanel::onSenaryo(const std::string & ad)
{
  const auto it = satirlar_.find(ad);
  // kurulmus (bekleyen) senaryoya tekrar basmak: iptal; ayrilma her basista 2 m <-> 6 m
  if (it != satirlar_.end() && it->second.durum_kodu == "bekliyor") {
    gonder("iptal " + ad);
  } else {
    gonder(ad);
  }
}

void DemoPanel::onZamanlayici()
{
  std::string json;
  bool yeni = false;
  double yas = 1e9;
  {
    std::lock_guard<std::mutex> l(mtx_);
    if (yeni_) {json = son_durum_; yeni = true; yeni_ = false;}
    if (son_alinma_.nanoseconds() > 0) {yas = (steady_.now() - son_alinma_).seconds();}
  }
  if (yeni) {guncelle(json);}
  if (yas > 5.0) {
    faz_->setText("<b>Demo senaryolari</b>: <span style='color:#c0392b'>demo_yonetici'den durum gelmiyor</span> "
      "(gorev.sh calisiyor mu?)");
  }
}

void DemoPanel::guncelle(const std::string & json)
{
  const auto o = QJsonDocument::fromJson(QByteArray::fromStdString(json)).object();
  QStringList agac;
  for (const auto & a : o["agaclar"].toArray()) {agac << a.toString();}
  faz_->setText(QString("<b>Demo senaryolari</b> | gorev: <b>%1</b> | inis ayrilma esigi %2 m%3")
    .arg(o["gorev_var"].toBool() ? o["faz"].toString() : QString("durum yok"))
    .arg(o["ayrilma"].toDouble(), 0, 'g', 2)
    .arg(agac.isEmpty() ? QString() : QString(" | yapay agac: %1").arg(agac.join(", "))));
  inis_->setEnabled(o["inis_hazir"].toBool());
  const auto inmis = o["inmis"].toArray();
  QStringList ids;
  for (const auto & i : inmis) {ids << QString("uav_%1").arg(i.toInt());}
  katil_->setEnabled(!ids.isEmpty());
  katil_->setText(ids.isEmpty() ? QString("Kalk ve katil") : QString("Kalk ve katil (%1)").arg(ids.join(", ")));
  temizle_->setEnabled(!agac.isEmpty());

  for (const auto & s : o["senaryolar"].toArray()) {
    const auto so = s.toObject();
    const auto it = satirlar_.find(so["ad"].toString().toStdString());
    if (it == satirlar_.end()) {continue;}
    auto & sat = it->second;
    sat.durum_kodu = so["durum"].toString().toStdString();
    sat.durum->setText(QString("<span style='color:%1'><b>%2</b></span>").arg(renk(sat.durum_kodu))
      .arg(yazi(sat.durum_kodu)));
    const QString not_ = so["not"].toString();
    sat.aciklama->setText(not_.isEmpty() ? sat.varsayilan : not_);
    sat.dugme->setEnabled(sat.durum_kodu != "calisiyor" || it->first == "ayrilma");
  }
  QStringList satir;
  for (const auto & s : o["satirlar"].toArray()) {satir << s.toString();}
  const QString metin = satir.join("\n");
  if (metin != log_->toPlainText()) {
    log_->setPlainText(metin);
    log_->moveCursor(QTextCursor::End);
  }
}

}  // namespace ugv_formasyon_panel

#include <pluginlib/class_list_macros.hpp>
PLUGINLIB_EXPORT_CLASS(ugv_formasyon_panel::DemoPanel, rviz_common::Panel)
