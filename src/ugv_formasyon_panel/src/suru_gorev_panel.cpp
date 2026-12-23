// Suru gorevi paneli (bkz. suru_gorev_panel.hpp)
#include "ugv_formasyon_panel/suru_gorev_panel.hpp"

#include <QColor>
#include <QHBoxLayout>
#include <QHeaderView>
#include <QJsonArray>
#include <QJsonDocument>
#include <QJsonObject>
#include <QMap>
#include <QCheckBox>
#include <QDialog>
#include <QDialogButtonBox>
#include <QMessageBox>
#include <QVBoxLayout>

#include "rviz_common/display_context.hpp"

namespace ugv_formasyon_panel
{

SuruGorevPanel::SuruGorevPanel(QWidget * parent)
: rviz_common::Panel(parent)
{
  auto * kok = new QVBoxLayout;
  faz_ = new QLabel("<b>Suru gorevi</b>: durum bekleniyor (gorev.sh calisiyor mu?)");
  faz_->setWordWrap(true);
  bilgi_ = new QLabel("");
  bilgi_->setWordWrap(true);
  bekleniyor_ = new QLabel("");
  bekleniyor_->setWordWrap(true);
  bekleniyor_->setStyleSheet("color: #b36b00;");
  kok->addWidget(faz_);
  kok->addWidget(bilgi_);
  kok->addWidget(bekleniyor_);

  auto * dugmeler = new QHBoxLayout;
  kalkis_ = new QPushButton("Kalkis");
  dur_ = new QPushButton("Dur");
  devam_ = new QPushButton("Devam");
  inis_ = new QPushButton("Inisi baslat");
  eve_ = new QPushButton("Eve don");
  geri_ = new QPushButton("Baslangica don");
  katil_ = new QPushButton("Kalkis yap / suruye katil");
  katil_->setToolTip("Inmis drone'lardan secilenler UGV'den kalkip suruye katilir");
  geri_->setToolTip("Inis senaryosu: inen drone'lar UGV'lerden kalkip inislerin basladigi noktaya (40 m) doner; "
    "oradan yeniden 'Inisi baslat'");
  kalkis_->setToolTip("Drone'lar hazir olunca kalkip formasyon kurar");
  dur_->setToolTip("Suru oldugu yerde asili kalir; inen drone'lar inisi birakip UGV'nin ustune doner");
  devam_->setToolTip("Duraklatilan asamaya devam");
  inis_->setToolTip("UGV'ye yaklasirken inisleri mesafeyi beklemeden baslatir");
  eve_->setToolTip("Havadaki suru kalkis noktasina donup iner");
  for (auto * b : {kalkis_, dur_, devam_, inis_, eve_, geri_}) {
    b->setEnabled(false);
    dugmeler->addWidget(b);
  }
  katil_->setEnabled(false);
  kok->addLayout(dugmeler);
  kok->addWidget(katil_);

  inisler_ = new QTableWidget(0, 7);
  inisler_->setHorizontalHeaderLabels({"Drone", "UGV", "Faz", "Tag", "Irtifa", "Durum", "Engel"});
  inisler_->horizontalHeader()->setSectionResizeMode(QHeaderView::ResizeToContents);
  inisler_->horizontalHeader()->setSectionResizeMode(5, QHeaderView::Stretch);
  inisler_->horizontalHeader()->setSectionResizeMode(6, QHeaderView::Stretch);
  inisler_->verticalHeader()->setVisible(false);
  inisler_->setEditTriggers(QAbstractItemView::NoEditTriggers);
  inisler_->setWordWrap(true);
  inisler_->setMinimumHeight(150);
  inisler_->setMaximumHeight(260);
  kok->addWidget(inisler_);
  // Neden alcalmiyor?: bir drone'un alcalmasini / inisini durduran neden varsa (engel, yol verme, egim)
  // duz cumlelerle: neden, engel nerede, ne yapiyor, ne zaman devam eder. Neden yoksa gizli.
  neden_ = new QLabel;
  neden_->setWordWrap(true);
  neden_->setTextFormat(Qt::RichText);
  neden_->setStyleSheet("QLabel { background: #fff4e5; border: 1px solid #e0a040; border-radius: 4px; "
    "padding: 6px; color: #3a2a00; }");
  neden_->setVisible(false);
  kok->addWidget(neden_);

  // suru: her drone'un rolu, lidere uzakligi, slot hatasi; formasyon sekli
  auto * sekil_satir = new QHBoxLayout;
  sekil_simdi_ = new QLabel("Suru formasyonu: -");
  sekil_ = new QComboBox;
  sekil_->addItem("V", "v");
  sekil_->addItem("Duz cizgi (yan yana)", "line");
  sekil_->addItem("Sutun (arka arkaya)", "column");
  sekil_->addItem("Daire", "circle");
  sekil_uygula_ = new QPushButton("Sekli uygula");
  sekil_uygula_->setToolTip("Havadaki suru (formasyondaki drone'lar) yeni sekle gecer; carpisma onleme acik");
  sekil_uygula_->setEnabled(false);
  sekil_satir->addWidget(sekil_simdi_);
  sekil_satir->addStretch();
  sekil_satir->addWidget(sekil_);
  sekil_satir->addWidget(sekil_uygula_);
  kok->addLayout(sekil_satir);
  ugvler_ = new QTableWidget(0, 8);
  ugvler_->setHorizontalHeaderLabels({"UGV", "Drone", "Roll", "Pitch", "Yaw", "Egim", "Inise uygun", "Durum"});
  ugvler_->horizontalHeader()->setSectionResizeMode(QHeaderView::ResizeToContents);
  ugvler_->horizontalHeader()->setSectionResizeMode(7, QHeaderView::Stretch);
  ugvler_->verticalHeader()->setVisible(false);
  ugvler_->setEditTriggers(QAbstractItemView::NoEditTriggers);
  ugvler_->setMinimumHeight(100);
  ugvler_->setMaximumHeight(130);
  kok->addWidget(new QLabel("<b>Kara araclari</b> (IMU acilari, derece)"));
  kok->addWidget(ugvler_);
  suru_ = new QTableWidget(0, 7);
  suru_->setHorizontalHeaderLabels({"Drone", "Rol", "Mod", "Lidere", "Slot hatasi", "Irtifa", "Engel"});
  suru_->horizontalHeader()->setSectionResizeMode(QHeaderView::ResizeToContents);
  suru_->horizontalHeader()->setSectionResizeMode(6, QHeaderView::Stretch);
  suru_->verticalHeader()->setVisible(false);
  suru_->setEditTriggers(QAbstractItemView::NoEditTriggers);
  suru_->setMinimumHeight(120);
  suru_->setMaximumHeight(190);
  kok->addWidget(suru_);
  connect(sekil_uygula_, &QPushButton::clicked, this, [this]() {
      gonder("sekil " + sekil_->currentData().toString().toStdString());
    });

  log_ = new QPlainTextEdit;
  log_->setReadOnly(true);
  log_->setMaximumBlockCount(200);
  log_->setPlaceholderText("gorev mesajlari");
  kok->addWidget(log_);
  setLayout(kok);

  connect(kalkis_, &QPushButton::clicked, this, [this]() {gonder("kalkis");});
  connect(dur_, &QPushButton::clicked, this, [this]() {gonder("dur");});
  connect(devam_, &QPushButton::clicked, this, [this]() {gonder("devam");});
  connect(inis_, &QPushButton::clicked, this, [this]() {gonder("inis");});
  connect(geri_, &QPushButton::clicked, this, [this]() {gonder("geri_don");});
  connect(katil_, &QPushButton::clicked, this, &SuruGorevPanel::onKatil);
  connect(eve_, &QPushButton::clicked, this, [this]() {
      if (QMessageBox::question(this, "Eve don", "Havadaki suru kalkis noktasina donup inecek. Emin misiniz?") ==
        QMessageBox::Yes)
      {
        gonder("eve_don");
      }
    });

  zamanlayici_ = new QTimer(this);
  connect(zamanlayici_, &QTimer::timeout, this, &SuruGorevPanel::onZamanlayici);
  zamanlayici_->start(300);
}

void SuruGorevPanel::onInitialize()
{
  node_ = getDisplayContext()->getRosNodeAbstraction().lock()->get_raw_node();
  const auto latched = rclcpp::QoS(1).transient_local().reliable();
  pub_ = node_->create_publisher<std_msgs::msg::String>("/suru_gorev/komut", 10);
  sub_ = node_->create_subscription<std_msgs::msg::String>(
    "/suru_gorev/durum", latched, [this](const std_msgs::msg::String::SharedPtr m) {
      std::lock_guard<std::mutex> l(mtx_);
      son_durum_ = m->data;
      yeni_ = true;
      son_alinma_ = steady_.now();
    });
}

void SuruGorevPanel::gonder(const std::string & komut)
{
  if (!pub_) {return;}
  std_msgs::msg::String m;
  m.data = komut;
  pub_->publish(m);
  log_->appendPlainText(QString("> %1").arg(QString::fromStdString(komut)));
}

void SuruGorevPanel::onKatil()
{
  if (inmis_.isEmpty()) {return;}
  QDialog dlg(this);
  dlg.setWindowTitle("Kalkis yap / suruye katil");
  auto * lay = new QVBoxLayout(&dlg);
  lay->addWidget(new QLabel("Kalkip suruye katilacak drone'lari secin:"));
  QList<QCheckBox *> kutular;
  for (int i = 0; i < inmis_.size(); ++i) {
    auto * cb = new QCheckBox(inmis_[i]);
    cb->setChecked(true);
    lay->addWidget(cb);
    kutular << cb;
  }
  auto * bb = new QDialogButtonBox(QDialogButtonBox::Ok | QDialogButtonBox::Cancel);
  connect(bb, &QDialogButtonBox::accepted, &dlg, &QDialog::accept);
  connect(bb, &QDialogButtonBox::rejected, &dlg, &QDialog::reject);
  lay->addWidget(bb);
  if (dlg.exec() != QDialog::Accepted) {return;}
  std::string komut = "kalk";
  for (int i = 0; i < kutular.size(); ++i) {
    if (kutular[i]->isChecked()) {komut += " " + std::to_string(inmis_id_[i]);}
  }
  if (komut != "kalk") {gonder(komut);}
}

void SuruGorevPanel::onZamanlayici()
{
  std::string json;
  bool bayat = false;
  {
    std::lock_guard<std::mutex> l(mtx_);
    if (yeni_) {
      json = son_durum_;
      yeni_ = false;
    }
    bayat = !son_durum_.empty() && (steady_.now() - son_alinma_).seconds() > 5.0;
  }
  if (!json.empty()) {
    guncelle(json);
  }
  if (bayat) {
    bilgi_->setText("<span style='color:#c00'>suru_gorev'den 5 s'dir durum gelmiyor (kapandi mi?)</span>");
    for (auto * b : {kalkis_, dur_, devam_, inis_, eve_, geri_, katil_}) {b->setEnabled(false);}
  }
}

void SuruGorevPanel::guncelle(const std::string & json)
{
  const auto doc = QJsonDocument::fromJson(QByteArray::fromStdString(json));
  if (!doc.isObject()) {return;}
  const auto o = doc.object();
  const QString faz = o["faz"].toString();
  const bool dur = o["duraklatildi"].toBool();
  const bool kalkis_bek = o["kalkis_bekleniyor"].toBool();
  const bool hazir = o["hazir"].toBool();
  const QString sonuc = o["sonuc"].toString();
  QString durum;
  if (!sonuc.isEmpty()) {
    durum = QString("bitti: %1").arg(sonuc);
  } else if (dur) {
    durum = "<span style='color:#c00'><b>DURAKLATILDI</b></span> (Devam ile surer)";
  } else if (kalkis_bek) {
    durum = hazir ? "<span style='color:#080'><b>kalkisa hazir</b></span>: 'Kalkis' ile baslatin" :
      "drone'lar hazirlaniyor";
  }
  faz_->setText(QString("<b>Suru gorevi</b>: %1 %2").arg(faz, durum.isEmpty() ? "" : "&mdash; " + durum));
  bilgi_->setText(QString("sure %1 s | lider uav_%2 | UGV'ye %3 m | UGV %4 m/s")
    .arg(o["sure"].toDouble(), 0, 'f', 0).arg(o["lider"].toInt())
    .arg(o["ugv_mesafe"].toDouble(-1.0) < 0 ? QString("-") : QString::number(o["ugv_mesafe"].toDouble(), 'f', 0))
    .arg(o["ugv_hiz"].toDouble(), 0, 'f', 1));
  QStringList bek;
  for (const auto & v : o["bekleniyor"].toArray()) {bek << v.toString();}
  const QString ipucu = o["ipucu"].toString();
  bekleniyor_->setText(!bek.isEmpty() ? "bekleniyor: " + bek.join("; ") : ipucu);

  const auto inis = o["inisler"].toArray();
  inisler_->setRowCount(inis.size());
  for (int r = 0; r < inis.size(); ++r) {
    const auto L = inis[r].toObject();
    // faz: devirden once suru_gorev'in durumu (alcaliyor ...), sonra drone_mission'in fazi
    const QString durum = L["durum"].toString();
    const QString faz = (durum == "iniyor" || durum == "indi" || durum == "basarisiz") ? L["faz"].toString() : durum;
    const QJsonValue irt = L["irtifa"];
    QStringList engel;
    for (const auto & e : L["engeller"].toArray()) {engel << e.toString();}
    const QStringList hucre{QString("uav_%1").arg(L["uav"].toInt()), L["ugv"].toString(), faz, L["tag"].toString(),
      irt.isDouble() ? QString::number(irt.toDouble(), 'f', 1) + " m" : QString("-"),
      L["aciklama"].toString(), engel.isEmpty() ? QString("-") : engel.join("\n")};
    for (int c = 0; c < 7; ++c) {
      auto * it = inisler_->item(r, c);
      if (!it) {
        it = new QTableWidgetItem;
        inisler_->setItem(r, c, it);
      }
      it->setText(hucre[c]);
      if (c >= 5) {it->setToolTip(hucre[c]);}
    }
    // renk: indi yesil, tag arama / basarisiz / engel kirmizi
    QColor renk = Qt::transparent;
    if (faz == "INDI") {renk = QColor(200, 240, 200);} else if (
      faz == "INIS_BASARISIZ" || faz == "ENGEL_KACIS" || L["aciklama"].toString().startsWith("TAG ARANIYOR") ||
      L["aciklama"].toString().startsWith("ENGEL") || !engel.isEmpty())
    {
      renk = QColor(250, 210, 200);
    }
    for (int c = 0; c < 7; ++c) {inisler_->item(r, c)->setBackground(renk);}
  }
  inisler_->resizeRowsToContents();

  // Neden alcalmiyor? kutusu
  QStringList paragraflar;
  for (const auto & v : inis) {
    const auto L = v.toObject();
    const auto R = L["engel_rapor"].toObject();
    if (R.isEmpty()) {continue;}
    QStringList nedenler;
    for (const auto & n : R["nedenler"].toArray()) {nedenler << n.toString().toHtmlEscaped();}
    QString p = QString("<b>uav_%1 &rarr; %2: %3</b>").arg(L["uav"].toInt()).arg(L["ugv"].toString().toHtmlEscaped())
      .arg(R["baslik"].toString().toHtmlEscaped());
    if (!nedenler.isEmpty()) {p += "<br><b>Neden:</b> " + nedenler.join("<br>");}
    if (!R["yapilan"].toString().isEmpty()) {p += "<br><b>Ne yapiyor:</b> " + R["yapilan"].toString().toHtmlEscaped();}
    if (!R["devam"].toString().isEmpty()) {p += "<br><b>Ne zaman devam eder:</b> " + R["devam"].toString().toHtmlEscaped();}
    paragraflar << p;
  }
  if (paragraflar.isEmpty()) {
    neden_->setVisible(false);
  } else {
    neden_->setText("<b>Neden alcalmiyor?</b> <span style='color:#7a5a00'>(RViz'de kirmizi isaret: engelin yeri)"
      "</span><br><br>" + paragraflar.join("<br><br>"));
    neden_->setVisible(true);
  }

  // suru tablosu
  static const QMap<QString, QString> sekil_adi{{"v", "V"}, {"line", "duz cizgi"}, {"column", "sutun"},
    {"circle", "daire"}};
  sekil_simdi_->setText("Suru formasyonu: <b>" + sekil_adi.value(o["sekil"].toString(), o["sekil"].toString()) + "</b>");
  const auto suru = o["suru"].toArray();
  suru_->setRowCount(suru.size());
  auto sayi = [](const QJsonValue & v, const char * birim) {
      return v.isDouble() ? QString::number(v.toDouble(), 'f', 1) + birim : QString("-");
    };
  for (int r = 0; r < suru.size(); ++r) {
    const auto D = suru[r].toObject();
    const QStringList hucre{QString("uav_%1").arg(D["uav"].toInt()), D["rol"].toString(), D["mod"].toString(),
      sayi(D["lidere"], " m"), sayi(D["slot_hata"], " m"), sayi(D["z"], " m"), D["engel"].toString()};
    for (int c2 = 0; c2 < 7; ++c2) {
      auto * it = suru_->item(r, c2);
      if (!it) {
        it = new QTableWidgetItem;
        suru_->setItem(r, c2, it);
      }
      it->setText(hucre[c2]);
      it->setBackground(D["engel"].toString().isEmpty() ? QColor(Qt::transparent) : QColor(250, 210, 200));
    }
  }
  sekil_uygula_->setEnabled(sonuc.isEmpty() && faz != "HAZIRLIK");

  const auto ugvler = o["ugvler"].toArray();
  ugvler_->setRowCount(ugvler.size());
  for (int r = 0; r < ugvler.size(); ++r) {
    const auto U = ugvler[r].toObject();
    const bool uygun = U["uygun"].toBool(true);
    const QStringList hucre{U["ugv"].toString(), U["drone"].toString(), sayi(U["roll"], ""), sayi(U["pitch"], ""),
      sayi(U["yaw"], ""), sayi(U["egim"], ""), uygun ? "evet" : "HAYIR (egimli)", U["durum"].toString()};
    for (int c2 = 0; c2 < 8; ++c2) {
      auto * it = ugvler_->item(r, c2);
      if (!it) {
        it = new QTableWidgetItem;
        ugvler_->setItem(r, c2, it);
      }
      it->setText(hucre[c2]);
      it->setBackground(!uygun ? QColor(250, 210, 200) :
        (U["durum"].toString().isEmpty() ? QColor(Qt::transparent) : QColor(255, 240, 190)));
    }
  }

  // son mesajlar: yalnizca yeni olanlar eklenir
  const auto satirlar = o["satirlar"].toArray();
  const QString son_log = log_->toPlainText().section('\n', -1);
  int bas = 0;
  for (int i = satirlar.size() - 1; i >= 0; --i) {
    if (satirlar[i].toString() == son_log) {
      bas = i + 1;
      break;
    }
  }
  for (int i = bas; i < satirlar.size(); ++i) {log_->appendPlainText(satirlar[i].toString());}

  const bool bitti = !sonuc.isEmpty();
  const bool havada = !bitti && faz != "HAZIRLIK";
  kalkis_->setEnabled(!bitti && kalkis_bek);
  dur_->setEnabled(havada && !dur);
  devam_->setEnabled(havada && dur);
  inis_->setEnabled(o.contains("inis_hazir") ? o["inis_hazir"].toBool() : (!bitti && !dur && faz == "YAKLASMA"));
  eve_->setEnabled(havada && faz != "EVE_DONUS" && faz != "INIS");
  geri_->setEnabled(o["donus_hazir"].toBool());
  inmis_.clear();
  inmis_id_.clear();
  for (const auto & v : o["inmis"].toArray()) {
    const auto L = v.toObject();
    inmis_id_ << L["uav"].toInt();
    inmis_ << QString("uav_%1  (%2, %3)").arg(L["uav"].toInt()).arg(L["ugv"].toString(), L["durum"].toString());
  }
  katil_->setEnabled(!bitti && !inmis_.isEmpty());
  katil_->setText(inmis_.isEmpty() ? "Kalkis yap / suruye katil" :
    QString("Kalkis yap / suruye katil (%1 inmis drone)").arg(inmis_.size()));
  geri_->setVisible(o["senaryo"].toString() == "inis");
}

}  // namespace ugv_formasyon_panel

#include <pluginlib/class_list_macros.hpp>
PLUGINLIB_EXPORT_CLASS(ugv_formasyon_panel::SuruGorevPanel, rviz_common::Panel)
