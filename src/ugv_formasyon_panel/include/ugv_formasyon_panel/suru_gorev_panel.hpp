// RViz2 paneli: suru gorevini (suru_gorev.py) elle yonetir.
//   Dugmeler -> /suru_gorev/komut (std_msgs/String):
//     Kalkis        kalkis   drone'lar hazir olunca kalkar (gorev.sh elle modda bunu bekler)
//     Dur           dur      suru oldugu yerde asili kalir, inen drone'lar inisi birakip UGV'nin ustune doner
//     Devam         devam    duraklatilan asamaya devam
//     Inisi baslat  inis     UGV'ye yaklasirken inisleri mesafeyi beklemeden baslatir
//     Eve don       eve_don  havadaki suru kalkis noktasina donup iner (onay sorar)
//     Baslangica don geri_don (inis senaryosu) inen drone'lar UGV'lerden kalkip inislerin basladigi noktaya doner
//     Kalkis yap / suruye katil   kalk <id..>  inmis drone'lardan secilenler kalkip suruye katilir (liste acilir)
//     Sekil + Uygula sekil <v|line|column|circle>  suru formasyonu (V, duz cizgi, sutun, daire)
//   /suru_gorev/durum (std_msgs/String, JSON, kalici): faz, bekleme nedenleri, inisler, suru tablosu, son mesajlar.
#pragma once

#include <QComboBox>
#include <QLabel>
#include <QPlainTextEdit>
#include <QPushButton>
#include <QTableWidget>
#include <QTimer>

#include <mutex>
#include <string>

#include "rclcpp/rclcpp.hpp"
#include "rviz_common/panel.hpp"
#include "std_msgs/msg/string.hpp"

namespace ugv_formasyon_panel
{

class SuruGorevPanel : public rviz_common::Panel
{
  Q_OBJECT

public:
  explicit SuruGorevPanel(QWidget * parent = nullptr);
  void onInitialize() override;

private Q_SLOTS:
  void onZamanlayici();

private:
  void gonder(const std::string & komut);
  void onKatil();
  void guncelle(const std::string & json);

  rclcpp::Node::SharedPtr node_;
  rclcpp::Publisher<std_msgs::msg::String>::SharedPtr pub_;
  rclcpp::Subscription<std_msgs::msg::String>::SharedPtr sub_;
  std::mutex mtx_;
  std::string son_durum_;
  bool yeni_{false};
  rclcpp::Time son_alinma_{0, 0, RCL_STEADY_TIME};
  rclcpp::Clock steady_{RCL_STEADY_TIME};

  QLabel * faz_{nullptr};
  QLabel * bilgi_{nullptr};
  QLabel * bekleniyor_{nullptr};
  QTableWidget * inisler_{nullptr};
  QLabel * neden_{nullptr};                                // 'Neden alcalmiyor?': engel raporlari (insan icin)
  QTableWidget * suru_{nullptr};                      // drone'lar: rol, mod, lidere mesafe, slot hatasi, irtifa, engel
  QTableWidget * ugvler_{nullptr};                    // UGV: eslesen drone, IMU roll/pitch/yaw/egim, uygunluk, bekleme
  QComboBox * sekil_{nullptr};
  QPushButton * sekil_uygula_{nullptr};
  QLabel * sekil_simdi_{nullptr};
  QPlainTextEdit * log_{nullptr};
  QPushButton * kalkis_{nullptr};
  QPushButton * dur_{nullptr};
  QPushButton * devam_{nullptr};
  QPushButton * inis_{nullptr};
  QPushButton * eve_{nullptr};
  QPushButton * geri_{nullptr};
  QPushButton * katil_{nullptr};
  QStringList inmis_;                                 // kalkip suruye katilabilecek inmis drone'lar (uav_k - ugv)
  QList<int> inmis_id_;
  QTimer * zamanlayici_{nullptr};
};

}  // namespace ugv_formasyon_panel
