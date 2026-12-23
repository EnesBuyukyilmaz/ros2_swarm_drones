// RViz2 paneli: demo senaryolari (demo_yonetici.py) tek simulasyonda, yeniden baslatmadan.
//   Senaryo dugmeleri -> /demo/komut (std_msgs/String): carpisma, ayrilma, katman, agac_alt, agac_on, egim,
//     pad_disi, tag_kaybi (bekleyen senaryoda dugme 'iptal <ad>'); kisayollar: inis, kalk_katil, eve_don,
//     agac_temizle.
//   /demo/durum (std_msgs/String, JSON, kalici): senaryolarin durumu (hazir / bekliyor / calisiyor / bitti),
//     ayrilma esigi, gorev fazi, son mesajlar.
#pragma once

#include <QLabel>
#include <QPlainTextEdit>
#include <QPushButton>
#include <QTimer>

#include <map>
#include <mutex>
#include <string>

#include "rclcpp/rclcpp.hpp"
#include "rviz_common/panel.hpp"
#include "std_msgs/msg/string.hpp"

namespace ugv_formasyon_panel
{

class DemoPanel : public rviz_common::Panel
{
  Q_OBJECT

public:
  explicit DemoPanel(QWidget * parent = nullptr);
  void onInitialize() override;

private Q_SLOTS:
  void onZamanlayici();

private:
  struct Satir
  {
    QPushButton * dugme{nullptr};
    QLabel * durum{nullptr};
    QLabel * aciklama{nullptr};
    QString varsayilan;                                 // senaryonun kisa aciklamasi (not yokken)
    std::string durum_kodu{"hazir"};
  };
  void gonder(const std::string & komut);
  void onSenaryo(const std::string & ad);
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
  QPushButton * inis_{nullptr};
  QPushButton * katil_{nullptr};
  QPushButton * eve_{nullptr};
  QPushButton * temizle_{nullptr};
  std::map<std::string, Satir> satirlar_;
  QPlainTextEdit * log_{nullptr};
  QTimer * zamanlayici_{nullptr};
};

}  // namespace ugv_formasyon_panel
