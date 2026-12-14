// RViz2 paneli 'UGV Formasyon': UGV surusunun formasyonunu calisirken duzenler.
//
// Tablo: her takipcinin lidere gore yeri (liderin govde frame'i: x ileri, y sol) ve su anki yeri.
// Hazir sekiller tabloyu doldurur; 'Uygula' formasyonu /ugv_suru/formasyon'a (swarm_interfaces/
// UgvFormation, kalici) yayinlar, ugv_formation_agent'lar yeni slotlarina gecer.
//   - Carpisma kontrolu: araclar (lider dahil) carpisma onleyicinin modeliyle (iki daire, 1.37 m)
//     birbirine fazla yakin olacaksa uygulanmaz, sinira yakinsa uyarilir.
//   - Otomatik ata (auto_assign): tablodaki yerler bir kume olarak gider; hangi aracin nereye
//     gidecegini ajanlar kendileri secer (toplam yer degistirme en az: birbirinin onunden gecmezler).
//     Kapaliysa her satirdaki arac o satirin yerine gider. Her aracin gercekten aldigi yer
//     <ns>/formasyon_slotu'ndan 'Aldigi yer' sutununda gorunur.
// Arac adlari .rviz dosyasinda (Lider, Takipciler); varsayilan a200_0000 ve a200_0001, a200_0002.
#pragma once

#include <QComboBox>
#include <QCheckBox>
#include <QLabel>
#include <QPushButton>
#include <QTableWidget>
#include <QTimer>

#include <array>
#include <map>
#include <mutex>
#include <string>
#include <vector>

#include "geometry_msgs/msg/point_stamped.hpp"
#include "nav_msgs/msg/odometry.hpp"
#include "rclcpp/rclcpp.hpp"
#include "rviz_common/panel.hpp"
#include "swarm_interfaces/msg/ugv_formation.hpp"
#include "ugv_formasyon_panel/formasyon_hesap.hpp"

namespace ugv_formasyon_panel
{

class UgvFormasyonPanel : public rviz_common::Panel
{
  Q_OBJECT

public:
  explicit UgvFormasyonPanel(QWidget * parent = nullptr);
  ~UgvFormasyonPanel() override = default;

  void onInitialize() override;
  void load(const rviz_common::Config & config) override;
  void save(rviz_common::Config config) const override;

private Q_SLOTS:
  void onSekilSec(int index);
  void onTabloDegisti();
  void onUygula();
  void onAktifiGeriYukle();
  void onZamanlayici();

private:
  struct Poz
  {
    double x{0.0}, y{0.0}, th{0.0};
    rclcpp::Time t{0, 0, RCL_STEADY_TIME};
    bool var{false};
  };

  void kurTablo();
  void kurRos();
  std::vector<Slot> tablodanSlotlar() const;
  void tabloyaYaz(const std::vector<Slot> & slotlar);
  bool simdikiYerler(std::vector<Slot> & out) const;      // lider govde frame'inde; yoksa false
  void kontrolEt();

  // arayuz
  QComboBox * sekil_{nullptr};
  QTableWidget * tablo_{nullptr};
  QCheckBox * ata_{nullptr};
  QPushButton * uygula_{nullptr};
  QPushButton * geri_{nullptr};
  QLabel * baslik_{nullptr};
  QLabel * durum_{nullptr};
  QLabel * aktif_{nullptr};
  QTimer * zamanlayici_{nullptr};
  bool tablo_yaziliyor_{false};

  // araclar ve ROS
  std::string lider_{"a200_0000"};
  std::vector<std::string> takipciler_{"a200_0001", "a200_0002"};
  std::string topic_{"/ugv_suru/formasyon"};
  rclcpp::Node::SharedPtr node_;
  rclcpp::Publisher<swarm_interfaces::msg::UgvFormation>::SharedPtr pub_;
  rclcpp::Subscription<swarm_interfaces::msg::UgvFormation>::SharedPtr aktif_sub_;
  std::vector<rclcpp::Subscription<nav_msgs::msg::Odometry>::SharedPtr> odom_subs_;
  std::vector<rclcpp::Subscription<geometry_msgs::msg::PointStamped>::SharedPtr> slot_subs_;
  rclcpp::Clock steady_{RCL_STEADY_TIME};

  mutable std::mutex mtx_;                                 // ROS geri cagrilari <-> arayuz
  std::map<std::string, Poz> poz_;
  std::map<std::string, Slot> secilen_;                    // ajanlarin aldigi yerler
  swarm_interfaces::msg::UgvFormation aktif_msg_;
  bool aktif_var_{false}, aktif_yeni_{false}, kullanici_duzenledi_{false};
};

}  // namespace ugv_formasyon_panel
