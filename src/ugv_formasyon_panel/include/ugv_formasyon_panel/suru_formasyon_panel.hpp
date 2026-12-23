// RViz2 paneli 'Suru Formasyon': drone surusunun formasyonunu UGV Formasyon paneliyle ayni sekilde gosterir.
//
// Tablo (yalnizca gosterir, degistirmez): her drone icin rolu, formasyonda lidere gore olmasi gereken
// yeri (formasyonun yonune gore: x ileri, y sol), lidere uzakligi ve lidere gore su anki yeri.
// Kaynak: her formation_agent'in /swarm/uav_<i>/state yayini (swarm_interfaces/SwarmState).
//   olmasi gereken yer d = R(-psi) (p - xi)   (xi = p - o, o = R(psi) d: drone'un slot ofseti)
//   su anki yer        = R(-psi_L) (p - p_L)
// Lider: formasyondaki drone'larin bildirdigi lider (cogunluk). Sira: liderin 'order' alani.
// Drone'lar kendiliginden bulunur (topic listesi); formasyonda olmayanlarin (inise ayrilan, inen,
// yerdeki) yalnizca rolu ve su anki yeri gosterilir.
#pragma once

#include <QLabel>
#include <QTableWidget>
#include <QTimer>

#include <map>
#include <mutex>
#include <string>

#include "rclcpp/rclcpp.hpp"
#include "rviz_common/panel.hpp"
#include "swarm_interfaces/msg/swarm_state.hpp"

namespace ugv_formasyon_panel
{

class SuruFormasyonPanel : public rviz_common::Panel
{
  Q_OBJECT

public:
  explicit SuruFormasyonPanel(QWidget * parent = nullptr);
  ~SuruFormasyonPanel() override = default;

  void onInitialize() override;

private Q_SLOTS:
  void onZamanlayici();

private:
  struct Kayit
  {
    swarm_interfaces::msg::SwarmState m;
    rclcpp::Time t{0, 0, RCL_STEADY_TIME};
  };

  void dronelariTara();                                    // yeni /swarm/uav_<i>/state topic'leri

  QLabel * baslik_{nullptr};
  QTableWidget * tablo_{nullptr};
  QLabel * alt_{nullptr};
  QTimer * zamanlayici_{nullptr};
  int tarama_{0};

  rclcpp::Node::SharedPtr node_;
  std::map<int, rclcpp::Subscription<swarm_interfaces::msg::SwarmState>::SharedPtr> subs_;
  rclcpp::Clock steady_{RCL_STEADY_TIME};
  mutable std::mutex mtx_;
  std::map<int, Kayit> kayit_;
};

}  // namespace ugv_formasyon_panel
