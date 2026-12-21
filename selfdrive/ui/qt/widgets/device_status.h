#pragma once

#include <QPixmap>
#include <QRect>
#include <QTimer>
#include <QWidget>

#include "common/params.h"

// HomeDashboard: the offroad home page, the kit backdrop with live values on top
class HomeDashboard : public QWidget {
  Q_OBJECT

public:
  explicit HomeDashboard(QWidget* parent = 0);

signals:
  void openExperimentalMode();

private:
  void paintEvent(QPaintEvent *event) override;
  void mouseReleaseEvent(QMouseEvent *event) override;
  void showEvent(QShowEvent *event) override;
  void hideEvent(QHideEvent *event) override;
  void refresh();

  const QRect experimental_rect = QRect(1254, 38, 306, 86);

  Params params;
  QPixmap background;
  QPixmap character_img, atom_rear_img, atom_front_img;
  QTimer *atom_timer;
  QPixmap experimental_img;
  QPixmap text_address_img, text_no_wifi_img, text_map_old_img, text_side_img;
  QPixmap text_trip_share_img, text_total_img, text_total_share_img, text_storage_img, text_no_trip_img, title_last_engaged_img, title_last_trip_img;
  QTimer *timer;
  int ticks = 0;
  QString address;
  double engaged_km = -1.;  // all trips
  double trip_engaged_km = -1.;  // the last trip, -1 before the first one
  double trip_total_km = -1.;
  double share_engaged_km = 0., share_driven_km = 0.;  // all trips since the share was first counted
  bool map_outdated = false;
  bool experimental_mode = false;
  bool rhd = true;
};
