#pragma once

//#include <QButtonGroup>
//#include <QFileSystemWatcher>
//#include <QFrame>
//#include <QLabel>
//#include <QPushButton>
//#include <QStackedWidget>
//#include <QWidget>


#include "selfdrive/ui/qt/widgets/controls.h"

// a map's row: the usual button downloads or removes it, a second one appears when the server has a newer map
class MapControl : public ButtonControl {
public:
  QPushButton *update_btn;
  MapControl(const QString &title, const QString &text, const QString &desc = "", QWidget *parent = nullptr) : ButtonControl(title, text, desc, parent) {
    update_btn = new QPushButton(tr("UPDATE"));
    update_btn->setStyleSheet("QPushButton { padding: 0; border-radius: 0px; font-size: 32px; font-weight: 600; color: #FFFFFF; background-color: #2A6FDB; }"
                              "QPushButton:pressed { background-color: #3B82F0; } QPushButton:disabled { color: #66FFFFFF; background-color: #24406E; }");
    update_btn->setFixedSize(200, 80);
    update_btn->hide();
    hlayout->insertWidget(hlayout->count() - 1, update_btn);
  }
};

class DPCtrlPanel : public ListWidget {
  Q_OBJECT
public:
  explicit DPCtrlPanel(QWidget *parent);
  void showEvent(QShowEvent *event) override;

public slots:
  void expandToggleDescription(const QString &param);

private:
  Params params;
  std::map<std::string, ParamControl*> toggles;
  ParamSpinBoxControl* auto_shutdown_timer_toggle;
  ParamSpinBoxControl* speed_based_lane_priority_toggle;
  ButtonParamControl* dp_long_accel_profile_setting;

  void add_overall_toggles();
  void add_lateral_toggles();
  void add_longitudinal_toggles();
  void add_device_toggles();
  void add_misc_toggles();
  void add_map_controls();
  void updateMaps();
  void add_car_specific_toggles();
  void add_toyota_toggles();
  void add_hkg_toggles();
  void add_vag_toggles();

  // road map download, see selfdrive/mapd/map_download.py
  struct MapRow {
    QString id;
    QString name;
    double megabytes;
    MapControl *btn;
  };
  std::vector<MapRow> map_rows;
  LabelControl *map_status = nullptr;
  LabelControl *map_storage = nullptr;
  ButtonControl *map_update_btn = nullptr;

  bool car_has_long_ctrl = false;
  bool car_is_radar_unavailable = false;
  QString car_name;
  void add_generic_toggles(std::vector<std::tuple<QString, QString, QString>> &toggle_defs);

  // Everyday settings are always there. The rest is for the installer: shown after the device's password, which
  // follows from its serial number, and hidden again at the next start
  void addItem(QWidget *w);  // hides ListWidget's: what is added while adding_advanced is set belongs to the rest
  void add_common_controls();
  void add_advanced_lock();
  void setAdvanced(bool unlocked);
  std::vector<QWidget*> advanced_items;
  bool adding_advanced = false;
  bool advanced_unlocked = false;
  QString device_serial;
  ButtonControl *advanced_btn = nullptr;
  LabelControl *cloud_status = nullptr;
  ButtonControl *account_btn = nullptr;
  ButtonControl *restore_btn = nullptr;  // shown while the server offers the settings from before a wipe
  QString account_asked;  // the request to pair that has been put to the person here already
  void updateAccount();

  void updateToggles();
};
