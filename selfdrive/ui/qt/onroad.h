#pragma once

#include <memory>
#include <tuple>
#include <QHash>

#include <QPushButton>
#include <QStackedLayout>
#include <QWidget>

#include "common/util.h"
#include "selfdrive/ui/ui.h"
#ifdef QCOM
#include "selfdrive/ui/qt/widgets/cameraview_qcom.h"
#else
#include "selfdrive/ui/qt/widgets/cameraview.h"
#endif

const int btn_size = 192;
const int img_size = (btn_size / 4) * 3;
const int hud_character_size = 300;
const int hud_character_y = 600;
const int hud_margin = 40;
const int frame_width = 18;
const int top_height = 184;
const float HUD_BRAKE_ACCEL = -0.8;  // m/s^2
const uint64_t HUD_STALE_NS = 1000000000ULL;
const double HUD_PROCEED_MS = 3000.;
const float HUD_ACCEL_FULL = 2.;  // m/s^2 that fills the accel line, the brake pedal also fills it
const float HUD_ACCEL_NORMAL = 0.2;  // below this the path keeps its normal colour
const float HUD_ACCEL_BLEND = 0.6;  // above the normal band, until the path is fully red or green
const int HUD_ACCEL_LINE = 12;
const float HUD_MIN_ALPHA = 1. / 255.;  // a line fainter than this can not be seen, it is not drawn
const int HUD_LIMIT_OFFSET = 5;  // LIMIT_OFFSET_KPH in dp_speed_limit.py
const int HUD_LIMIT_OFFSET_MIN = 60;  // LIMIT_OFFSET_MIN_KPH in dp_speed_limit.py
const int HUD_PLAN_IDX = 16;  // the model's acceleration 2.5 seconds ahead


// ***** onroad widgets *****
class OnroadAlerts : public QWidget {
  Q_OBJECT

public:
  OnroadAlerts(QWidget *parent = 0) : QWidget(parent) {}
  void updateAlert(const Alert &a);

protected:
  void paintEvent(QPaintEvent*) override;

private:
  QColor bg;
  Alert alert = {};
};

class ExperimentalButton : public QPushButton {
  Q_OBJECT

public:
  explicit ExperimentalButton(QWidget *parent = 0);
  void updateState(const UIState &s);

private:
  void paintEvent(QPaintEvent *event) override;
  void changeMode();

  Params params;
  bool experimental_mode;
  bool engageable;
};

class PersonalityButton : public QPushButton {
  Q_OBJECT
  const int VAL_MIN = 0;
  const int VAL_MAX = 2;

public:
  explicit PersonalityButton(QWidget *parent = 0);
  void updateState(const UIState &s);
  void updateText();

private:
  void paintEvent(QPaintEvent *event) override;
  void changeMode();

  Params params;
  QString main;
  QString top;
  int val;
};

class AccelButton : public QPushButton {
  Q_OBJECT
  const int VAL_MIN = 0;
  const int VAL_MAX = 3;

public:
  explicit AccelButton(QWidget *parent = 0);
  void updateState(const UIState &s);

private:
  void paintEvent(QPaintEvent *event) override;
  void changeMode();
  void updateText();

  Params params;
  QString main;
  QString top;
  int val;
};

class MapSettingsButton : public QPushButton {
  Q_OBJECT

public:
  explicit MapSettingsButton(QWidget *parent = 0);

private:
  void paintEvent(QPaintEvent *event) override;

  QPixmap settings_img;
};

// container window for the NVG UI
class AnnotatedCameraWidget : public CameraWidget {
  Q_OBJECT
  Q_PROPERTY(float speed MEMBER speed);
  Q_PROPERTY(QString speedUnit MEMBER speedUnit);
  Q_PROPERTY(float setSpeed MEMBER setSpeed);
  Q_PROPERTY(float speedLimit MEMBER speedLimit);
  Q_PROPERTY(bool is_cruise_set MEMBER is_cruise_set);
  Q_PROPERTY(bool has_eu_speed_limit MEMBER has_eu_speed_limit);
  Q_PROPERTY(bool has_us_speed_limit MEMBER has_us_speed_limit);
  Q_PROPERTY(bool is_metric MEMBER is_metric);

  Q_PROPERTY(bool dmActive MEMBER dmActive);
  Q_PROPERTY(bool hideBottomIcons MEMBER hideBottomIcons);
  Q_PROPERTY(bool rightHandDM MEMBER rightHandDM);
  Q_PROPERTY(int status MEMBER status);

  Q_PROPERTY(QString roadName MEMBER roadName);
  Q_PROPERTY(bool use_lanelines MEMBER use_lanelines);
  Q_PROPERTY(bool speed_limit_valid MEMBER speed_limit_valid);

  Q_PROPERTY(float dp_ui_flight_panel_pitch MEMBER dp_ui_flight_panel_pitch);
  Q_PROPERTY(float dp_ui_flight_panel_yaw MEMBER dp_ui_flight_panel_yaw);
  Q_PROPERTY(QString dp_ui_flight_panel_alt MEMBER dp_ui_flight_panel_alt);
  Q_PROPERTY(QString dp_ui_flight_panel_alt_unit MEMBER dp_ui_flight_panel_alt_unit);

public:
  explicit AnnotatedCameraWidget(VisionStreamType type, QWidget* parent = 0);
  void updateState(const UIState &s);

  MapSettingsButton *map_settings_btn;

private:
  void drawText(QPainter &p, int x, int y, const QString &text, int alpha = 255);
  // text above 64 px is not in Qt's glyph cache, it would be filled as a path every frame
  void drawCachedText(QPainter &p, const QRect &rect, int flags, const QString &text);
  QHash<QString, QPixmap> text_cache;
  void drawLimitSign(QPainter &p, const QRect &rect, int value, const QColor &ring, const QString &chip, bool active);
  void drawLimitSource(QPainter &p, const QPoint &left_center, bool car, bool active, bool held);
  void drawRoundabout(QPainter &p);
  void drawTurn(QPainter &p, int top);
  void drawDriverEvents(QPainter &p);
  void updateDriverEvents(const UIState &s);
  int hudCharacterX() const;

  enum HudAction { HUD_IDLE, HUD_TURN_LEFT, HUD_TURN_RIGHT, HUD_STOP, HUD_BSM_LEFT, HUD_BSM_RIGHT, HUD_PROCEED };
  HudAction hud_action = HUD_IDLE;
  double hud_action_t = 0.;
  double hud_moved_t = 0.;
  bool hud_rhd = true;
  bool hud_valid = false;
  bool main_on = false;
  bool hud_enabled = false;
  bool hud_alka = false;
  bool hud_experimental = false;
  bool hud_blended = false;
  bool hud_curve = false;
  bool hud_takeover = false;
  bool hud_face = false;
  bool hud_blinker_left = false;
  bool hud_blinker_right = false;
  bool hud_bsm_left = false;
  bool hud_bsm_right = false;
  bool hud_braking = false;
  float hud_accel = 0.;
  float hud_path_accel = 0.;
  bool hud_standstill = false;
  QPixmap text_car_img, text_held_img, text_map_img, text_brake_img, text_hold_img, text_proceed_img, text_takeover_img;
  QPixmap face_on_img, face_off_img, bsm_left_img, bsm_right_img;
  QPixmap edge_left_warning_img, edge_left_urgent_img, edge_right_warning_img, edge_right_urgent_img;
  QPixmap brake_img, hold_img, accelerate_img, takeover_img, lead_img, direction_atlas, blind_atlas, atom_rear_img, atom_front_img;

  QVBoxLayout *main_layout;
  ExperimentalButton *experimental_btn;
  QPixmap dm_img;
  float speed;
  QString speedUnit;
  float setSpeed;
  float speedLimit;
  int map_speed_limit = 0;
  int rsa_speed_limit = 0;
  QString limit_active = "manual 0 0 0 0";
  QString roundabout_active;  // nothing to do with limit_active, see drawRoundabout
  QString turn_active;  // see drawTurn
  bool is_cruise_set = false;
  bool is_metric = false;
  bool dmActive = false;
  bool hideBottomIcons = false;
  bool rightHandDM = false;
  float dm_fade_state = 1.0;
  bool has_us_speed_limit = false;
  bool has_eu_speed_limit = false;
  bool v_ego_cluster_seen = false;
  int status = STATUS_DISENGAGED;
  std::unique_ptr<PubMaster> pm;

  int skip_frame_count = 0;
  bool wide_cam_requested = false;

  QString roadName;
  bool dp_device_no_ir_ctrl = false;
  bool dp_device_no_ir_ctrl_checked = false;
  bool use_lanelines = false;
  bool speed_limit_valid = false;
  AccelButton *accel_btn;
  PersonalityButton *personality_btn;

  // rainbow
  // higher = smoother, but consume more memory / cpu
  const int NUM_COLORS = 25;
  const int ALPHA = 128; // 50% opacity
  QList<QColor> color_list;
  qreal rotation = 0;
  bool color_list_init = false;

  // rick - flight panel
  const int dp_ui_flight_panel_font_size = 56;
  float dp_ui_flight_panel_pitch = 0.0;
  float dp_ui_flight_panel_yaw = 0.0;
  QString dp_ui_flight_panel_alt;
  QString dp_ui_flight_panel_alt_unit;
  bool dp_no_gps_ctrl = false;
  QImage dp_ui_flight_panel_compass;


protected:
  void paintGL() override;
  void initializeGL() override;
  void showEvent(QShowEvent *event) override;
  void updateFrameMat() override;
  void drawFlightPanel(QPainter &p);
  void drawLaneLines(QPainter &painter, const UIState *s);
  void drawLead(QPainter &painter, const cereal::RadarState::LeadData::Reader &lead_data, const QPointF &vd, float v_ego);
  void drawHud(QPainter &p);
  #ifndef QCOM
  void drawDriverState(QPainter &painter, const UIState *s);
  #endif
  void drawRoadName(QPainter &p);
  inline QColor redColor(int alpha = 255) { return QColor(201, 34, 49, alpha); }
  inline QColor whiteColor(int alpha = 255) { return QColor(255, 255, 255, alpha); }
  inline QColor blackColor(int alpha = 255) { return QColor(0, 0, 0, alpha); }

  double prev_draw_t = 0;
  FirstOrderFilter fps_filter;
  // ms spent on the camera, the lines and leads, the hud, and between frames, logged every 10 s
  double draw_ms_sum[4] = {}, draw_ms_max[4] = {};
  int draw_frames = 0;
  double draw_log_t = 0;
  const int radius = 192;

  //dp
  void drawKnightScanner(QPainter &p);
  QColor hudAccelColor(float accel) const;
};

// container for all onroad widgets
class OnroadWindow : public QWidget {
  Q_OBJECT

public:
  OnroadWindow(QWidget* parent = 0);
  bool isMapVisible() const { return map && map->isVisible(); }
  void showMapPanel(bool show) { if (map) map->setVisible(show); }

signals:
  void mapPanelRequested();

private:
  void paintEvent(QPaintEvent *event);
  void mousePressEvent(QMouseEvent* e) override;
  OnroadAlerts *alerts;
  AnnotatedCameraWidget *nvg;
  QColor bg = bg_colors[STATUS_DISENGAGED];
  QWidget *map = nullptr;
  QHBoxLayout* split;
  bool dp_alka = false;
  // dp indicators
  bool dp_brake_pressed = false;
  bool dp_blinker_left = false;
  bool dp_blinker_right = false;
  bool dp_bsm_left = false;
  bool dp_bsm_right = false;
  bool dp_indicator_left_show = false;
  bool dp_indicator_right_show = false;
  int dp_indicator_left_count = 0;
  int dp_indicator_right_count = 0;
  std::tuple<QRgb, bool, bool, bool, QRgb, QRgb> dp_painted;  // what the last paint showed
  void updateIndicatorState(bool blinkerState, bool bsmState, bool& indicatorShow, int& indicatorCount, QColor& indicatorColor);
  QColor dp_indicator_left_color;
  QColor dp_indicator_right_color;
  QColor dp_yellow_color = QColor(0xff, 0xff, 0, 255);
  QColor dp_green_color = QColor(0, 0xff, 0, 255);

private slots:
  void offroadTransition(bool offroad);
  void updateState(const UIState &s);
};
