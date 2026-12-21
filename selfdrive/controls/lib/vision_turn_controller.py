import numpy as np
import math
from cereal import custom
from openpilot.common.numpy_fast import interp
# from openpilot.common.params import Params
# from common.realtime import sec_since_boot
from openpilot.common.conversions import Conversions as CV
# from selfdrive.controls.lib.lane_planner import TRAJECTORY_SIZE
from openpilot.selfdrive.controls.lib.drive_helpers import V_CRUISE_MAX
import cereal.messaging as messaging
import time
from openpilot.system.swaglog import cloudlog

TRAJECTORY_SIZE = 33
_MIN_V = 5.6  # Do not operate under 20km/h

# dp - lateral acceleration levels are below upstream: at 2 m/s2 and more the car left the lane in curves
# it reached without slowing down. The turning ones sit around the car's limit, A_LAT_CAR_MAX below.
_ENTERING_PRED_LAT_ACC_TH = 1.0  # Predicted Lat Acc threshold to trigger entering turn state.
_ABORT_ENTERING_PRED_LAT_ACC_TH = 0.8  # Predicted Lat Acc threshold to abort entering state if speed drops.

_TURNING_LAT_ACC_TH = 1.0  # Lat Acc threshold to trigger turning turn state.

_LEAVING_LAT_ACC_TH = 0.85  # Lat Acc threshold to trigger leaving turn state.
_FINISH_LAT_ACC_TH = 0.7  # Lat Acc threshold to trigger end of turn cycle.

_EVAL_STEP = 5.  # mts. Resolution of the curvature evaluation.
_EVAL_START = 20.  # mts. Distance ahead where to start evaluating vision curvature.
_EVAL_LENGHT = 150.  # mts. Distance ahead where to stop evaluating vision curvature.
_EVAL_RANGE = np.arange(_EVAL_START, _EVAL_LENGHT, _EVAL_STEP)

# dp - this car's limit, from the learned torque model (latAccelFactor 1.40, friction 0.165): full torque holds
# 1.40 m/s2 in a steady turn but only reaches 1.17 while still turning in, above it the car drifts out and
# "turn exceeds steering limit" shows. Turns are planned below the lower one, map turns use it too.
A_LAT_CAR_MAX = 1.1
_A_LAT_REG_MAX = A_LAT_CAR_MAX  # Maximum lateral acceleration

_NO_OVERSHOOT_TIME_HORIZON = 4.  # s. Time to use for velocity desired based on a_target when not overshooting.

# Lookup table for the minimum smooth deceleration during the ENTERING state
# depending on the actual maximum absolute lateral acceleration predicted on the turn ahead.
_ENTERING_SMOOTH_DECEL_V = [-0.2, -1.]  # min decel value allowed on ENTERING state
_ENTERING_SMOOTH_DECEL_BP = [1.0, 2.3]  # absolute value of lat acc ahead

# Lookup table for the acceleration for the TURNING state
# depending on the current lateral acceleration of the vehicle.
# dp - speed is held at the planned lateral acceleration, upstream held it at 1.7 which this car can not steer.
# In the curve the speed is held, it is only lowered, gently, when the car really turns harder than it can hold:
# from the steering angle 0.91 measured showed as 1.38 and an R210 curve fine at 55 was driven down to 39
_TURNING_ACC_V = [0.3, 0., 0., -0.5]  # acc value
_TURNING_ACC_BP = [0.8, 1.1, 1.2, 1.6]  # absolute value of current lat acc
_MEASURED_MIN_V = 5.  # m/s, above this the lateral acceleration in the curve is the measured yaw rate, not the angle

# dp - freeways keep the levels from before the car's limit was used (dingopilot-2026.11.08): their curves are
# wide and drove well, the lower levels are for the sharp curves of country and town roads
# The freeway's entering level was the town one until 2026-11-16: every R350-480 curve of the M1 at 80 km/h is
# 1.0-1.4 m/s2, each one started a slowdown that only ended below 0.8, at 66-72 km/h, six times in three minutes.
# Those curves were driven at 1.2-1.4 without the steering saturating, slowing starts just under the 1.5 planned for
_PROFILES = {
  False: dict(a_lat=_A_LAT_REG_MAX, entering=_ENTERING_PRED_LAT_ACC_TH, abort=_ABORT_ENTERING_PRED_LAT_ACC_TH,
              turning=_TURNING_LAT_ACC_TH, leaving=_LEAVING_LAT_ACC_TH, finish=_FINISH_LAT_ACC_TH,
              turning_bp=_TURNING_ACC_BP, turning_v=_TURNING_ACC_V),
  True: dict(a_lat=1.5, entering=1.4, abort=1.2, turning=1.2, leaving=1.0, finish=0.8,
             turning_bp=[1.1, 1.7, 2.3], turning_v=[0.5, 0., -0.4]),
}

_LEAVING_ACC = 0.5  # Confortble acceleration to regain speed while leaving a turn.

_MIN_LANE_PROB = 0.6  # Minimum lanes probability to allow curvature prediction based on lanes.
_LANE_OVER_PLAN_FACTOR = 1.5
_LANE_OVER_PLAN_LAT_ACC = 0.3  # m/s^2

# dp - the model's plan bends where the road only shifts: around an island, at a junction, back to the middle of
# the lane after engaging. Earl St R500 showed as R225 and for one frame R125 with -2.5 m/s2 asked. A bend the
# plan turns less than this in all, and not sharply, is not a curve; a real one turns more as the car gets closer
_MIN_BEND = math.radians(15.)
_MIN_BEND_SHARP_LAT_ACC = 2.0  # m/s^2, sharper than this counts whatever it turns
# and a curve must be seen this long before it counts, one frame of a wrong plan asked for hard braking
_PERSIST_S = 0.5

_LOG_PERIOD_S = 1.

_DEBUG = False


def _debug(msg):
  if not _DEBUG:
    return
  print(msg)


VisionTurnControllerState = custom.LongitudinalPlanExt.VisionTurnControllerState


def eval_curvature(poly, x_vals):
  """
  This function returns a vector with the curvature based on path defined by `poly`
  evaluated on distance vector `x_vals`
  """
  # https://en.wikipedia.org/wiki/Curvature#  Local_expressions
  # on the whole vector at once: np.vectorize called python for each of the 26 points, 0.7 ms of every plan
  x = np.asarray(x_vals, dtype=float)
  return np.abs(2 * poly[1] + 6 * poly[0] * x) / (1 + (3 * poly[0] * x**2 + 2 * poly[1] * x + poly[2])**2)**(1.5)


class CubicFit:
  """np.polyfit(x, y, 3) for an x that stays the same from one call to the next, the model's lane line distances:
     the least squares solution is a fixed matrix times y, worked out once the way polyfit does it."""

  def __init__(self):
    self.x = None
    self.solve = None

  def fit(self, x, y):
    x = np.asarray(x, dtype=float)
    if self.x is None or not np.array_equal(x, self.x):
      lhs = np.vander(x, 4)
      scale = np.sqrt((lhs * lhs).sum(axis=0))
      self.solve = np.linalg.pinv(lhs / scale, rcond=len(x) * np.finfo(float).eps) / scale[:, None]
      self.x = x
    return self.solve @ y


def eval_lat_acc(v_ego, x_curv):
  """
  This function returns a vector with the lateral acceleration based
  for the provided speed `v_ego` evaluated over curvature vector `x_curv`
  """

  def lat_acc(curv):
    a = v_ego**2 * curv
    return a

  return np.vectorize(lat_acc)(x_curv)


def _description_for_state(turn_controller_state):
  if turn_controller_state == VisionTurnControllerState.disabled:
    return 'DISABLED'
  if turn_controller_state == VisionTurnControllerState.entering:
    return 'ENTERING'
  if turn_controller_state == VisionTurnControllerState.turning:
    return 'TURNING'
  if turn_controller_state == VisionTurnControllerState.leaving:
    return 'LEAVING'


class VisionTurnController():
  def __init__(self, CP):
    # self._params = Params()
    self._CP = CP
    self._op_enabled = False
    self._gas_pressed = False
    self._is_enabled = False
    self._last_params_update = 0.
    self._v_cruise_setpoint = 0.
    self._v_ego = 0.
    self._a_ego = 0.
    self._a_target = 0.
    self._v_overshoot = 0.
    self._state = VisionTurnControllerState.disabled
    self._sm = messaging.SubMaster(['lateralPlanExt', 'liveLocationKalman'])
    self._next_log = 0.
    self._freeway = False
    self._p = _PROFILES[False]

    self._reset()

  @property
  def state(self):
    return self._state

  @state.setter
  def state(self, value):
    if value != self._state:
      _debug(f'TVC: TurnVisionController state: {_description_for_state(value)}')
      if value == VisionTurnControllerState.disabled:
        self._reset()
    self._state = value

  @property
  def a_target(self):
    return self._a_target if self.is_active else self._a_ego

  @property
  def v_turn(self):
    if not self.is_active:
      return self._v_cruise_setpoint
    return self._v_overshoot if self._lat_acc_overshoot_ahead \
      else self._v_ego + self._a_target * _NO_OVERSHOOT_TIME_HORIZON

  @property
  def is_active(self):
    return self._state != VisionTurnControllerState.disabled

  @property
  def curve_identified(self):
    """The camera sees a curve that needs slowing for, or the car is in it."""
    return self._state in (VisionTurnControllerState.turning, VisionTurnControllerState.leaving) or \
      (self.is_active and self._lat_acc_overshoot_ahead)

  @property
  def in_turn(self):
    return self._state in (VisionTurnControllerState.turning, VisionTurnControllerState.leaving)

  @property
  def curve_distance(self):
    return 0. if self.in_turn else self._v_overshoot_distance

  @property
  def curve_radius(self):
    return self._v_ego ** 2 / self._max_pred_lat_acc if self._max_pred_lat_acc > 0.1 else 0.

  def _reset(self):
    self._current_lat_acc = 0.
    self._max_v_for_current_curvature = 0.
    self._max_pred_lat_acc = 0.
    self._max_plan_lat_acc = 0.
    self._plan_bend = 0.
    self._curv_history = []
    self._lane_fit = CubicFit()
    self._v_overshoot_distance = 200.
    self._lat_acc_overshoot_ahead = False

  def _update_calculations(self, sm):
    # Get path polynomial aproximation for curvature estimation from model data.
    path_poly = None
    model_data = sm['modelV2']

    # 1. When the probability of lanes is good enough, compute polynomial from lanes as they are way more stable
    # on current mode than drving path.
    if model_data is not None and len(model_data.laneLines) == 4 and len(model_data.laneLines[0].t) == TRAJECTORY_SIZE:
      ll_x = model_data.laneLines[1].x  # left and right ll x is the same
      lll_y = np.array(model_data.laneLines[1].y)
      rll_y = np.array(model_data.laneLines[2].y)
      l_prob = model_data.laneLineProbs[1]
      r_prob = model_data.laneLineProbs[2]
      lll_std = model_data.laneLineStds[1]
      rll_std = model_data.laneLineStds[2]

      # Reduce reliance on lanelines that are too far apart or will be in a few seconds
      width_pts = rll_y - lll_y
      prob_mods = []
      for t_check in [0.0, 1.5, 3.0]:
        width_at_t = interp(t_check * (self._v_ego + 7), ll_x, width_pts)
        prob_mods.append(interp(width_at_t, [4.0, 5.0], [1.0, 0.0]))
      mod = min(prob_mods)
      l_prob *= mod
      r_prob *= mod

      # Reduce reliance on uncertain lanelines
      l_std_mod = interp(lll_std, [.15, .3], [1.0, 0.0])
      r_std_mod = interp(rll_std, [.15, .3], [1.0, 0.0])
      l_prob *= l_std_mod
      r_prob *= r_std_mod

      # Find path from lanes as the average center lane only if min probability on both lanes is above threshold.
      if l_prob > _MIN_LANE_PROB and r_prob > _MIN_LANE_PROB:
        c_y = width_pts / 2 + lll_y
        path_poly = self._lane_fit.fit(ll_x, c_y)

    # 2. If not polynomial derived from lanes, then derive it from compensated driving path with lanes as
    # provided by `lateralPlanner`.
    lat_planner_data = self._sm['lateralPlanExt']
    self._sm.update(0)
    if path_poly is None and lat_planner_data is not None and len(lat_planner_data.dPathWLinesX) > 0 \
        and lat_planner_data.dPathWLinesX[0] > 0:
      path_poly = np.polyfit(lat_planner_data.dPathWLinesX, lat_planner_data.dPathWLinesY, 3)

    # 3. If no polynomial derived from lanes or driving path, then provide a straight line poly.
    if path_poly is None:
      path_poly = np.array([0., 0., 0., 0.])

    current_curvature = abs(
      sm['carState'].steeringAngleDeg * CV.DEG_TO_RAD / (self._CP.steerRatio * self._CP.wheelbase))
    self._current_lat_acc = current_curvature * self._v_ego**2
    # dp - the yaw rate the car really turns at, as the lateral controller uses it; the angle needs the steer ratio
    # and the angle offset right and read 50 % high in a curve
    llk = self._sm['liveLocationKalman']
    if self._v_ego > _MEASURED_MIN_V and self._sm.alive['liveLocationKalman'] and \
        llk.angularVelocityCalibrated.valid and len(llk.angularVelocityCalibrated.value) == 3:
      self._current_lat_acc = abs(llk.angularVelocityCalibrated.value[2]) * self._v_ego
    self._max_v_for_current_curvature = math.sqrt(self._p['a_lat'] / current_curvature) if current_curvature > 0 \
      else V_CRUISE_MAX * CV.KPH_TO_MS

    pred_curvatures = eval_curvature(path_poly, _EVAL_RANGE)

    # dp - a cubic fit over the whole lane smooths a short sharp curve away, the model's own plan keeps it
    self._max_plan_lat_acc = 0.
    if model_data is not None and len(model_data.orientationRate.z) == TRAJECTORY_SIZE and \
        len(model_data.position.x) == TRAJECTORY_SIZE and len(model_data.velocity.x) == TRAJECTORY_SIZE:
      plan_curvatures = np.abs(model_data.orientationRate.z) / np.clip(model_data.velocity.x, 1., None)
      plan_curvatures = np.interp(_EVAL_RANGE, model_data.position.x, plan_curvatures, right=0.)
      self._max_plan_lat_acc = self._v_ego**2 * np.amax(plan_curvatures)
      # the cubic fit bends where a line breaks or kinks, at an island or the mouth of a ring, while the model drives
      # straight on: the lanes may only add a little to the curve the model itself plans
      lane_cap = plan_curvatures * _LANE_OVER_PLAN_FACTOR + _LANE_OVER_PLAN_LAT_ACC / max(self._v_ego, 1.)**2
      pred_curvatures = np.maximum(np.minimum(pred_curvatures, lane_cap), plan_curvatures)
    max_pred_curvature = np.amax(pred_curvatures)

    # dp - see _MIN_BEND and _PERSIST_S
    self._plan_bend = float("inf")
    if model_data is not None and len(model_data.orientation.z) == TRAJECTORY_SIZE and \
        len(model_data.position.x) == TRAJECTORY_SIZE:
      yaw = np.interp(np.concatenate(([0.], _EVAL_RANGE)), model_data.position.x, model_data.orientation.z)
      self._plan_bend = float(np.amax(yaw) - np.amin(yaw))
      if self._plan_bend < _MIN_BEND and self._v_ego**2 * max_pred_curvature < _MIN_BEND_SHARP_LAT_ACC:
        max_pred_curvature = 0.
    now = time.monotonic()
    self._curv_history = [h for h in self._curv_history if now - h[0] <= _PERSIST_S] + [(now, max_pred_curvature)]
    seen_long_enough = now - self._curv_history[0][0] >= _PERSIST_S - 0.06  # a planner step of slack
    max_pred_curvature = min(h[1] for h in self._curv_history) if seen_long_enough else 0.
    self._max_pred_lat_acc = self._v_ego**2 * max_pred_curvature

    max_curvature_for_vego = self._p['a_lat'] / max(self._v_ego, 0.1)**2
    lat_acc_overshoot_idxs = np.nonzero(pred_curvatures >= max_curvature_for_vego)[0]
    self._lat_acc_overshoot_ahead = len(lat_acc_overshoot_idxs) > 0 and max_pred_curvature >= max_curvature_for_vego

    if self._lat_acc_overshoot_ahead:
      self._v_overshoot = min(math.sqrt(self._p['a_lat'] / max_pred_curvature), self._v_cruise_setpoint)
      self._v_overshoot_distance = max(lat_acc_overshoot_idxs[0] * _EVAL_STEP + _EVAL_START, _EVAL_STEP)
      _debug(f'TVC: High LatAcc. Dist: {self._v_overshoot_distance:.2f}, v: {self._v_overshoot * CV.MS_TO_KPH:.2f}')

  def _state_transition(self):
    # In any case, if system is disabled or the feature is disabeld or gas is pressed, disable.
    if not self._op_enabled or not self._is_enabled or self._gas_pressed:
      self.state = VisionTurnControllerState.disabled
      return

    # DISABLED
    if self.state == VisionTurnControllerState.disabled:
      # Do not enter a turn control cycle if speed is low.
      if self._v_ego <= _MIN_V:
        pass
      # If substantial lateral acceleration is predicted ahead, then move to Entering turn state.
      elif self._max_pred_lat_acc >= self._p['entering']:
        self.state = VisionTurnControllerState.entering
    # ENTERING
    elif self.state == VisionTurnControllerState.entering:
      # Transition to Turning if current lateral acceleration is over the threshold.
      if self._current_lat_acc >= self._p['turning']:
        self.state = VisionTurnControllerState.turning
      # Abort if the predicted lateral acceleration drops
      elif self._max_pred_lat_acc < self._p['abort']:
        self.state = VisionTurnControllerState.disabled
    # TURNING
    elif self.state == VisionTurnControllerState.turning:
      # Transition to Leaving if current lateral acceleration drops drops below threshold.
      if self._current_lat_acc <= self._p['leaving']:
        self.state = VisionTurnControllerState.leaving
    # LEAVING
    elif self.state == VisionTurnControllerState.leaving:
      # Transition back to Turning if current lateral acceleration goes back over the threshold.
      if self._current_lat_acc >= self._p['turning']:
        self.state = VisionTurnControllerState.turning
      # Finish if current lateral acceleration goes below threshold.
      elif self._current_lat_acc < self._p['finish']:
        self.state = VisionTurnControllerState.disabled

  def _update_solution(self):
    # DISABLED
    if self.state == VisionTurnControllerState.disabled:
      # when not overshooting, calculate v_turn as the speed at the prediction horizon when following
      # the smooth deceleration.
      a_target = self._a_ego
    # ENTERING
    elif self.state == VisionTurnControllerState.entering:
      # when not overshooting, target a smooth deceleration in preparation for a sharp turn to come.
      a_target = interp(self._max_pred_lat_acc, _ENTERING_SMOOTH_DECEL_BP, _ENTERING_SMOOTH_DECEL_V)
      if self._lat_acc_overshoot_ahead:
        # when overshooting, target the acceleration needed to achieve the overshoot speed at
        # the required distance
        a_target = min((self._v_overshoot**2 - self._v_ego**2) / (2 * self._v_overshoot_distance), a_target)
      _debug(f'TVC Entering: Overshooting: {self._lat_acc_overshoot_ahead}')
      _debug(f'    Decel: {a_target:.2f}, target v: {self.v_turn * CV.MS_TO_KPH}')
    # TURNING
    elif self.state == VisionTurnControllerState.turning:
      # When turning we provide a target acceleration that is confortable for the lateral accelearation felt.
      a_target = interp(self._current_lat_acc, self._p['turning_bp'], self._p['turning_v'])
    # LEAVING
    elif self.state == VisionTurnControllerState.leaving:
      # When leaving we provide a confortable acceleration to regain speed.
      a_target = _LEAVING_ACC

    # update solution values.
    self._a_target = a_target

  def update(self, enabled, v_ego, a_ego, v_cruise_setpoint, sm):
    self._op_enabled = enabled
    self._gas_pressed = sm['carState'].gasPressed
    self._v_ego = v_ego
    self._a_ego = a_ego
    self._v_cruise_setpoint = v_cruise_setpoint

    # self._update_params()
    self._update_calculations(sm)
    self._state_transition()
    self._update_solution()

    now = time.monotonic()
    if self.is_active and now >= self._next_log:
      self._next_log = now + _LOG_PERIOD_S
      cloudlog.event("vision_turn", state=_description_for_state(self.state), v_ego_kph=round(v_ego * CV.MS_TO_KPH, 1),
                     v_turn_kph=round(self.v_turn * CV.MS_TO_KPH, 1), a_target=round(self._a_target, 2),
                     pred_lat_acc=round(self._max_pred_lat_acc, 2), plan_lat_acc=round(self._max_plan_lat_acc, 2),
                     lat_acc=round(self._current_lat_acc, 2), overshoot=self._lat_acc_overshoot_ahead,
                     bend_deg=round(math.degrees(min(self._plan_bend, 3.)), 1),
                     distance=round(self._v_overshoot_distance))

  def set_enabled(self, enabled):
    self._is_enabled = enabled

  def set_freeway(self, freeway):
    # never in the middle of a curve, the levels would jump
    if freeway != self._freeway and not self.is_active:
      self._freeway = freeway
      self._p = _PROFILES[freeway]
      cloudlog.event("vision_turn_profile", freeway=freeway)

  @property
  def freeway(self):
    return self._freeway
