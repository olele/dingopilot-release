#!/usr/bin/env python3
import math
from collections import deque
import numpy as np
from openpilot.common.numpy_fast import clip, interp
from openpilot.common.params import Params
from cereal import log

import cereal.messaging as messaging
from openpilot.common.conversions import Conversions as CV
from openpilot.common.filter_simple import FirstOrderFilter
from openpilot.common.realtime import DT_MDL
from openpilot.selfdrive.hybrid_modeld.constants import ModelConstants
from openpilot.selfdrive.car.interfaces import ACCEL_MIN, ACCEL_MAX
from openpilot.selfdrive.controls.lib.dp_roundabout import RoundaboutController
from openpilot.selfdrive.controls.lib.dp_map_turn import MapTurnController
from openpilot.selfdrive.controls.lib.dp_turn_fusion import TurnFusion
from openpilot.selfdrive.controls.lib.dp_speed_limit import SpeedLimitResolver
from openpilot.selfdrive.controls.lib.longcontrol import LongCtrlState
from openpilot.selfdrive.controls.lib.longitudinal_mpc_lib.long_mpc import LongitudinalMpc
from openpilot.selfdrive.controls.lib.longitudinal_mpc_lib.long_mpc import T_IDXS as T_IDXS_MPC
from openpilot.selfdrive.controls.lib.drive_helpers import V_CRUISE_MAX, CONTROL_N, get_speed_error
from openpilot.system.swaglog import cloudlog

from openpilot.selfdrive.controls.lib.vision_turn_controller import VisionTurnController
from openpilot.selfdrive.controls.lib.accel_controller import AccelController
from openpilot.selfdrive.controls.lib.dynamic_endtoend_controller import DynamicEndtoEndController

LON_MPC_STEP = 0.2  # first step is 0.2s
A_CRUISE_MIN = -1.2
A_CRUISE_MAX_VALS = [1.6, 1.2, 0.8, 0.6]
A_CRUISE_MAX_BP = [0., 10.0, 25., 40.]

# Lookup table for turns
_A_TOTAL_MAX_V = [1.7, 3.2]
_A_TOTAL_MAX_BP = [20., 40.]


def get_max_accel(v_ego):
  return interp(v_ego, A_CRUISE_MAX_BP, A_CRUISE_MAX_VALS)


def limit_accel_in_turns(v_ego, angle_steers, a_target, CP):
  """
  This function returns a limited long acceleration allowed, depending on the existing lateral acceleration
  this should avoid accelerating when losing the target in turns
  """

  # FIXME: This function to calculate lateral accel is incorrect and should use the VehicleModel
  # The lookup table for turns should also be updated if we do this
  a_total_max = interp(v_ego, _A_TOTAL_MAX_BP, _A_TOTAL_MAX_V)
  a_y = v_ego ** 2 * angle_steers * CV.DEG_TO_RAD / (CP.steerRatio * CP.wheelbase)
  a_x_allowed = math.sqrt(max(a_total_max ** 2 - a_y ** 2, 0.))

  return [a_target[0], min(a_target[1], a_x_allowed)]


DECEL_LOG_ACCEL = -1.0  # m/s^2, a plan braking harder than this is logged with what asks for it
# a hard brake is logged with the seconds before it: the decel log only starts at -1, it can not tell why the car
# was still closing on a slower car at 26 m before braking at -3.6 (Belmore Rd, 2026-11-11)
HARD_BRAKE_LOG_ACCEL = -2.0  # m/s^2
BRAKE_HISTORY_S = 10.
DRIVER_BRAKE_ENGAGED_FRAMES = 20  # the brake itself disengages, so engaged within the last second counts
BRAKE_HISTORY_EVERY = 5  # frames, 4 samples a second
# the mpc approaches a lower cruise speed like a car ahead slowing down: 55 to 45 km/h took 5.6 s and the first
# second hardly braked, a curve was over before the car got to its speed. Under a curve or roundabout limit the
# accel is capped at the rate the limit falls, plus what closes the gap to it in about this time. Following
# the rate keeps the car on the planned profile: without it the car trailed a falling limit by 5 km/h and had to
# brake hardest at the end. The mpc still brakes harder for a lead
CURVE_DECEL_T = 2.5  # s
CURVE_DECEL_MARGIN = 0.3  # m/s, closer than this the mpc alone settles it
CURVE_SLOPE_FILTER = 0.1  # per planner step, the limit moves in steps of the controllers' updates
CURVE_SLOPE_MIN = -1.2  # m/s^2
SLOW_ROAD_LIMIT_KPH = 60  # the rate is followed up to this road limit only, see curve_follow
# braking no car ahead asks for, the model slowing for a ramp or a light, a curve or a ring, stays a firm touch
# of the brake: leaving the freeway the model braked at -3.3 with nothing ahead, a car behind could not expect it.
# A car ahead, from the radar or the camera, keeps the full range
NON_LEAD_ACCEL_MIN = -1.5  # m/s^2
# except when the model plans to stop, a red light must be made: -1.5 from 80 km/h takes 165 m and the model sees a
# light at 100-120 m, it braked into the cap at 22:33 and 22:34 on 2026-11-09. -2.5 stops from 80 in 99 m and is
# still no emergency stop: the -3.2 that made the cap came at 63 km/h on an off-ramp, it would stay at -2.5.
# Below 90 km/h, 80 km/h roads have lights, freeways do not
MODEL_STOP_ACCEL_MIN = -2.5  # m/s^2
MODEL_STOP_MAX_V = 90. * CV.KPH_TO_MS
# above a road limit, downhill, the mpc planned from the car's speed and asked for -0.1, the car kept 2 km/h over:
# while the limit sets the speed the gap is closed like a curve's, gently. Not after the gas: no braking back
SPEED_LIMIT_DECEL_T = 2.5  # s
SPEED_LIMIT_DECEL_MIN = -0.8  # m/s^2


class LongitudinalPlanner:
  def __init__(self, CP, init_v=0.0, init_a=0.0, dt=DT_MDL):
    self.speed_limit = SpeedLimitResolver()
    # mapd
    self.cruise_source = 'cruise'
    self.curve_v = None  # the curve or roundabout speed the planner brakes to, None for the driver's own or none
    self.curve_v_prev = None
    self.curve_slope = 0.  # m/s^2, how fast that speed falls
    # only on roads limited to 60 km/h or less. On a freeway only the camera slows for its curves there, and while it has no speed for the curve yet its
    # target is the car's own speed less a little. That falls as fast as the car brakes, following the rate fed on
    # itself and -0.2 asked became -1.2, at every curve of the M1 (2026-11-16). The mpc alone settles it there, as
    # it did before the rate was followed
    self.curve_follow = True
    self.decel_frames = 0
    self.brake_history = deque(maxlen=int(BRAKE_HISTORY_S / (DT_MDL * BRAKE_HISTORY_EVERY)))
    self.history_frame = 0
    self.hard_brake_logged = False
    self.enabled_frame = -10000
    self.driver_brake_prev = False
    self.vision_turn_controller = VisionTurnController(CP)
    self.roundabout_controller = RoundaboutController()
    self.map_turn_controller = MapTurnController(CP)
    self.turn_fusion = TurnFusion()
    self.model_stop = False  # the model plans to stop, its braking is not capped
    self.accel_controller = AccelController()
    self.dynamic_endtoend_controller = DynamicEndtoEndController()

    self.CP = CP
    self.mpc = LongitudinalMpc()
    self.fcw = False
    self.dt = dt

    self.a_desired = init_a
    self.v_desired_filter = FirstOrderFilter(init_v, 2.0, self.dt)
    self.v_model_error = 0.0

    self.v_desired_trajectory = np.zeros(CONTROL_N)
    self.a_desired_trajectory = np.zeros(CONTROL_N)
    self.j_desired_trajectory = np.zeros(CONTROL_N)
    self.solverExecutionTime = 0.0
    self.params = Params()
    self.param_read_counter = 0
    self.read_param()
    self.personality = log.LongitudinalPersonality.standard
    self.dp_long_use_df_tune = False
    self.dp_long_use_df_tune_active = False
    self.dp_long_use_krkeegen_tune = False
    self.dp_long_use_krkeegen_tune_active = False

  def read_param(self):
    try:
      self.personality = int(self.params.get('LongitudinalPersonality'))
    except (ValueError, TypeError):
      self.personality = log.LongitudinalPersonality.standard

    self.dp_long_use_df_tune = self.params.get_bool('dp_long_use_df_tune')
    self.dp_long_use_krkeegen_tune = self.params.get_bool('dp_long_use_krkeegen_tune')

  @staticmethod
  def parse_model(model_msg, model_error, v_ego, taco=False):
    if (len(model_msg.position.x) == 33 and
      len(model_msg.velocity.x) == 33 and
      len(model_msg.acceleration.x) == 33):
      x = np.interp(T_IDXS_MPC, ModelConstants.T_IDXS, model_msg.position.x) - model_error * T_IDXS_MPC
      v = np.interp(T_IDXS_MPC, ModelConstants.T_IDXS, model_msg.velocity.x) - model_error
      a = np.interp(T_IDXS_MPC, ModelConstants.T_IDXS, model_msg.acceleration.x)
      j = np.zeros(len(T_IDXS_MPC))
    else:
      x = np.zeros(len(T_IDXS_MPC))
      v = np.zeros(len(T_IDXS_MPC))
      a = np.zeros(len(T_IDXS_MPC))
      j = np.zeros(len(T_IDXS_MPC))

    # rick - taco tune
    if taco:
      max_lat_accel = interp(v_ego, [5, 10, 20], [1.5, 2.0, 3.0])
      curvatures = np.interp(T_IDXS_MPC, ModelConstants.T_IDXS, model_msg.orientationRate.z) / np.clip(v, 0.3, 100.0)
      max_v = np.sqrt(max_lat_accel / (np.abs(curvatures) + 1e-3)) - 2.0
      v = np.minimum(max_v, v)
    return x, v, a, j

  def update(self, sm):
    if self.param_read_counter % 50 == 0:
      self.read_param()

    if self.param_read_counter % 100 == 0:
      self.accel_controller.set_profile(self.params.get("dp_long_accel_profile", encoding='utf-8'))
      self.vision_turn_controller.set_enabled(self.params.get_bool("dp_mapd_vision_turn_control"))
      # one switch for both: the map only adds the curves the camera can not see yet
      self.map_turn_controller.set_enabled(self.params.get_bool("dp_mapd_vision_turn_control"))
      self.dynamic_endtoend_controller.set_enabled(self.params.get_bool("dp_long_de2e"))

    self.param_read_counter += 1
    if self.dynamic_endtoend_controller.is_enabled():
      self.dynamic_endtoend_controller.set_mpc_fcw_crash_cnt(self.mpc.crash_cnt)
      self.mpc.mode = self.dynamic_endtoend_controller.get_mpc_mode(self.CP.radarUnavailable, sm['carState'], sm['radarState'].leadOne, sm['modelV2'], sm['controlsState'])
    else:
      self.mpc.mode = 'blended' if sm['controlsState'].experimentalMode else 'acc'

    v_ego = sm['carState'].vEgo
    v_cruise_kph = min(sm['controlsState'].vCruise, V_CRUISE_MAX)
    v_cruise_kph = self.speed_limit.apply(v_cruise_kph, v_ego, sm['controlsState'].vCruise <= V_CRUISE_MAX,
                                          sm['carState'].gasPressed, self.mpc.mode, sm['radarState'].leadOne.status,
                                          sm['controlsState'].vCruiseCluster)
    v_cruise = v_cruise_kph * CV.KPH_TO_MS

    long_control_off = sm['controlsState'].longControlState == LongCtrlState.off
    force_slow_decel = sm['controlsState'].forceDecel

    # Reset current state when not engaged, or user is controlling the speed
    reset_state = long_control_off if self.CP.openpilotLongitudinalControl else not sm['controlsState'].enabled

    # No change cost when user is controlling the speed, or when standstill
    prev_accel_constraint = not (reset_state or sm['carState'].standstill)

    if self.mpc.mode == 'acc':
      accel_limits = [A_CRUISE_MIN, get_max_accel(v_ego)]
    else:
      accel_limits = [ACCEL_MIN, ACCEL_MAX]

    # dp - override accel using dp_long_accel_profile, only the upper limit: the profiles must not reduce braking
    accel_limits[1] = self.accel_controller.get_accel_limits(v_ego, accel_limits)[1]

    if self.mpc.mode == 'acc':
      accel_limits_turns = limit_accel_in_turns(v_ego, sm['carState'].steeringAngleDeg, accel_limits, self.CP)
    else:
      accel_limits_turns = list(accel_limits)

    if reset_state:
      self.v_desired_filter.x = v_ego
      # Clip aEgo to cruise limits to prevent large accelerations when becoming active
      self.a_desired = clip(sm['carState'].aEgo, accel_limits[0], accel_limits[1])

    # Prevent divergence, smooth in current v_ego
    self.v_desired_filter.x = max(0.0, self.v_desired_filter.update(v_ego))
    # Compute model v_ego error
    self.v_model_error = get_speed_error(sm['modelV2'], v_ego)

    # Get acceleration and active solutions for custom long mpc.
    self.cruise_source, a_min_sol, v_cruise_sol = self.cruise_solutions(not reset_state, self.v_desired_filter.x,
                                                                        self.a_desired, v_cruise, sm)
    if force_slow_decel:
      v_cruise_sol = 0.0
    self.update_curve_slope()
    gap = v_ego - self.curve_v if self.curve_v is not None else 0.
    if self.curve_v is not None and self.curve_follow and not force_slow_decel and (gap > CURVE_DECEL_MARGIN or (self.curve_slope < 0. and gap > -CURVE_DECEL_MARGIN)):
      # the rate counts fully once the car is at the limit, not when it is already below: there it only overshot
      a_curve = interp(gap, [-CURVE_DECEL_MARGIN, 0.5], [0., 1.]) * self.curve_slope - max(gap, 0.) / CURVE_DECEL_T
      accel_limits_turns[1] = min(accel_limits_turns[1], max(a_curve, A_CRUISE_MIN))
    if self.speed_limit.limiting and not force_slow_decel and v_ego - v_cruise > CURVE_DECEL_MARGIN:
      accel_limits_turns[1] = min(accel_limits_turns[1], max(-(v_ego - v_cruise) / SPEED_LIMIT_DECEL_T, SPEED_LIMIT_DECEL_MIN))
    # clip limits, cannot init MPC outside of bounds
    accel_limits_turns[0] = min(accel_limits_turns[0], self.a_desired + 0.05, a_min_sol)
    accel_limits_turns[1] = max(accel_limits_turns[1], self.a_desired - 0.05)

    self.mpc.set_weights(prev_accel_constraint, personality=self.personality)
    self.mpc.set_accel_limits(accel_limits_turns[0], accel_limits_turns[1])
    self.mpc.set_cur_state(self.v_desired_filter.x, self.a_desired)
    x, v, a, j = self.parse_model(sm['modelV2'], self.v_model_error, v_ego, taco=True)
    self.dp_long_use_krkeegen_tune_active = self.dp_long_use_krkeegen_tune and v_ego <= 7.5
    self.dp_long_use_df_tune_active = self.dp_long_use_df_tune and sm['radarState'].leadOne.status
    self.mpc.update(sm['radarState'], v_cruise_sol, x, v, a, j, personality=self.personality, use_df_tune=self.dp_long_use_df_tune_active, use_krkeegen_tune=self.dp_long_use_krkeegen_tune_active)

    self.v_desired_trajectory_full = np.interp(ModelConstants.T_IDXS, T_IDXS_MPC, self.mpc.v_solution)
    self.a_desired_trajectory_full = np.interp(ModelConstants.T_IDXS, T_IDXS_MPC, self.mpc.a_solution)
    self.v_desired_trajectory = self.v_desired_trajectory_full[:CONTROL_N]
    self.a_desired_trajectory = self.a_desired_trajectory_full[:CONTROL_N]
    self.j_desired_trajectory = np.interp(ModelConstants.T_IDXS[:CONTROL_N], T_IDXS_MPC[:-1], self.mpc.j_solution)

    # TODO counter is only needed because radar is glitchy, remove once radar is gone
    self.fcw = self.mpc.crash_cnt > 2 and not sm['carState'].standstill
    lead = sm['radarState'].leadOne.status or sm['radarState'].leadTwo.status
    self.model_stop = self.mpc.mode == 'blended' and self.mpc.source == 'e2e' and v_ego < MODEL_STOP_MAX_V and \
                      self.dynamic_endtoend_controller.model_stopping(sm['modelV2'], v_ego)
    if not lead and not self.fcw:
      self.a_desired_trajectory = np.maximum(self.a_desired_trajectory,
                                             MODEL_STOP_ACCEL_MIN if self.model_stop else NON_LEAD_ACCEL_MIN)
    if self.fcw:
      cloudlog.info("FCW triggered")

    # Interpolate 0.05 seconds and save as starting point for next iteration
    a_prev = self.a_desired
    self.a_desired = float(interp(self.dt, ModelConstants.T_IDXS[:CONTROL_N], self.a_desired_trajectory))
    self.v_desired_filter.x = self.v_desired_filter.x + self.dt * (self.a_desired + a_prev) / 2.0

    self.log_decel(sm, v_cruise, v_cruise_sol, reset_state)

  def update_curve_slope(self):
    if self.curve_v is None or self.curve_v_prev is None:
      self.curve_slope = 0.
    else:
      slope = min(max((self.curve_v - self.curve_v_prev) / self.dt, CURVE_SLOPE_MIN), 0.)
      self.curve_slope += CURVE_SLOPE_FILTER * (slope - self.curve_slope)
    self.curve_v_prev = self.curve_v

  def log_decel(self, sm, v_cruise, v_cruise_sol, reset_state):
    """Who is slowing the car, whenever the plan brakes harder than DECEL_LOG_ACCEL, twice a second while it lasts."""
    a_plan = min(self.a_desired_trajectory[:CONTROL_N // 2])
    braking = not reset_state and a_plan < DECEL_LOG_ACCEL
    self.decel_frames = self.decel_frames + 1 if braking else 0
    self.log_brake_history(sm, a_plan, reset_state)
    if self.decel_frames == 0 or (self.decel_frames - 1) % 10 != 0:
      return
    lead = sm['radarState'].leadOne
    model_v = sm['modelV2'].velocity.x
    cloudlog.event("decel", onset=self.decel_frames == 1, v_kph=round(sm['carState'].vEgo * CV.MS_TO_KPH, 1),
                   a_plan=round(min(self.a_desired_trajectory[:CONTROL_N // 2]), 2), a_ego=round(sm['carState'].aEgo, 2),
                   mode=self.mpc.mode, mpc_source=self.mpc.source, model_stop=self.model_stop, cruise_source=self.cruise_source,
                   set_kph=round(v_cruise * CV.MS_TO_KPH, 1), target_kph=round(min(v_cruise_sol, 99.) * CV.MS_TO_KPH, 1),
                   lead=bool(lead.status), lead_d=round(lead.dRel, 1), lead_v_kph=round((sm['carState'].vEgo + lead.vRel) * CV.MS_TO_KPH, 1),
                   lead_a=round(lead.aLeadK, 2), lead_radar=bool(lead.radar), lead_prob=round(lead.modelProb, 2),
                   model_v3s_kph=round(model_v[min(len(model_v) - 1, 18)] * CV.MS_TO_KPH, 1) if len(model_v) else -1.,
                   gas=bool(sm['carState'].gasPressed), brake=bool(sm['carState'].brakePressed))

  def log_brake_history(self, sm, a_plan, reset_state):
    """The last seconds of following, written once when the plan first brakes harder than HARD_BRAKE_LOG_ACCEL in a
       braking. Each sample: seconds before the brake, speed, plan and car accel, the lead's distance, speed, accel,
       whether it is there and from the radar, the mode and the mpc source."""
    self.history_frame += 1
    if self.history_frame % BRAKE_HISTORY_EVERY == 0:
      cs, lead = sm['carState'], sm['radarState'].leadOne
      self.brake_history.append((round(self.history_frame * DT_MDL, 2), round(cs.vEgo * CV.MS_TO_KPH, 1), round(a_plan, 2),
                                 round(cs.aEgo, 2), int(lead.status), round(lead.dRel, 1),
                                 round((cs.vEgo + lead.vRel) * CV.MS_TO_KPH, 1), round(lead.aLeadK, 2), int(lead.radar),
                                 self.mpc.mode[0] + ':' + self.mpc.source, int(cs.gasPressed or cs.brakePressed)))
    if self.decel_frames == 0:
      self.hard_brake_logged = False
    elif not self.hard_brake_logged and not reset_state and a_plan < HARD_BRAKE_LOG_ACCEL:
      self.hard_brake_logged = True
      now = self.history_frame * DT_MDL
      cloudlog.event("brake_history", a_plan=round(a_plan, 2), personality=int(self.personality),
                     fields="t v a_plan a_ego lead d lead_v lead_a radar mode_src pedal",
                     samples=[(round(x[0] - now, 2),) + x[1:] for x in self.brake_history])
    # the same seconds when the driver brakes out of an engaged system; radard writes what was in front as driver_brake
    if sm['controlsState'].enabled:
      self.enabled_frame = self.history_frame
    driver_brake = sm['carState'].brakePressed
    if driver_brake and not self.driver_brake_prev and self.history_frame - self.enabled_frame <= DRIVER_BRAKE_ENGAGED_FRAMES \
       and sm['carState'].vEgo > 2.:
      now = self.history_frame * DT_MDL
      cloudlog.event("driver_brake_plan", a_plan=round(a_plan, 2), personality=int(self.personality), mode=self.mpc.mode,
                     mpc_source=self.mpc.source, cruise_source=self.cruise_source,
                     fields="t v a_plan a_ego lead d lead_v lead_a radar mode_src pedal",
                     samples=[(round(x[0] - now, 2),) + x[1:] for x in self.brake_history])
    self.driver_brake_prev = driver_brake

  def publish(self, sm, pm):
    plan_send = messaging.new_message('longitudinalPlan')

    plan_send.valid = sm.all_checks(service_list=['carState', 'controlsState'])

    longitudinalPlan = plan_send.longitudinalPlan
    longitudinalPlan.modelMonoTime = sm.logMonoTime['modelV2']
    longitudinalPlan.processingDelay = (plan_send.logMonoTime / 1e9) - sm.logMonoTime['modelV2']

    longitudinalPlan.speeds = self.v_desired_trajectory.tolist()
    longitudinalPlan.accels = self.a_desired_trajectory.tolist()
    longitudinalPlan.jerks = self.j_desired_trajectory.tolist()

    longitudinalPlan.hasLead = sm['radarState'].leadOne.status
    longitudinalPlan.longitudinalPlanSource = self.mpc.source
    longitudinalPlan.fcw = self.fcw

    longitudinalPlan.solverExecutionTime = self.mpc.solve_time
    longitudinalPlan.personality = self.personality

    pm.send('longitudinalPlan', plan_send)

    # dp - extension
    plan_ext_send = messaging.new_message('longitudinalPlanExt')

    longitudinalPlanExt = plan_ext_send.longitudinalPlanExt

    longitudinalPlanExt.visionTurnControllerState = self.vision_turn_controller.state
    longitudinalPlanExt.visionTurnSpeed = float(self.vision_turn_controller.v_turn)

    longitudinalPlanExt.dpE2EIsBlended = self.mpc.mode == 'blended'

    longitudinalPlanExt.longitudinalPlanExtSource = self.mpc.source if self.mpc.source != 'cruise' else self.cruise_source
    pm.send('longitudinalPlanExt', plan_ext_send)

  # mapd
  def cruise_solutions(self, enabled, v_ego, a_ego, v_cruise, sm):
    # Update controllers, the map first: it says whether the car is on a freeway
    self.map_turn_controller.update(enabled, sm['carState'].vEgo, v_cruise, sm['carState'].gasPressed,
                                    sm['carState'].steeringAngleDeg)
    self.vision_turn_controller.set_freeway(self.map_turn_controller.freeway)
    self.vision_turn_controller.update(enabled, v_ego, a_ego, v_cruise, sm)
    self.roundabout_controller.update(enabled, sm['carState'].vEgo, v_cruise, sm['carState'].gasPressed,
                                      sm['carState'].brakePressed, sm['carState'].steeringAngleDeg)

    # Pick solution with lowest velocity target.
    a_solutions = {'cruise': float("inf")}
    v_solutions = {'cruise': v_cruise}

    # the camera and the map together give one curve speed, or the driver's own in a curve, see TurnFusion
    turn = self.turn_fusion.update(self.vision_turn_controller, self.map_turn_controller, self.roundabout_controller,
                                   sm['controlsState'].enabled, v_ego, v_cruise, sm['carState'].gasPressed)
    if turn is not None:
      a_solutions['turn'], v_solutions['turn'] = turn[1], turn[2]

    # the driver's speed in a roundabout replaces its target too
    if self.roundabout_controller.is_active and (turn is None or turn[0] != 'hold'):
      a_solutions['roundabout'] = self.roundabout_controller.a_target
      v_solutions['roundabout'] = self.roundabout_controller.v_target

    source = min(v_solutions, key=v_solutions.get)
    self.curve_v = v_solutions[source] if source == 'roundabout' or (source == 'turn' and turn[0] != 'hold') else None
    # the rate is followed on slow roads only, by the limit from the sign or the map, everywhere else the mpc
    # settles a curve as it did before (the user, 2026-11-16). A road without a known limit goes by the set speed.
    # A ring keeps its profile: there is one at the end of an off-ramp and on 70-80 roads
    limit_kph = self.speed_limit.road_limit()[0]
    slow_road = not self.map_turn_controller.freeway and \
      (limit_kph <= SLOW_ROAD_LIMIT_KPH if limit_kph > 0 else v_cruise * CV.MS_TO_KPH < SLOW_ROAD_LIMIT_KPH + 10.)
    self.curve_follow = source == 'roundabout' or slow_road

    # the published source is a capnp enum, a roundabout is reported as a turn
    return 'turn' if source == 'roundabout' else source, a_solutions[source], v_solutions[source]
