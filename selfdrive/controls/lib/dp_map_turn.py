import math
import os
import time

from openpilot.common.conversions import Conversions as CV
from openpilot.selfdrive.controls.lib import dp_curve_profile
from openpilot.selfdrive.controls.lib.vision_turn_controller import A_LAT_CAR_MAX
from openpilot.system.swaglog import cloudlog

# from mapd: "<gps accuracy> <osm highway type of the road the car is on>" on the first line, then
# "<start> <end> <max curvature>" for every curve ahead, distances in m from the position of the last fix
MAP_PATH = "/dev/shm/dp_map_turn"
ON_PATH = "/data/dp_map_turn"  # "0" when the driver turned map curves off in the settings, the camera and rings stay
ON_READ_PERIOD_S = 1.

REACH_S = 2.  # s, the curve speed is reached this long before the curve, the planner follows the limit closely
RECOVER_ACCEL = 0.8  # m/s^2, from the car's speed: after a curve the limit never holds the car back
MAX_DROP = 1.0  # m/s^2, a curve the map reports late never asks for a sudden slowdown, the camera handles it
MIN_RADIUS_M = 25.  # a sharper bend on the map is a junction or a drawing error, the camera handles those
MIN_SPEED = 20. * CV.KPH_TO_MS  # a wrong map must never slow the car below this on its own, 30 was too fast for r 38 m
MAX_ACCURACY_M = 15.
MAP_STALE_S = 5.  # the wheels carry the position this long without a new good fix
FREEWAY_TYPES = ("motorway", "motorway_link")  # their curves are left to the camera, as before the map was used
FREEWAY_KEEP_S = 30.  # the road type outlives a short gps gap, a tunnel or a bridge
# a map that puts the car on another road, a service road next to it or a wrong turn at a junction, slows the
# car for curves that are not there. Every clear curve passed is checked against the steering: one the car
# drove straight through counts against the map, two in a row stop it for a while
CHECK_MIN_CURV = 1. / 150.  # curves sharper than this are clear enough to check
CHECK_MARGIN_M = 15.  # this far inside the curve at each end, the gps and the map drawing are not that exact
CHECK_MIN_S = 2.  # driven inside for at least this long
CHECK_STRAIGHT_RATIO = 0.3  # the car turned less than this part of the map curve: it was not on it
SUSPEND_AFTER = 2
SUSPEND_S = 600.
IN_CURVE_M = 30.  # a curve this close counts as entered, for holding the driver's speed
# a real curve is on the map a kilometre ahead. One that first shows up when the car is in it or right before it
# comes from a route mapd just rebuilt around the car, its spline bends at the start: -7 m R32 on a 24 degree bend,
# -3 m R80 out of a ring. Only curves first seen at least this far ahead are used, the camera handles the rest
FIRST_SEEN_M = 30.
SAME_CURVE_M = 25.  # gps and route changes move a curve on the map this much between reads
READ_PERIOD_S = 0.25
TRACE_PERIOD_S = 1.


def curve_speed(curv):
  return max(math.sqrt(A_LAT_CAR_MAX / max(curv, 1e-4)), MIN_SPEED)


def allowed_speed(v_curve, start, v_cruise):
  return dp_curve_profile.allowed_speed(v_curve, start, REACH_S, dp_curve_profile.decel_for(v_cruise, v_curve))


def read_map(path=MAP_PATH):
  """Returns (mtime, accuracy, highway type, [[start, end, curvature], ...]), None when mapd is not reporting."""
  try:
    mtime = os.path.getmtime(path)
    if abs(time.time() - mtime) > MAP_STALE_S:  # abs: the wall clock can jump when the gps sets it
      return None
    with open(path) as f:
      lines = f.read().split("\n")
    sections = [[float(x) for x in line.split()] for line in lines[1:] if line.strip()]
    head = lines[0].split()
    return mtime, float(head[0]), head[1] if len(head) > 1 else "unknown", \
      [s for s in sections if len(s) == 3 and s[2] <= 1. / MIN_RADIUS_M]
  except (OSError, ValueError, IndexError):
    return None


class MapTurnController:
  """Slows down for the curves on the map ahead, long before the camera can see them, at the speed the car can
     steer through. Its own solution in the planner next to the vision one, which still handles what the map
     gets wrong. It can only ever lower the cruise speed, and any failure leaves the planner as if it was not here."""

  def __init__(self, CP=None, map_path=MAP_PATH, on_path=ON_PATH):
    self.CP = CP
    self.map_path = map_path
    self.on_path = on_path
    self.map_on = True
    self.next_on_read = 0.
    self.enabled = False
    self.failed = False
    self.next_read = 0.
    self.next_trace = 0.
    self.last_t = None
    self.map_mtime = None
    self.map_t = 0.
    self.accuracy = 99.
    self.sections = []
    self.curve = None  # the section that sets the limit
    self.limit_curve = None  # the same, only while it limits, for the screen
    self.slowing = False
    self.decel = 0.  # m/s^2, of the curve setting the limit
    self.v_limit = float("inf")
    self.v_cruise = float("inf")
    self.controlling = False
    self.freeway = False
    self.freeway_t = -1e9
    self.check = None  # [map curvature, time inside, most the car turned] for the curve being passed
    self.mismatches = 0
    self.suspended_until = -1e9
    self.odometer = 0.  # m driven, places curves on the road between reads
    self.known = []  # odometer positions of the starts of curves first seen far enough ahead

  @property
  def is_active(self):
    return self.v_limit != float("inf")

  @property
  def a_target(self):
    return -self.decel

  @property
  def v_target(self):
    return self.v_limit

  def needs_slowing(self, s):
    # the map marks every bend tighter than 500 m, most of them do not matter at the set speed
    return curve_speed(s[2]) < self.v_cruise

  @property
  def in_curve(self):
    """The car is in, or just before, a curve on the map that is slower than the set speed."""
    return self.map_on and not self.freeway and any(s[0] <= IN_CURVE_M and s[1] > 0. and self.needs_slowing(s) for s in self.sections)

  def curve_end(self):
    """Distance to the end of the curve the car is in, 0 when it is in none."""
    if self.freeway or not self.map_on:
      return 0.
    return min((s[1] for s in self.sections if s[0] <= IN_CURVE_M and s[1] > 0. and self.needs_slowing(s)), default=0.)

  def beyond(self, distance):
    """(speed allowed now, section) for the slowest of the curves that start further than `distance`."""
    if not self.controlling:
      return float("inf"), None
    return min(((allowed_speed(curve_speed(s[2]), s[0], self.v_cruise), s) for s in self.sections if s[0] > distance),
               key=lambda x: x[0], default=(float("inf"), None))

  def limit_beyond(self, distance):
    return self.beyond(distance)[0]

  def set_enabled(self, enabled):
    self.enabled = enabled

  def log(self, event, v_ego, v_cruise, limit):
    start, end, curv = self.curve if self.curve is not None else (0., 0., 0.)
    cloudlog.event(event, start=round(start), end=round(end), radius=round(1. / curv) if curv > 0. else 0,
                   curve_kph=round(curve_speed(curv) * CV.MS_TO_KPH, 1) if curv > 0. else 0,
                   limit_kph=round(min(limit, 99.) * CV.MS_TO_KPH, 1), v_kph=round(v_ego * CV.MS_TO_KPH, 1),
                   set_kph=round(v_cruise * CV.MS_TO_KPH, 1), accuracy=round(self.accuracy, 1))

  def seen_in_time(self, sections):
    """The sections that are curves first seen at least FIRST_SEEN_M ahead, see there."""
    self.known = [k for k in self.known if k > self.odometer - 1000.]
    kept = []
    for s in sections:
      at = self.odometer + s[0]
      i = min(range(len(self.known)), key=lambda j: abs(self.known[j] - at), default=None)
      if i is not None and abs(self.known[i] - at) <= SAME_CURVE_M:
        self.known[i] = at
        kept.append(s)
      elif s[0] >= FIRST_SEEN_M:
        self.known.append(at)
        kept.append(s)
    return kept

  def check_map(self, steer_angle_deg, now):
    """Compares the map curve the car is in with how much the car turns, see CHECK_MIN_CURV."""
    if self.CP is None:
      return
    inside = [s for s in self.sections if s[0] <= -CHECK_MARGIN_M and s[1] >= CHECK_MARGIN_M and s[2] >= CHECK_MIN_CURV]
    turned = abs(math.radians(steer_angle_deg)) / (self.CP.steerRatio * self.CP.wheelbase)
    if inside:
      if self.check is None:
        self.check = [inside[0][2], now, 0.]
      self.check[2] = max(self.check[2], turned)
      return
    if self.check is None:
      return
    curv, start_t, most = self.check
    self.check = None
    if now - start_t < CHECK_MIN_S:
      return
    if most < CHECK_STRAIGHT_RATIO * curv:
      self.mismatches += 1
      cloudlog.event("map_turn_mismatch", radius=round(1. / curv), turned_radius=round(1. / most) if most > 0. else 0,
                     mismatches=self.mismatches, accuracy=round(self.accuracy, 1))
      if self.mismatches >= SUSPEND_AFTER:
        self.suspended_until = now + SUSPEND_S
        self.mismatches = 0
        cloudlog.event("map_turn_suspended", seconds=SUSPEND_S)
    else:
      self.mismatches = 0

  def _update(self, op_enabled, v_ego, v_cruise, gas_pressed, now, steer_angle_deg=0.):
    dt = 0. if self.last_t is None else now - self.last_t
    self.last_t = now

    if now >= self.next_on_read:
      self.next_on_read = now + ON_READ_PERIOD_S
      try:
        with open(self.on_path) as f:
          self.map_on = f.read().strip() != "0"
      except OSError:
        self.map_on = True  # on unless turned off

    if now >= self.next_read:
      self.next_read = now + READ_PERIOD_S
      fix = read_map(self.map_path)
      if fix is not None and fix[0] != self.map_mtime:
        self.map_mtime = fix[0]
        if fix[2] in FREEWAY_TYPES:
          self.freeway_t = now
        elif fix[2] != "unknown":
          self.freeway_t = -1e9
        if fix[1] <= MAX_ACCURACY_M:
          self.accuracy, self.sections, self.map_t = fix[1], self.seen_in_time(fix[3]), now
          # the file was written up to a read period ago, the car has moved on since
          moved = v_ego * min(max(time.time() - fix[0], 0.), 1.)
          for s in self.sections:
            s[0] -= moved
            s[1] -= moved

    # the wheels carry the position between fixes, and through the ones that are not good enough
    self.odometer += v_ego * dt
    for s in self.sections:
      s[0] -= v_ego * dt
      s[1] -= v_ego * dt
    self.sections = [s for s in self.sections if s[1] > 0.]
    if now - self.map_t > MAP_STALE_S:
      self.sections = []
      self.check = None
    self.check_map(steer_angle_deg, now)

    if (now - self.freeway_t < FREEWAY_KEEP_S) != self.freeway:
      self.freeway = not self.freeway
      cloudlog.event("map_road_freeway", freeway=self.freeway)
    self.v_cruise = v_cruise
    self.controlling = self.enabled and self.map_on and op_enabled and not gas_pressed and not self.freeway and now >= self.suspended_until
    limit, curve = float("inf"), None
    if self.controlling:
      for s in self.sections:
        allowed = allowed_speed(curve_speed(s[2]), s[0], v_cruise)
        if allowed < limit:
          limit, curve = allowed, s

    if curve is not None:
      self.curve = curve
      self.decel = dp_curve_profile.decel_for(v_cruise, curve_speed(curve[2]))
    self.limit_curve = curve if limit < v_cruise else None
    if limit < min(v_ego, v_cruise) and not self.slowing:
      self.slowing = True
      self.log("map_turn", v_ego, v_cruise, limit)

    # the limit only ever falls gently, from the car's speed when it starts, or from the set speed when the car
    # is above it: starting above the set speed it would never get below it and never take effect
    if limit < v_cruise:
      limit = max(limit, (self.v_limit if self.is_active else min(max(v_ego, limit), v_cruise)) - MAX_DROP * dt)

    # back to speed gently after the curve, as the planner would after any other limit
    if self.is_active and limit > self.v_limit:
      limit = min(limit, max(self.v_limit, v_ego) + RECOVER_ACCEL * dt)
      if limit >= v_cruise or not op_enabled or gas_pressed:
        limit = float("inf")
    self.v_limit = limit if limit < v_cruise else float("inf")
    self.slowing = self.slowing and self.is_active

    if self.is_active and now >= self.next_trace:
      self.next_trace = now + TRACE_PERIOD_S
      self.log("map_turn_trace", v_ego, v_cruise, self.v_limit)

  def update(self, op_enabled, v_ego, v_cruise, gas_pressed, steer_angle_deg=0.):
    if self.failed:
      return
    try:
      self._update(op_enabled, v_ego, v_cruise, gas_pressed, time.monotonic(), steer_angle_deg)
    except Exception:
      self.failed = True
      self.v_limit = float("inf")
      cloudlog.exception("map_turn_failed")
