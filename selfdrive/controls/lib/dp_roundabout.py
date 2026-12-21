import math
import os
import time

from openpilot.common.conversions import Conversions as CV
from openpilot.selfdrive.controls.lib import dp_curve_profile
from openpilot.system.swaglog import cloudlog

ENABLED_PATH = "/data/dp_mapd_roundabout"  # "1" when the driver turned it on
MAP_PATH = "/dev/shm/dp_roundabout"  # from mapd: "<ring id> <distance to entry, -1 unknown> <radius> <distance to centre> <gps accuracy>"
ACTIVE_PATH = "/dev/shm/dp_roundabout_active"  # read by the ui: "<seen|approach|inside> <target kph> <distance to entry> <radius> <gps accuracy>"

IDLE, APPROACH, INSIDE, RECOVER = range(4)
STATE_NAMES = ("idle", "approach", "inside", "recover")

# (radius below this, target kph) the speed at the entry, from which the driver can still stop and give way
TARGET_BY_RADIUS = ((8., 25.), (15., 30.), (30., 35.), (float("inf"), 40.))
RECOVER_ACCEL = 0.8  # m/s^2, from the car's speed: out of the ring the limit never holds the car back
# reach the target this long before the entry. It was 60 m when the planner trailed the limit by 5 km/h and
# 46 km/h at 58 m felt dangerous; the planner now follows the limit, 3.5 s is 34 m at 35 km/h
REACH_S = 3.5
# the most a slowdown planned again from the car's speed may ask for, the planner's own floor without a lead. The gas
# pressed on the way in, or a ring found late, needs more than the gentle profile to make the entry
MAX_REPLAN_DECEL = 1.5  # m/s^2
TRIGGER_MARGIN = 0.3  # m/s, how far the speed must be over the allowed speed before this starts
SEEN_DISTANCE_M = 150.  # a ring this close is shown and logged, even when there is no need to slow down
MAX_ACCURACY_M = 5.  # a worse fix is not used, the car position comes from the wheels until the next good one
EXIT_MARGIN_M = 15.  # outside the ring by this much counts as out
EXIT_FIXES = 2  # consecutive fixes, one bad fix must not release the car inside the ring
ABORT_MARGIN_M = 20.  # moving away from the centre by this much before the entry, the driver turned off
MAX_JUMP_M = 30.  # a single fix can match a crossing road, a jump this big must repeat before it is believed
MAP_STALE_S = 3.
READ_PERIOD_S = 0.25
ENABLED_READ_PERIOD_S = 1.
ACTIVE_WRITE_PERIOD_S = 0.25
TRACE_PERIOD_S = 1.


def target_speed(radius):
  return next(kph for limit, kph in TARGET_BY_RADIUS if radius < limit) * CV.KPH_TO_MS


def allowed_speed(target, distance, decel):
  return dp_curve_profile.allowed_speed(target, distance, REACH_S, decel)


def approach_decel(v_ego, v_cruise, target):
  # from the speed the car has: above the set speed it still has to lose all of it, the set speed alone started
  # the slowdown at 140 m instead of 190 m when the driver lowered it on the way in
  return dp_curve_profile.decel_for(max(v_ego, v_cruise), target)


def replan_decel(v_ego, target, distance, decel):
  """At least `decel`, more when the car is faster than the profile allows here: the slowdown starts from its speed."""
  room = max(distance - target * REACH_S, 1.)
  needed = (v_ego ** 2 - target ** 2) / (2. * room)
  return max(decel, min(needed, MAX_REPLAN_DECEL))


def distance_limit(radius):
  # once and a half around the ring and the way out, the fallback when gps can not tell
  return 1.5 * 2. * math.pi * radius + 30.


def read_map(path=MAP_PATH):
  """Returns (ring id, distance, radius, centre distance, accuracy), None when mapd is not reporting."""
  try:
    if abs(time.time() - os.path.getmtime(path)) > MAP_STALE_S:  # abs: the wall clock can jump when the gps sets it
      return None
    with open(path) as f:
      fields = f.read().split()
    return (int(fields[0]), *[float(x) for x in fields[1:5]])
  except (OSError, ValueError, IndexError):
    return None


class RoundaboutController:
  """Slows down for a roundabout ahead and brings the speed back after it. Its own solution in the
     planner, it knows nothing about speed limits. It can only ever lower the cruise speed, and
     any failure leaves the planner as if it was not here."""

  def __init__(self, enabled_path=ENABLED_PATH, map_path=MAP_PATH, active_path=ACTIVE_PATH):
    self.enabled_path = enabled_path
    self.map_path = map_path
    self.active_path = active_path
    self.failed = False
    self.feature_on = False
    self.next_enabled_read = 0.
    self.next_read = 0.
    self.next_active_write = 0.
    self.next_trace = 0.
    self.last_t = None
    self.map_fix = None
    self.seen_ring = 0
    self.next_seen_log = 0.
    self.shown = False
    self.v_cruise = 0.
    self.decel = 0.
    self.reset()
    self.clear_active()

  def reset(self):
    self.state = IDLE
    self.ring = 0
    self.ignored_ring = 0  # the driver pressed the gas for this one
    self.gas_override = False  # the gas is or was pressed on the way in, released the slowdown is planned again
    self.radius = 0.
    self.target = 0.
    self.distance = 0.
    self.jump_distance = -1.
    self.center = -1.
    self.min_center = float("inf")
    self.accuracy = 99.
    self.travelled = 0.
    self.seen_near = False
    self.out_fixes = 0
    self.v_limit = float("inf")
    self.last_fix = None

  @property
  def is_active(self):
    return self.state != IDLE

  @property
  def in_ring(self):
    """Slowing for a ring or inside it, while the driver's speed is held the planner keeps it until this ends."""
    return self.state in (APPROACH, INSIDE)

  @property
  def a_target(self):
    return -self.decel

  @property
  def v_target(self):
    return self.v_limit

  def clear_active(self):
    try:
      os.remove(self.active_path)
    except OSError:
      pass

  def active_line(self):
    if self.state in (APPROACH, INSIDE):
      return (f"{STATE_NAMES[self.state]} {round(self.target * CV.MS_TO_KPH)} {round(max(self.distance, 0.))} "
              f"{self.radius:.1f} {self.accuracy:.1f}")
    if self.map_fix is not None and self.map_fix[0] != 0 and 0. <= self.map_fix[1] <= SEEN_DISTANCE_M and \
       self.map_fix[4] <= MAX_ACCURACY_M:  # without a good fix the distance is a guess, nothing is shown
      _, distance, radius, _, accuracy = self.map_fix
      return f"seen {round(target_speed(radius) * CV.MS_TO_KPH)} {round(distance)} {radius:.1f} {accuracy:.1f}"
    return None

  def write_active(self, now):
    line = self.active_line()
    if line is None:
      if self.shown:
        self.shown = False
        self.clear_active()
    elif now >= self.next_active_write:
      self.next_active_write = now + ACTIVE_WRITE_PERIOD_S
      try:
        with open(self.active_path + ".tmp", "w") as f:
          f.write(line)
        os.replace(self.active_path + ".tmp", self.active_path)
        self.shown = True
      except OSError:
        pass

  def log(self, event, v_ego, steer, **kwargs):
    cloudlog.event(event, ring=self.ring, state=STATE_NAMES[self.state], radius=round(self.radius, 1),
                   target_kph=round(self.target * CV.MS_TO_KPH), distance=round(self.distance, 1),
                   center=round(self.center, 1), accuracy=round(self.accuracy, 1), travelled=round(self.travelled, 1),
                   v_kph=round(v_ego * CV.MS_TO_KPH, 1), steer=round(steer, 1), **kwargs)

  def set_state(self, state, reason, v_ego, steer):
    self.state = state
    self.log("roundabout_" + STATE_NAMES[state], v_ego, steer, reason=reason)

  def why_not_slowing(self, op_enabled, gas_pressed):
    ring, distance, _, _, accuracy = self.map_fix
    if self.state in (APPROACH, INSIDE):
      return "slowing"
    if not op_enabled:
      return "gas" if gas_pressed else "off"
    if ring == self.ignored_ring:
      return "ignored"
    if distance < 0.:
      return "no_distance"
    return "gps" if accuracy > MAX_ACCURACY_M else "slow_enough"

  def report_ring(self, op_enabled, v_ego, v_cruise, gas_pressed, brake_pressed, steer, now):
    """What the map shows whatever the state, so a ring passed without slowing down can be explained from the log."""
    if self.map_fix is None:
      return
    ring, distance, radius, center, accuracy = self.map_fix
    first = ring != self.seen_ring
    self.seen_ring = ring
    if ring == 0 or (not first and (distance > SEEN_DISTANCE_M or now < self.next_seen_log)):
      return
    self.next_seen_log = now + TRACE_PERIOD_S
    cloudlog.event("roundabout_seen" if first else "roundabout_near", ring=ring, state=STATE_NAMES[self.state],
                   why=self.why_not_slowing(op_enabled, gas_pressed), distance=round(distance, 1), center=round(center, 1),
                   radius=round(radius, 1), accuracy=round(accuracy, 1), v_kph=round(v_ego * CV.MS_TO_KPH, 1),
                   set_kph=round(v_cruise * CV.MS_TO_KPH, 1), steer=round(steer, 1), engaged=op_enabled,
                   gas=gas_pressed, brake=brake_pressed)

  def start(self, fix, v_ego, steer):
    self.ring, self.distance, self.radius, self.center, self.accuracy = fix
    self.target = target_speed(self.radius)
    # kept for this ring, the profile never steps; a ring found late starts from the speed the car has
    self.decel = replan_decel(v_ego, self.target, self.distance, approach_decel(v_ego, self.v_cruise, self.target))
    self.jump_distance = -1.
    self.min_center = self.center
    self.travelled = 0.
    self.seen_near = False
    self.out_fixes = 0
    self.set_state(APPROACH, "map", v_ego, steer)

  def wants_to_start(self, fix, v_now):
    ring, distance, radius, _, accuracy = fix
    if ring == 0 or ring == self.ignored_ring or distance < 0. or accuracy > MAX_ACCURACY_M:
      return False
    target = target_speed(radius)
    return v_now > allowed_speed(target, distance, approach_decel(v_now, self.v_cruise, target)) + TRIGGER_MARGIN

  def exit_ring(self, reason, v_ego, steer):
    self.v_limit = max(v_ego, self.target)
    self.set_state(RECOVER, reason, v_ego, steer)

  def update_approach(self, fix, new_fix, v_ego, steer, gas_pressed):
    if new_fix and fix is not None and fix[0] == self.ring:
      _, distance, _, self.center, self.accuracy = fix
      good = self.accuracy <= MAX_ACCURACY_M
      if good and distance >= 0.:
        if abs(distance - self.distance) <= MAX_JUMP_M or abs(distance - self.jump_distance) <= MAX_JUMP_M:
          self.distance = distance
        self.jump_distance = distance
      if good:
        self.min_center = min(self.min_center, self.center)
        if self.center > self.min_center + ABORT_MARGIN_M:
          self.exit_ring("turned_off", v_ego, steer)
          return

    if gas_pressed:
      self.gas_override = True
    elif self.gas_override:
      # the gas released on the way in: slow down from here, the driver may have sped up well above the profile
      self.gas_override = False
      self.decel = replan_decel(v_ego, self.target, self.distance, self.decel)
      self.log("roundabout_replan", v_ego, steer, decel=round(self.decel, 2))
    self.v_limit = allowed_speed(self.target, self.distance, self.decel)
    if self.distance <= 0.:
      self.v_limit = self.target
      self.set_state(INSIDE, "entry", v_ego, steer)

  def update_inside(self, fix, new_fix, v_ego, steer):
    self.v_limit = self.target
    if new_fix and fix is not None:
      if fix[0] != self.ring:
        # mapd only moves on to the next ring once this one is behind the car
        if fix[0] != 0 and fix[1] >= 0.:
          self.exit_ring("next_ring", v_ego, steer)
          return
      else:
        _, _, _, self.center, self.accuracy = fix
        if self.accuracy <= MAX_ACCURACY_M:
          outside = self.center > self.radius + EXIT_MARGIN_M
          self.seen_near = self.seen_near or not outside
          self.out_fixes = self.out_fixes + 1 if outside and self.seen_near else 0
          if self.out_fixes >= EXIT_FIXES:
            self.exit_ring("gps", v_ego, steer)
            return

    if self.travelled > distance_limit(self.radius):
      self.exit_ring("distance", v_ego, steer)

  def _update(self, op_enabled, v_ego, v_cruise, gas_pressed, brake_pressed, steer, now):
    dt = 0. if self.last_t is None else now - self.last_t
    self.last_t = now
    self.v_cruise = v_cruise

    if now >= self.next_enabled_read:
      self.next_enabled_read = now + ENABLED_READ_PERIOD_S
      try:
        with open(self.enabled_path) as f:
          self.feature_on = f.read().strip() == "1"
      except OSError:
        self.feature_on = False

    # the gas pedal no longer cancels the ring: pressed while the ring slows the car it overrides only while pressed,
    # pressed below the ring's speed the planner holds the speed the driver chose until the ring is behind
    # (TurnFusion), both need the state to keep following the car
    if not self.feature_on or (not op_enabled and not gas_pressed):
      if self.state != IDLE:
        self.set_state(IDLE, "brake" if brake_pressed else "off", v_ego, steer)
      self.v_limit = float("inf")
    if not self.feature_on:
      self.map_fix = None
      self.write_active(now)
      return

    fix = None
    new_fix = False
    if now >= self.next_read:
      self.next_read = now + READ_PERIOD_S
      fix = self.map_fix = read_map(self.map_path)
      new_fix = fix is not None and fix != self.last_fix
      if new_fix:
        self.last_fix = fix

    self.report_ring(op_enabled, v_ego, v_cruise, gas_pressed, brake_pressed, steer, now)
    if not op_enabled and not gas_pressed:
      self.write_active(now)
      return

    # the wheels carry the position between fixes, and through the ones that are not good enough
    self.distance -= v_ego * dt
    if self.state == INSIDE:
      self.travelled += v_ego * dt

    if self.state in (IDLE, RECOVER) and new_fix and not gas_pressed and self.wants_to_start(fix, v_ego):
      self.start(fix, v_ego, steer)
    elif self.state == APPROACH:
      self.update_approach(fix, new_fix, v_ego, steer, gas_pressed)
    elif self.state == INSIDE:
      self.update_inside(fix, new_fix, v_ego, steer)
    elif self.state == RECOVER:
      self.v_limit = max(self.v_limit, v_ego) + RECOVER_ACCEL * dt
      if self.v_limit >= v_cruise:
        self.set_state(IDLE, "recovered", v_ego, steer)

    if self.state == IDLE:
      self.v_limit = float("inf")
      if new_fix and fix[0] != self.ignored_ring:
        self.ignored_ring = 0

    self.write_active(now)
    if self.state in (APPROACH, INSIDE) and now >= self.next_trace:
      self.next_trace = now + TRACE_PERIOD_S
      self.log("roundabout_trace", v_ego, steer, limit_kph=round(self.v_limit * CV.MS_TO_KPH, 1))

  def update(self, op_enabled, v_ego, v_cruise, gas_pressed, brake_pressed, steer):
    if self.failed:
      return
    try:
      self._update(op_enabled, v_ego, v_cruise, gas_pressed, brake_pressed, steer, time.monotonic())
    except Exception:
      self.failed = True
      self.state = IDLE
      self.v_limit = float("inf")
      cloudlog.exception("roundabout_failed")
      self.clear_active()
