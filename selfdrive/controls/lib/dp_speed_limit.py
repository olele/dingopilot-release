import os
import time

from openpilot.common.conversions import Conversions as CV
from openpilot.system.swaglog import cloudlog

PRIORITY_PATH = "/data/dp_speed_limit_priority"
CAR_LIMIT_PATH = "/dev/shm/dp_rsa_speed_limit"
MAP_LIMIT_PATH = "/dev/shm/dp_map_speed_limit"
DEFAULT_LIMIT_PATH = "/dev/shm/dp_map_default_limit"  # mapd: 50 on a residential street the map has no limit for
ACTIVE_SOURCE_PATH = "/dev/shm/dp_limit_active"  # read by the ui: "<source> <target> <road limit> <car> <map> <held>"

# Sources in priority order, the first one with a value decides. The driver's set speed is always
# the last resort, and also the upper bound since it is the only value the driver chose.
PRIORITY_MANUAL = 0
PRIORITY_CAR_FIRST = 1  # the default, the car reads the signs on the road the driver is really on
PRIORITY_CAR_ONLY = 3
# The lowest of the car's sign and the map; when the car has cleared its sign the map alone. Both the same: the
# one that said it last, so that a limit confirmed by the other source ends what the gas pedal chose
PRIORITY_LOWEST = 5
PRIORITY_ORDERS = {
  PRIORITY_MANUAL: (),
  PRIORITY_CAR_FIRST: ("car", "map"),
  2: ("map", "car"),
  PRIORITY_CAR_ONLY: ("car",),
  4: ("map",),
}

MIN_LIMIT_KPH = 20
MAX_LIMIT_KPH = 130
READ_PERIOD_S = 1.
PRIORITY_READ_PERIOD_S = 0.25  # a choice in the settings applies at once
MAP_STALE_S = 10.  # mapd publishes every second while it knows the road
MAP_ZERO_CONFIRM_S = 3.  # mapd reports 0 for a second between road sections, that is not a road without a limit
MAP_FLICKER_S = 10.  # mapd on the road crossing above for a moment and back: the limit it had before is not news
HOLD_S = 300.  # both sources go quiet between updates, the last limit still applies
HOLD_M = 3000.
DEFAULT_HOLD_S = 10.  # mapd loses the street for a moment at a junction, the default stays through that
ENTRY_SIGN_S = 10.  # a "40 area" sign stands at the mouth of the street, read before mapd names the street
SAMPLE_PERIOD_S = 5.
LIMIT_OFFSET_KPH = 5.  # added to road limits at or above LIMIT_OFFSET_MIN_KPH, chosen by the driver
LIMIT_OFFSET_MIN_KPH = 60
GAS_OVERRIDE_MARGIN_KPH = 5.  # how far above the current limit the driver must go to replace it
# The road limit (+ offset) works like the driver setting MAX to it on the dashboard. On this Toyota MAX 65 cruises
# at about 60, the pcm holds about 8 % under the MAX it shows: taken as the speed to hold, 60 + 5 drove 66 and
# showed 68.5. The ratio of the two set speeds is followed while cruise is set, the integers make it noisy
SET_RATIO_DEFAULT = 1. / 1.08
SET_RATIO_FILTER = 0.05  # per call


def read_limit(path):
  with open(path) as f:
    limit = int(f.read().strip() or 0)
  return limit if MIN_LIMIT_KPH <= limit <= MAX_LIMIT_KPH else 0


class SpeedLimitResolver:
  """Lowers the cruise speed to the road speed limit. It can only ever lower it, and any
     failure leaves the driver's set speed untouched."""

  def __init__(self):
    self.priority = PRIORITY_CAR_FIRST
    self.failed = False
    self.next_read = 0.
    self.next_priority_read = 0.
    self.next_sample = 0.
    self.last_t = None
    self.car_limit = 0
    self.map_limit = 0
    self.held_car = 0
    self.shown_limits = (0, 0)
    self.held_t = 0.
    self.held_m = 0.
    self.map_fresh = False  # a stale map keeps its last limit, a lasting fresh 0 means the road has none
    self.map_zero_t = None
    self.map_t = 0.
    self.map_m = 0.
    # The default of the kind of road, from the map, used when no sign and no limit on the map says otherwise. A sign
    # counts there only when the car read it after the default began, or just before and not above the default: the
    # one from the road before is not this road's
    self.default_limit = 0
    self.default_t = 0.
    self.default_since = None
    self.car_prev = 0
    self.car_seen_t = 0.  # when the car's sign last appeared or changed
    self.map_prev = 0
    self.map_seen_t = 0.  # when the map's limit last appeared or changed
    self.map_before = (0, 0.)  # the map's limit before that one and when it appeared
    self.limit_seen_t = 0.  # the same of the limit in use
    self.gas_speed = 0.  # speed the driver chose with the gas pedal, until the road limit changes
    self.gas_limit = None
    self.gas_base = 0.  # the speed remembered when the pedal went down, a new press never lowers it
    self.gas_was = False
    self.other_limit = 0  # the highest limit another source reports, for when the driver overrides the lowest
    self.logged = None
    self.active_source = None
    self.set_ratio = SET_RATIO_DEFAULT  # the speed the pcm holds / the MAX the dashboard shows
    self.limiting = False  # the road limit sets the speed now, not the driver's set speed or the gas

  def write_active_source(self, source):
    if source != self.active_source:
      self.active_source = source
      try:
        with open(ACTIVE_SOURCE_PATH + ".tmp", "w") as f:
          f.write(source)
        os.replace(ACTIVE_SOURCE_PATH + ".tmp", ACTIVE_SOURCE_PATH)
      except OSError:
        pass

  def read_sources(self, now):
    if now >= self.next_priority_read:
      self.next_priority_read = now + PRIORITY_READ_PERIOD_S
      try:
        with open(PRIORITY_PATH) as f:
          text = f.read().strip()
        if text:  # empty while the settings page rewrites it
          self.priority = int(text)
      except (OSError, ValueError):
        self.priority = PRIORITY_CAR_FIRST

    if now >= self.next_read:
      self.next_read = now + READ_PERIOD_S
      try:
        self.car_limit = read_limit(CAR_LIMIT_PATH)
      except (OSError, ValueError):
        self.car_limit = 0
      try:
        # abs: the wall clock can jump either way when the gps sets it
        self.map_fresh = abs(time.time() - os.path.getmtime(MAP_LIMIT_PATH)) < MAP_STALE_S
        if self.map_fresh:
          self.map_t, self.map_m = now, 0.
          limit = read_limit(MAP_LIMIT_PATH)
          if limit > 0 or self.map_limit == 0:
            self.map_limit, self.map_zero_t = limit, None
          elif self.map_zero_t is None:
            self.map_zero_t = now
          elif now - self.map_zero_t >= MAP_ZERO_CONFIRM_S:
            self.map_limit, self.map_zero_t = 0, None
      except (OSError, ValueError):
        self.map_fresh = False
        self.map_limit = 0
      try:
        fresh = abs(time.time() - os.path.getmtime(DEFAULT_LIMIT_PATH)) < MAP_STALE_S
        default = read_limit(DEFAULT_LIMIT_PATH) if fresh else 0
      except (OSError, ValueError):
        default = 0
      if default > 0:
        if self.default_since is None:
          self.default_since = now
        self.default_limit, self.default_t = default, now
      elif self.default_since is not None and now - self.default_t > DEFAULT_HOLD_S:
        self.default_limit, self.default_since = 0, None
      if self.car_limit > 0 and self.car_limit != self.car_prev:
        self.car_seen_t = now
      self.car_prev = self.car_limit
      if self.map_limit != self.map_prev:
        if self.map_limit > 0:
          if self.map_limit == self.map_before[0] and now - self.map_seen_t < MAP_FLICKER_S:
            self.map_seen_t, self.map_before = self.map_before[1], (0, 0.)
          else:
            self.map_before = (self.map_prev, self.map_seen_t)
            self.map_seen_t = now
        self.map_prev = self.map_limit

  def update_hold(self, now, v_ego):
    dt = 0. if self.last_t is None else now - self.last_t
    self.last_t = now
    if self.car_limit > 0:
      self.held_car, self.held_t, self.held_m = self.car_limit, now, 0.
    elif self.held_car > 0:
      self.held_m += max(v_ego, 0.) * dt
      if now - self.held_t > HOLD_S or self.held_m > HOLD_M:
        self.held_car = 0
    if self.map_limit > 0 and not self.map_fresh:
      self.map_m += max(v_ego, 0.) * dt
      if now - self.map_t > HOLD_S or self.map_m > HOLD_M:
        self.map_limit = 0

  def road_limit(self):
    limit, source, limits = self.choose_limit()
    seen = {"car": self.car_seen_t, "map": self.map_seen_t}
    other = {"car": "map", "map": "car"}.get(source)
    self.limit_seen_t = seen.get(source, 0.)
    # for the driver who overrides the limit with the gas pedal: the other source's higher limit is the next best
    # guess only when it is the newer one. The map's 100 from two minutes before replaced the 80 the car had just read
    self.other_limit = limits[other] if other is not None and seen[other] > seen[source] else 0
    return limit, source

  def choose_limit(self):
    # the held car limit only fills gaps, a live map limit is newer than the last sign the car saw. A map limit
    # that went quiet (tunnel) is newer only than the signs read before it did
    map_newer = self.map_limit > 0 and (self.map_fresh or self.map_t >= self.held_t)
    held = 0 if map_newer and self.priority != PRIORITY_CAR_ONLY else self.held_car
    car = self.car_limit or held
    # a car limit that is newer also outranks a stale map limit, which would otherwise win as the lowest
    stale_map = self.priority == PRIORITY_LOWEST and car > 0 and not self.map_fresh
    limits = {"car": car, "map": 0 if stale_map else self.map_limit}
    # a limit on the map ends the default; the driver who chose the car's signs only, or none, gets no default
    default = self.default_limit if self.map_limit == 0 and self.priority not in (PRIORITY_MANUAL, PRIORITY_CAR_ONLY) else 0
    if default > 0 and self.car_seen_t < self.default_since:
      # the sign of the road before, unless it was read on the way in and asks for no more than the default
      if self.car_seen_t < self.default_since - ENTRY_SIGN_S or limits["car"] > default:
        limits["car"] = 0
    self.shown_limits = (limits["car"], limits["map"])
    if self.priority == PRIORITY_LOWEST:
      seen = {"car": self.car_seen_t, "map": self.map_seen_t}
      known = [(limit, -seen[source], source) for source, limit in limits.items() if limit > 0]
      if known:
        limit, _, source = min(known)
        return limit, source, limits
    else:
      for source in PRIORITY_ORDERS.get(self.priority, ()):
        if limits[source] > 0:
          return limits[source], source, limits
    if default > 0:
      self.shown_limits = (0, default)
      return default, "default", limits
    return 0, "manual", limits

  def apply(self, v_cruise_kph, v_ego, cruise_set=True, gas_pressed=False, mode="", lead=False, v_cruise_cluster_kph=0.):
    if self.failed:
      return v_cruise_kph
    try:
      if cruise_set and 30. < v_cruise_kph < 250. and 30. < v_cruise_cluster_kph < 250.:
        ratio = min(max(v_cruise_kph / v_cruise_cluster_kph, 0.85), 1.)
        self.set_ratio += SET_RATIO_FILTER * (ratio - self.set_ratio)
      return self._apply(v_cruise_kph, v_ego, cruise_set, time.monotonic(), gas_pressed, mode, lead, v_cruise_cluster_kph)
    except Exception:
      self.failed = True
      cloudlog.exception("speed_limit_failed")
      self.write_active_source("manual 0 0 0 0 0")  # the ui must not keep showing a limit that no longer applies
      return v_cruise_kph

  def _apply(self, v_cruise_kph, v_ego, cruise_set, now, gas_pressed=False, mode="", lead=False, v_cruise_cluster_kph=0.):
    self.read_sources(now)
    self.update_hold(now, v_ego)
    limit, source = self.road_limit()

    # the set speed is only an upper bound, raising it never cancels the road limit
    active = cruise_set and v_cruise_kph > 0 and limit > 0
    limit_target = limit + LIMIT_OFFSET_KPH if limit >= LIMIT_OFFSET_MIN_KPH else limit
    result = min(v_cruise_kph, limit_target * self.set_ratio) if active else v_cruise_kph

    # the gas pedal can replace a limit that is lowering the set speed, until the road limit changes.
    # Whether the limit is in charge is judged on the set speed the driver sees: the toyota pcm holds about 7 %
    # under the cluster's MAX, 68 there is 63 here, and a 60 sign + 5 showed unlit with MAX green above it
    v_set_shown = v_cruise_cluster_kph if 0. < v_cruise_cluster_kph < 250. else v_cruise_kph
    limiting = active and limit_target < v_set_shown
    # a limit read again counts as changed even with the same number on it: the car's 80, cleared and read once more
    limit_read = (limit, self.limit_seen_t)
    if not limiting or limit_read != self.gas_limit:
      self.gas_speed = 0.
      self.gas_base = 0.
      self.gas_limit = None
    # the pedal is for more speed: within one press the speed follows the car, so easing off before the release
    # gives the lower speed, but a new press never lowers what an earlier one chose. A touch at 47 km/h, after a
    # curve had slowed the car, replaced the 58 chosen before
    if gas_pressed and not self.gas_was:
      self.gas_base = self.gas_speed
    self.gas_was = gas_pressed
    if limiting and gas_pressed:
      v_ego_kph = v_ego * CV.MS_TO_KPH
      if self.gas_speed > 0. or v_ego_kph >= result + GAS_OVERRIDE_MARGIN_KPH:
        self.gas_speed = max(v_ego_kph, self.gas_base)
        self.gas_limit = limit_read
    if self.gas_speed > 0.:
      target = max(result, self.gas_speed)
      # the driver said the limit is wrong. A newer and higher one from the other source is the next best guess of
      # the road's limit, the pedal speed is not: with the car's 50 held and 80 on the map the car stayed at 57
      if self.other_limit > limit:
        other_target = self.other_limit + LIMIT_OFFSET_KPH if self.other_limit >= LIMIT_OFFSET_MIN_KPH else self.other_limit
        target = max(target, other_target * self.set_ratio)
      result = min(v_cruise_kph, target)
    self.limiting = limiting and self.gas_speed <= 0. and result < v_cruise_kph

    car, road_map = self.shown_limits
    # a held limit still applies, but no source is reporting it now and the ui must not say one is
    held = int((source == "car" and self.car_limit == 0) or (source == "map" and not self.map_fresh))
    if self.gas_speed > 0.:
      self.write_active_source(f"gas {round(result)} {limit} {car} {road_map} {held}")
    elif source == "default":  # the screen shows it as the map's, which is where it comes from
      self.write_active_source(f"{'map' if limiting else 'manual'} {round(result) if limiting else 0} {limit} 0 {road_map} 0")
    elif limiting:
      tied = self.priority == PRIORITY_LOWEST and self.map_fresh and self.car_limit == self.map_limit > 0
      self.write_active_source(f"{'car,map' if tied else source} {round(result)} {limit} {car} {road_map} {held}")
    else:
      self.write_active_source(f"manual 0 {limit} {car} {road_map} {held}")

    state = (self.priority, limit, source, active, round(result))
    if state != self.logged:
      self.logged = state
      cloudlog.event("speed_limit_state", priority=self.priority, limit=limit, source=source, active=active,
                     limiting=limiting, set_kph=round(v_cruise_kph), shown_set_kph=round(v_set_shown),
                     target_kph=round(result), car=self.car_limit,
                     held=self.held_car, map=self.map_limit, default=self.default_limit,
                     car_age=round(now - self.car_seen_t), map_age=round(now - self.map_seen_t))
    if now >= self.next_sample:
      self.next_sample = now + SAMPLE_PERIOD_S
      cloudlog.event("speed_sample", v_ego_kph=round(v_ego * CV.MS_TO_KPH, 1), set_kph=round(v_cruise_kph, 1),
                     target_kph=round(result, 1), car=self.car_limit, map=self.map_limit, mode=mode, lead=bool(lead),
                     gas=bool(gas_pressed), gas_speed=round(self.gas_speed, 1))
    return result
