import os
import time

from openpilot.common.conversions import Conversions as CV
from openpilot.system.swaglog import cloudlog

ACTIVE_PATH = "/dev/shm/dp_turn_active"  # read by the ui: "<camera|map|hold> <target kph> <distance, -1 in the curve> <radius>"
HOLD_EXIT_S = 1.5  # out of every curve this long releases the driver's speed
ACTIVE_WRITE_PERIOD_S = 0.25
SHOW_MARGIN = 1. * CV.KPH_TO_MS  # a target this close to the set speed slows nothing, it is not shown
# shown only when the curve slows the car: the target this far below its speed, and kept while the car is held at it
SHOW_BELOW_EGO = 4. * CV.KPH_TO_MS  # 2 showed nearly straight roads, R 190 m at 50 km/h
SHOW_KEEP_ABOVE_EGO = 1. * CV.KPH_TO_MS
# the target the planner gets never steps: a hand over between the camera and the map, or a curve seen late,
# moves it at most this fast, starting from the speed of the car
MAX_DROP = 1.5  # m/s^2
MAX_RISE = 0.8  # m/s^2


CAMERA_RANGE_M = 120.  # the camera controller looks 150 m ahead, a map curve closer than this it could see
# the camera controller can switch on and off from one frame to the next at the start of a bend, its last
# target is kept this long, and the source in use stays until the other one is lower by the margin. 0.5 s let
# the map's 57 show between the camera's 52 and 46 in one bend
VISION_KEEP_S = 1.5
SWITCH_MARGIN = 2. * CV.KPH_TO_MS
# the gas pressed in a ring, or on the way to it, with the car this far below the ring's speed: the driver finds it
# too slow, the speed the gas gives is held. Closer to it or above, the ring is slowing the car: the gas overrides
# only while pressed and the ring controller slows down again from the car's speed. The speed decides, not whether
# the car is in the ring yet, gps can not tell that within a few metres
RING_HOLD_MARGIN = 2. * CV.KPH_TO_MS


class TurnFusion:
  """One curve speed from the camera or the map, never both for the same curve. The map is for the curves the
     camera can not see yet: beyond its range, or behind a crest. As soon as the camera reacts to the road ahead
     the map steps back for every curve in the camera's range, the camera sees the real road. A map curve further
     than the camera can see still counts, it is another curve.

     Speed the driver chooses with the gas pedal in a roundabout is kept until the car is out of it. In a curve
     only a speed above what the curve allows is kept, a lower one gives way to the curve's own target."""

  def __init__(self, active_path=ACTIVE_PATH):
    self.active_path = active_path
    self.source = None
    self.v_hold = 0.
    self.hold_end = 0.  # m to the end of the map curve the driver's speed was chosen in
    self.hold_map = False  # that curve is on the map, the hold ends with it and not with the camera
    self.hold_ring = False  # chosen in a roundabout, the hold ends with the ring
    self.ring_hold = False  # the gas in this ring was pressed below its speed, the driver's speed is held
    self.gas_was = False
    self.v_out = None  # the target given last time, None when no curve limited the speed
    self.last_t = None
    self.out_t = 0.
    self.vision_t = -1e9  # the camera controller turns off with the gas pedal, so its last sight is kept
    self.vision_seen = (-1e9, 0., float("inf"), -1., 0.)  # (time, a, v, distance, radius) while it was active
    self.next_active_write = 0.
    self.shown = False
    self.failed = False

  def clear_active(self):
    try:
      os.remove(self.active_path)
    except OSError:
      pass

  def write_active(self, line, now):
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

  def log_source(self, source, v_ego, v_target, **kwargs):
    if source != self.source:
      cloudlog.event("turn_source", source=str(source), was=str(self.source), v_kph=round(v_ego * CV.MS_TO_KPH, 1),
                     target_kph=round(min(v_target, 99.) * CV.MS_TO_KPH, 1), **kwargs)
      self.source = source

  def _update(self, vision, map_turn, roundabout, enabled, v_ego, v_cruise, gas_pressed, now):
    dt = 0. if self.last_t is None else now - self.last_t
    self.last_t = now
    if vision.curve_identified:
      self.vision_t = now
    camera_curve = now - self.vision_t < 1.
    if vision.is_active:
      self.vision_seen = (now, vision.a_target, vision.v_turn, vision.curve_distance, vision.curve_radius)
    vision_recent = now - self.vision_seen[0] < VISION_KEEP_S

    # the driver's speed, while the gas is pressed in a curve and after it until that curve is behind.
    # Not on a freeway, the camera alone handles its curves as it always did. Only while engaged: the driver's own
    # gas through a junction turn before engaging is not a speed chosen for the system to keep
    # a ring: the speed at the press decides whether the driver's speed is held, see RING_HOLD_MARGIN. A tap 150 m out
    # while the ring slowed the car held 55 km/h into the ring
    if not roundabout.in_ring:
      self.ring_hold = False
    elif gas_pressed and not self.gas_was:
      self.ring_hold = v_ego < roundabout.v_target - RING_HOLD_MARGIN
      cloudlog.event("ring_gas", hold=self.ring_hold, v_kph=round(v_ego * CV.MS_TO_KPH, 1),
                     ring_kph=round(min(roundabout.v_target, 99.) * CV.MS_TO_KPH, 1))
    self.gas_was = gas_pressed
    if roundabout.in_ring and not self.ring_hold:
      self.v_hold = 0.
    elif gas_pressed and enabled and not map_turn.freeway and (camera_curve or map_turn.in_curve or roundabout.in_ring or self.v_hold > 0.):
      self.v_hold = v_ego
      self.hold_ring = self.hold_ring or roundabout.in_ring
      if not self.hold_ring:
        self.hold_end = max(self.hold_end, map_turn.curve_end())
      self.hold_map = self.hold_map or self.hold_end > 0.
    elif not enabled:
      self.v_hold = 0.  # disengaged: brake or cancel
    self.hold_end -= v_ego * dt

    # the hold is for the curve the gas was pressed in. A map curve ends at once, the next one may follow right
    # after and the camera sees the two as one; without the map the camera and the ring say when it is over
    if self.hold_ring:
      # the map draws a bend where the road meets the ring, the straight road out of it is not a curve
      in_hold_curve = roundabout.in_ring
      exit_s = 0.
    elif self.hold_map:
      in_hold_curve = self.hold_end > 0. or roundabout.in_ring
      exit_s = 0.
    else:
      in_hold_curve = camera_curve or roundabout.in_ring
      exit_s = HOLD_EXIT_S
    if in_hold_curve or gas_pressed:
      self.out_t = now
    elif self.v_hold > 0. and now - self.out_t >= exit_s:
      cloudlog.event("turn_hold_end", v_kph=round(v_ego * CV.MS_TO_KPH, 1), hold_kph=round(self.v_hold * CV.MS_TO_KPH, 1),
                     map=self.hold_map, ring=self.hold_ring)
      self.v_hold = 0.
    # in a curve the gas pedal is for more speed, not less: once it is released a speed below what the curve allows
    # is not held, the curve's own target takes over and rises gently from the speed of the car. A touch of the
    # pedal at 47 km/h in a bend good for 60 kept 47 to its end. A ring keeps the driver's lower speed, see above
    if self.v_hold > 0. and not gas_pressed and not self.hold_ring and not roundabout.in_ring:
      v_curve = vision.v_turn if vision.curve_identified else self.vision_seen[2] if vision_recent else float("inf")
      if map_turn.is_active:
        v_curve = min(v_curve, map_turn.v_target)
      if self.v_hold < v_curve:
        cloudlog.event("turn_hold_end", v_kph=round(v_ego * CV.MS_TO_KPH, 1), hold_kph=round(self.v_hold * CV.MS_TO_KPH, 1),
                       map=self.hold_map, ring=False, below_curve=True)
        self.v_hold = 0.
    if self.v_hold <= 0.:
      self.hold_end, self.hold_map, self.hold_ring = 0., False, False

    if self.v_hold > 0.:
      # the driver chose the speed for this curve, a sharper one after it on the map still slows the car
      v = min(self.v_hold, v_cruise, map_turn.limit_beyond(max(self.hold_end, 0.)))
      # but never above what the camera asks for once the pedal is released: on a looping on-ramp the driver's
      # 39 km/h was held while the camera wanted 34 and the steering saturated
      # Not in a ring: the camera reads the ring itself as a 13 km/h bend, the ring has its own speed
      if vision_recent and not gas_pressed and not self.hold_ring and not roundabout.is_active:
        v = min(v, self.vision_seen[2])
      self.log_source("hold", v_ego, v)
      self.write_active(f"hold {round(v * CV.MS_TO_KPH)} -1 0" if not gas_pressed else None, now)
      return "hold", 0., v

    # a ring ahead, the car in it or just out of it: the roundabout controller alone sets the speed, there is one
    # target and one sign. Out of the ring the map still has the bend of the junction, it is not a curve
    if roundabout.is_active:
      self.log_source(None, v_ego, float("inf"))
      self.write_active(None, now)
      return None

    source, a, v, distance, radius = None, 0., float("inf"), -1., 0.
    curve = map_turn.limit_curve
    recovering = False  # the map limit rising back after a curve, nothing ahead to show
    if vision.curve_identified:
      # the camera has worked out a speed for the curve, or the car is in it: the camera decides
      source, a, v = "camera", vision.a_target, vision.v_turn
      distance, radius = vision.curve_distance, vision.curve_radius
      # only the map curves the camera can not see yet, every one of them, not just the slowest on the map
      v_beyond, far = map_turn.beyond(CAMERA_RANGE_M)
      if v_beyond < v:
        source, a, v, distance, radius = "map", map_turn.a_target, v_beyond, far[0], 1. / far[2]
    elif map_turn.is_active:
      # the camera has seen nothing or only the start of a bend, the map still protects a sharp curve behind it
      source, a, v = "map", map_turn.a_target, map_turn.v_target
      if curve is not None:
        distance, radius = max(curve[0], 0.), 1. / curve[2]
      else:
        recovering = True
      # a curve the camera sees too is the camera's, it sees the real road; the map keeps the ones beyond its range
      # and the ones the camera has not reacted to
      camera_range = curve is None or curve[0] <= CAMERA_RANGE_M
      if vision_recent and (camera_range or self.vision_seen[2] < v - (0. if self.source == "camera" else SWITCH_MARGIN)):
        source, a, v, distance, radius = "camera", *self.vision_seen[1:]
        recovering = False
    elif vision_recent:
      source, a, v, distance, radius = "camera", *self.vision_seen[1:]

    self.log_source(source, v_ego, v, distance=round(distance), radius=round(radius))
    slowing = v < v_ego - SHOW_BELOW_EGO or (self.shown and v < v_ego + SHOW_KEEP_ABOVE_EGO)
    shown = source is not None and not recovering and v < v_cruise - SHOW_MARGIN and slowing
    self.write_active(f"{source} {round(v * CV.MS_TO_KPH)} {round(distance) if distance > 0. else -1} {round(radius)}"
                      if shown else None, now)
    return (source, a, v) if source is not None else None

  def smooth(self, result, v_ego, gas_pressed, dt):
    if result is None or gas_pressed:
      self.v_out = None
      return result
    source, a, v = result
    if self.v_out is None:
      self.v_out = max(v_ego, v)
    if v < self.v_out:
      self.v_out = max(v, self.v_out - MAX_DROP * dt)
    else:
      # rising never brakes on the way: it starts from the speed of the car at least
      self.v_out = min(v, max(self.v_out, v_ego) + MAX_RISE * dt)
    return source, a, self.v_out

  def update(self, vision, map_turn, roundabout, enabled, v_ego, v_cruise, gas_pressed):
    """Returns (source, a_target, v_target), None when no curve limits the speed."""
    if self.failed:
      return None
    try:
      last_t = self.last_t
      now = time.monotonic()
      result = self._update(vision, map_turn, roundabout, enabled, v_ego, v_cruise, gas_pressed, now)
      return self.smooth(result, v_ego, gas_pressed, 0. if last_t is None else now - last_t)
    except Exception:
      self.failed = True
      self.v_hold = 0.
      cloudlog.exception("turn_fusion_failed")
      self.clear_active()
      return None
