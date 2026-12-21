"""Whether the car stands parked: the condition for work that must not run while driving (map download, cloud upload).

The car this runs in feeds the phone from a supply that goes off with the car, so "switched off" is no time to work in.
Parked here is: the phone is not in the driving state at all, or the car reports gear P and stands still. It takes
3 s of that to count, and ends with the first record that says otherwise, or when the car stops reporting.
"""
import time

import cereal.messaging as messaging
from cereal import car

SETTLE_S = 3.


class Parked:
  def __init__(self, params):
    self.params = params
    self.sm = messaging.SubMaster(["carState"])
    self.since = None
    self.offroad = True
    self.offroad_t = -100.

  def update(self):
    """True while the work may go on. Cheap, call it between pieces of work."""
    now = time.monotonic()
    self.sm.update(0)
    if now - self.offroad_t > 1.:
      self.offroad_t = now
      self.offroad = self.params.get_bool("IsOffroad")
    if self.offroad:
      self.since = None
      return True
    cs = self.sm["carState"]
    fresh = self.sm.alive["carState"]  # the car still reports
    in_park = fresh and cs.gearShifter == car.CarState.GearShifter.park and (cs.standstill or abs(cs.vEgo) < 0.1)
    if not in_park:
      self.since = None
      return False
    if self.since is None:
      self.since = now
    return now - self.since >= SETTLE_S
