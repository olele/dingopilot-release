#!/usr/bin/env python3
# dp - the phone has no battery and so no clock that survives a power cut: it boots in 1970 and only a network sets
# the time. On the road there is none, and everything logged until the next Wi-Fi carries a 1970 date. The gps knows
# the time: once it has a fix, an invalid system clock is set from it.
import time

from openpilot.common.time import MIN_DATE
from openpilot.system.swaglog import cloudlog

MIN_UNIX_S = MIN_DATE.timestamp()
MAX_UNIX_S = MIN_UNIX_S + 20 * 365 * 86400  # a receiver with a wrong week count is decades off
STEADY_FIXES = 3     # fixes in a row whose time advances with the phone's own clock
STEADY_ERROR_S = 1.
MAX_AGE_S = 2.       # a message older than this is not used


class GpsClock:
  def __init__(self, set_clock=None):
    self.set_clock = set_clock if set_clock is not None else lambda t: time.clock_settime(time.CLOCK_REALTIME, t)
    self.steady = 0
    self.last = None  # (gps time, monotonic time) of the last fix
    self.done = False  # the clock was set or found valid, nothing more to do in this boot

  def update(self, has_fix, gps_unix_s, age_s, wall_s=None, mono_s=None):
    """One gps message: whether it has a fix, its time, how long ago it was sent. Returns True when the clock was set."""
    if self.done:
      return False
    wall_s = time.time() if wall_s is None else wall_s
    mono_s = time.monotonic() if mono_s is None else mono_s
    if not has_fix or not (MIN_UNIX_S < gps_unix_s < MAX_UNIX_S) or not (0. <= age_s < MAX_AGE_S):
      self.steady, self.last = 0, None
      return False
    now_gps = gps_unix_s + age_s
    if self.last is not None and abs((now_gps - self.last[0]) - (mono_s - self.last[1])) < STEADY_ERROR_S:
      self.steady += 1
    else:
      self.steady = 1
    self.last = (now_gps, mono_s)
    if self.steady < STEADY_FIXES:
      return False

    self.done = True
    if wall_s > MIN_UNIX_S:
      # a network was first: the gps is only compared, which shows how far the two are apart
      cloudlog.event("gps_clock", set=False, system=round(wall_s, 1), gps=round(now_gps, 1), diff=round(now_gps - wall_s, 2))
      return False
    try:
      self.set_clock(now_gps)
    except OSError as e:
      cloudlog.event("gps_clock", set=False, error=repr(e)[:80], system=round(wall_s, 1), gps=round(now_gps, 1))
      return False
    # `before` and `mono` date everything this boot logged with the 1970 clock: real time = logged time + shift
    cloudlog.event("gps_clock", set=True, before=round(wall_s, 1), gps=round(now_gps, 1), shift=round(now_gps - wall_s, 1),
                   mono=round(mono_s, 1))
    return True
