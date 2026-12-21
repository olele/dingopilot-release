#!/usr/bin/env python3
import os
import time
from typing import NoReturn

from openpilot.common.realtime import set_core_affinity, set_realtime_priority

# RT shield - ensure CPU 3 always remains available for RT processes
#   runs as SCHED_FIFO with minimum priority to ensure kthreads don't
#   get scheduled onto CPU 3, but it's always preemptible by realtime
#   openpilot processes

# dp - the 1 us sleep, about 55 us in fact, costs 15 % of core 3 here and 10 % more in ksoftirqd/3 on the road.
# 100 us was tried on 2026-11-12: parked, with stand-in load, the control loop woke as promptly (bench/sim_core3.py),
# but the one drive with it had a 171 ms gap in the control loop (commIssue, soft disable) and a 29 ms one
# (steering command gap, lka_state 9), where the drives before showed 13 ms at most. Back to 1 us until the cause
# of those gaps is known
SLEEP_S = 0.000001


def main() -> NoReturn:
  set_core_affinity([int(os.getenv("CORE", "3")), ])
  set_realtime_priority(1)

  while True:
    time.sleep(SLEEP_S)

if __name__ == "__main__":
  main()
