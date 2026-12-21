#!/usr/bin/env python3
# Low priority performance sampler, writes one json line every 10 s for checking drives afterwards.
# Each line also carries one sample per second of the cpu cores and the model, short load spikes vanish in a 10 s average.
import glob
import json
import os
import sys
import time

import psutil

sys.path.insert(0, "/data/openpilot")  # started before the launch script sets PYTHONPATH

LOG = "/data/perf.log"
MAX_BYTES = 20 * 1024 * 1024
PERIOD_S = 10
TOP_PROCESSES = 14  # 8 hid half of the load of cores 0 and 1: the android services, the camera daemon, kernel threads
UI_THREADS = 5
NAME_SCANS = 3
CLK_TCK = os.sysconf("SC_CLK_TCK")
# The phone has no battery: a dip of the supply resets it at once. The supply is measured at the battery
# terminals every second, and why the phone last switched off is kept for every boot, the pmic only reports
# the last one and the kernel log loses it within minutes
VBAT = "/sys/class/power_supply/battery/voltage_now"
POWER_LOG = "/data/power_reasons.log"
# With power applied the phone shows the boot logo, restarts and only then comes up. The kernel log of the boot
# before this one survives a restart in pstore: how long it ran, what mode it started in and how it ended
PSTORE = "/sys/fs/pstore/console-ramoops"
PREV_BOOT_LOG = "/data/prev_boot.log"
PREV_BOOT_WORDS = ("Kernel command line", "androidboot.mode", "charger", "healthd", "Restarting system", "reboot",
                   "Power-on reason", "Power-off reason", "UVLO", "panic", "powerctl", "shutdown", "Going down")


def model_sock():
  # this process starts before the rest of the boot is done, so a failure here is retried
  try:
    import cereal.messaging as messaging
    socks = (messaging.sub_sock("modelV2", conflate=False), messaging.sub_sock("longitudinalPlan", conflate=False),
             messaging.sub_sock("controlsState", conflate=False))
    return messaging, socks, None
  except Exception as e:
    return None, None, repr(e)[:120]


def plan_sample(messaging, socks):
  """The planner and the control loop of the last second: plans published, the longest time from a model frame to
     its plan in ms, control loops published. 20, a few ms and 100 when nothing is late."""
  if socks is None:
    return None, None, None
  try:
    plans = [m.longitudinalPlan for m in messaging.drain_sock(socks[1])]
    controls = len(messaging.drain_sock_raw(socks[2]))
  except Exception:
    return None, None, None
  return len(plans), (round(max(p.processingDelay for p in plans) * 1000, 1) if plans else None), controls


def model_sample(messaging, sock):
  # the model frames of the last second, their count is the real model rate
  if sock is None:
    return None, None, None
  try:
    models = [m.modelV2 for m in messaging.drain_sock(sock[0])]
  except Exception:
    return None, None, None
  if not models:
    return 0, None, None
  return len(models), round(max(m.modelExecutionTime for m in models) * 1000, 1), round(max(m.frameDropPerc for m in models), 1)


def vbat():
  try:
    with open(VBAT) as f:
      return round(int(f.read().strip()) / 1e6, 3)
  except (OSError, ValueError):
    return None


def save_power_reasons():
  """The pmic's power-on and power-off reasons of this boot, from the kernel log, appended to POWER_LOG."""
  try:
    import subprocess
    out = subprocess.run(["dmesg"], capture_output=True, text=True, timeout=10).stdout
    lines = [l.strip() for l in out.split("\n") if "Power-on reason" in l or "Power-off reason" in l]
    with open(POWER_LOG, "a") as f:
      f.write(json.dumps({"t": round(time.time()), "up": round(time.monotonic()), "reasons": lines}) + "\n")
  except Exception:
    pass


def process_times(names):
  """{pid: (name, cpu seconds)} of every process, from one read of /proc/<pid>/stat each. psutil opened four
     files per process and built an object for each of the 400 on this phone, 0.66 s of cpu every 10 s; a
     command line is only read in the first scans of a process, while it may still become another program or
     rename itself. `names` is that memory, kept by the caller."""
  cur = {}
  alive = {}
  for pid in os.listdir("/proc"):
    if not pid.isdigit():
      continue
    try:
      with open(f"/proc/{pid}/stat") as f:
        stat = f.read()
      close = stat.rindex(")")
      fields = stat[close + 2:].split()
      key = (pid, fields[19])  # the start time tells a reused pid from the process that had it
      name, scans = names.get(key, (None, 0))
      if scans < NAME_SCANS:
        with open(f"/proc/{pid}/cmdline", "rb") as f:
          cmdline = f.read().replace(b"\0", b" ").decode(errors="replace").strip()
        # kernel threads have no command line, their name is kept in brackets
        name = cmdline[:30] or f"[{stat[stat.index('(') + 1:close]}]"
      alive[key] = (name, scans + 1)
      cur[int(pid)] = (name, (int(fields[11]) + int(fields[12])) / CLK_TCK)
    except (OSError, ValueError, IndexError):
      pass
  names.clear()
  names.update(alive)
  return cur


def thread_times(pid):
  """{thread id: (name, cpu seconds)} of one process: which thread of the ui the load is in."""
  out = {}
  for path in glob.glob(f"/proc/{pid}/task/*/stat"):
    try:
      with open(path) as f:
        stat = f.read()
      fields = stat[stat.rindex(")") + 2:].split()
      out[path.split("/")[4]] = (stat[stat.index("(") + 1:stat.rindex(")")], (int(fields[11]) + int(fields[12])) / CLK_TCK)
    except (OSError, ValueError, IndexError):
      pass
  return out


def save_previous_boot():
  """What the boot before this one did, from the kernel log pstore kept: appended to PREV_BOOT_LOG."""
  try:
    with open(PSTORE, errors="replace") as f:
      lines = f.read().split("\n")
    stamps = [float(l[1:l.index("]")]) for l in lines if l.startswith("[") and "]" in l[:16] and l[1:l.index("]")].strip().replace(".", "").isdigit()]
    marked = [l[:1500] for l in lines if any(w in l for w in PREV_BOOT_WORDS)]
    with open(PREV_BOOT_LOG, "a") as f:
      f.write(json.dumps({"t": round(time.time()), "up": round(time.monotonic()), "prev_lines": len(lines),
                          "prev_first_s": stamps[0] if stamps else None, "prev_last_s": stamps[-1] if stamps else None,
                          "marked": marked[:40] + marked[-40:] if len(marked) > 80 else marked,
                          "tail": [l[:300] for l in lines[-25:]]}) + "\n")
  except Exception as e:
    try:
      with open(PREV_BOOT_LOG, "a") as f:
        f.write(json.dumps({"t": round(time.time()), "up": round(time.monotonic()), "error": repr(e)[:200]}) + "\n")
    except Exception:
      pass


def thermal():
  out = {}
  for path in glob.glob("/sys/class/thermal/thermal_zone*"):
    try:
      with open(path + "/type") as f:
        name = f.read().strip()
      if name in ("msm_therm", "pm8994_tz", "tsens_tz_sensor4", "tsens_tz_sensor7", "tsens_tz_sensor10", "tsens_tz_sensor12"):
        with open(path + "/temp") as f:
          out[name] = int(f.read().strip())
    except (OSError, ValueError):
      pass
  return out


def main():
  save_power_reasons()
  save_previous_boot()
  os.nice(19)
  os.sched_setaffinity(0, [0])
  psutil.cpu_percent(percpu=True)
  procs = {}
  names = {}
  ui_threads = {}
  messaging, sock, sock_error = None, None, None
  while True:
    if sock is None:
      messaging, sock, sock_error = model_sock()
    fast = []
    for _ in range(PERIOD_S):
      time.sleep(1)
      # the supply voltage stays the last value of a sample
      fast.append([round(time.monotonic(), 1), psutil.cpu_percent(percpu=True), *model_sample(messaging, sock),
                   *plan_sample(messaging, sock), vbat()])
    try:
      cur = process_times(names)
      top = sorted(((round(100 * (v[1] - procs[k][1]) / PERIOD_S, 1), v[0]) for k, v in cur.items() if k in procs),
                   reverse=True)[:TOP_PROCESSES]
      procs = cur
      ui_pid = next((k for k, v in cur.items() if v[0].endswith("_ui")), None)
      cur_threads = thread_times(ui_pid) if ui_pid is not None else {}
      ui_top = sorted(((round(100 * (v[1] - ui_threads[k][1]) / PERIOD_S, 1), v[0]) for k, v in cur_threads.items()
                       if k in ui_threads), reverse=True)[:UI_THREADS]
      ui_threads = cur_threads
      try:
        with open("/data/params/d/IsOnroad") as f:
          onroad = f.read().strip() == "1"
      except OSError:
        onroad = False
      row = {"t": round(time.time()), "up": round(time.monotonic()), "onroad": onroad,
             "cpu": [round(sum(s[1][i] for s in fast) / len(fast), 1) for i in range(len(fast[0][1]))],
             "mem": psutil.virtual_memory().percent, "temp": thermal(), "top": top, "fast": fast}
      volts = [s[-1] for s in fast if s[-1] is not None]
      if volts:
        row["vbat_min"], row["vbat_avg"] = min(volts), round(sum(volts) / len(volts), 3)
      if ui_top:
        row["ui_threads"] = ui_top
      if sock_error is not None:
        row["model_error"] = sock_error
      if os.path.exists(LOG) and os.path.getsize(LOG) > MAX_BYTES:
        os.replace(LOG, LOG + ".1")
      with open(LOG, "a") as f:
        f.write(json.dumps(row) + "\n")
    except Exception:
      pass


if __name__ == "__main__":
  main()
