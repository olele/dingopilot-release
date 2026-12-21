#!/usr/bin/env python3
"""Updates from the network, for a phone whose software came from there (the setup screen's Custom Software).

Such a phone holds /data/openpilot as a checkout of the release repository. A check asks the repository for its newest
release and takes only what changed. Installing never works on the running system: a copy is brought to the new
release beside it, checked, and then put in its place by two renames; the system before stays as
/data/openpilot.previous. The phone has no battery: should the power go between the two renames, the start script
written here puts the previous system back.

  /dev/shm/dp_update_cmd     the Software page writes "check" or "install"
  /dev/shm/dp_update_status  {"t", "source": "network" | "computer", "current", "available", "files", "state", "error", "checked"}

It works while the car is parked (see dp_parked.py) and the phone is online. A phone installed from the computer
(a release folder's install.sh) has no such checkout: nothing is offered there.

Also here, because they belong to installing: `reinstall()`, what the Software page's two buttons do, and the SSH
switch coming back after an install from the setup screen (its installer turns SSH off).
"""
import glob
import json
import os
import re
import shutil
import subprocess
import time

BASEDIR = os.getenv("DP_UPDATE_BASEDIR", "/data/openpilot")
NEW_DIR = BASEDIR + ".update"
PREVIOUS_DIR = BASEDIR + ".previous"
STATUS_PATH = os.getenv("DP_UPDATE_STATUS", "/dev/shm/dp_update_status")
CMD_PATH = os.getenv("DP_UPDATE_CMD", "/dev/shm/dp_update_cmd")
CONTINUE_PATH = "/data/data/com.termux/files/continue.sh"
SSH_KEEP_PATH = "/data/dp_ssh_keep"
MODE_PATH = "/data/dp_reinstall_mode"
CLOCK_VALID = 1700000000
CHECK_S = 24 * 3600
FREE_NEEDED = 3e9

CONTINUE_SH = """#!/usr/bin/bash

# dp_hold: nothing is started while this file exists
[ -f /data/dp_hold ] && exec sleep 100000000

# an update is two renames: should the power have gone between them, the system from before is put back
[ -d /data/openpilot ] || { [ -d /data/openpilot.previous ] && mv /data/openpilot.previous /data/openpilot; }

cd /data/openpilot
exec ./launch_openpilot.sh
"""


def git(*args, cwd=None, timeout=600):
  r = subprocess.run(["git", *args], cwd=cwd or BASEDIR, stdout=subprocess.PIPE, stderr=subprocess.PIPE, timeout=timeout)
  if r.returncode != 0:
    raise RuntimeError((r.stderr.decode(errors="replace").strip().split("\n") or ["git failed"])[-1][:120])
  return r.stdout.decode(errors="replace").strip()


def write_synced(path, text, mode=0o644):
  tmp = path + ".tmp"
  with open(tmp, "w") as f:
    f.write(text)
    f.flush()
    os.fsync(f.fileno())
  os.chmod(tmp, mode)
  os.replace(tmp, path)


def version_in(text):
  m = re.search(r'DP_VERSION\s*=\s*"([^"]+)"', text)
  return m.group(1) if m else ""


def current_version(base=None):
  try:
    with open(os.path.join(base or BASEDIR, "common/dp_version.py")) as f:
      return version_in(f.read())
  except OSError:
    return ""


def from_network():
  """A checkout of a release repository: made by the setup screen's installer, compiled, with its origin on the web."""
  try:
    return os.path.isdir(os.path.join(BASEDIR, ".git")) and os.path.exists(os.path.join(BASEDIR, "prebuilt")) and \
           (git("remote", "get-url", "origin").startswith("https://") or os.getenv("DP_UPDATE_TEST") == "1") and \
           not os.path.exists(os.path.join(BASEDIR, "SConstruct"))
  except Exception:
    return False


class Updater:
  def __init__(self):
    self.network = from_network()
    self.state = ""      # "", "checking", "downloading", "installing", "restarting"
    self.error = ""
    self.available = ""  # the version waiting on the server, "" when this is the newest
    self.target = ""     # its commit
    self.files = 0
    self.checked = 0
    self.write()

  def write(self):
    try:
      write_synced(STATUS_PATH, json.dumps({
        "t": int(time.time()), "source": "network" if self.network else "computer", "current": current_version(),
        "available": self.available, "files": self.files, "state": self.state, "error": self.error, "checked": self.checked,
        "previous": current_version(PREVIOUS_DIR)}))
    except OSError:
      pass

  def explain(self, e):
    if time.time() < CLOCK_VALID:
      return "clock not set yet"
    text = str(e)
    return "no connection" if any(w in text for w in ("resolve", "unreachable", "timed out", "Could not connect", "unable to access")) else text[:80]

  def check(self):
    if not self.network:
      return
    self.state, self.error = "checking", ""
    self.write()
    try:
      branch = git("rev-parse", "--abbrev-ref", "HEAD")
      git("fetch", "--depth=1", "origin", branch, timeout=1800)
      head, there = git("rev-parse", "HEAD"), git("rev-parse", "FETCH_HEAD")
      if there != head:
        self.target = there
        self.available = version_in(git("show", there + ":common/dp_version.py")) or there[:8]
        self.files = len([n for n in git("diff", "--name-only", head, there).split("\n") if n])
      else:
        self.target, self.available, self.files = "", "", 0
      if time.time() > CLOCK_VALID:
        self.checked = int(time.time())
    except Exception as e:
      self.error = self.explain(e)
    self.state = ""
    self.write()

  def install(self, reboot):
    if not self.network or not self.target:
      return False
    self.state, self.error = "installing", ""
    self.write()
    try:
      if shutil.disk_usage(os.path.dirname(BASEDIR)).free < FREE_NEEDED:
        raise RuntimeError("not enough free space")
      shutil.rmtree(NEW_DIR, ignore_errors=True)
      subprocess.check_call(["cp", "-a", BASEDIR, NEW_DIR])
      git("reset", "--hard", self.target, cwd=NEW_DIR)
      git("clean", "-fdxq", cwd=NEW_DIR)  # what python left behind of the old release
      if git("rev-parse", "HEAD", cwd=NEW_DIR) != self.target or git("status", "--porcelain", cwd=NEW_DIR) or \
         not all(os.path.exists(os.path.join(NEW_DIR, n)) for n in ("prebuilt", "launch_openpilot.sh", "selfdrive/manager/manager.py")):
        raise RuntimeError("the new release did not come out whole")
      subprocess.call(["sync"])
      write_synced(CONTINUE_PATH, CONTINUE_SH, 0o700) if os.path.isdir(os.path.dirname(CONTINUE_PATH)) else None
      shutil.rmtree(PREVIOUS_DIR, ignore_errors=True)
      os.rename(BASEDIR, PREVIOUS_DIR)
      os.rename(NEW_DIR, BASEDIR)
      subprocess.call(["sync"])
      self.state = "restarting"
      self.write()
      reboot()
      return True
    except Exception as e:
      shutil.rmtree(NEW_DIR, ignore_errors=True)
      self.error = self.explain(e)
      self.state = ""
      self.write()
      return False

  def take_command(self):
    try:
      os.replace(CMD_PATH, CMD_PATH + ".taken")
      with open(CMD_PATH + ".taken") as f:
        cmd = f.read().strip()
      os.remove(CMD_PATH + ".taken")
      return cmd
    except OSError:
      return ""


def reinstall(reboot):
  """The Software page's REINSTALL and ERASE. The phone's recovery does not wipe on request (it is TWRP), so it is done
  here. What sends the phone to its setup screen at the next start is the missing start script; the installer
  typed in there replaces /data/openpilot. "wipe" first removes what the phone holds of its owner: drives, settings,
  calibration, maps, logs, older systems, its identity towards the cloud. Wi-Fi networks stay either way."""
  try:
    with open(MODE_PATH) as f:
      mode = f.read().strip()
  except OSError:
    mode = "keep"
  try:
    ssh = subprocess.check_output(["getprop", "persist.neos.ssh"]).decode().strip() == "1"
  except Exception:
    ssh = False
  if mode == "wipe":
    for path in ["/data/media/0/realdata", "/data/media/0/osm", "/data/params", "/data/log", "/data/community"] + \
                glob.glob("/data/dp_*") + glob.glob("/data/openpilot.*") + glob.glob("/data/openpilot_*"):
      if os.path.isdir(path) and not os.path.islink(path):
        shutil.rmtree(path, ignore_errors=True)
      else:
        try:
          os.remove(path)
        except OSError:
          pass
  elif ssh:
    write_synced(SSH_KEEP_PATH, "1")  # the installer turns SSH off: as it was, at the next start
  try:
    os.remove(MODE_PATH)
  except OSError:
    pass
  try:
    os.remove(CONTINUE_PATH)
  except OSError:
    pass
  subprocess.call(["sync"])
  reboot()


def first_start():
  """Once per start: SSH as it was before a reinstall, the start script that survives a power cut during an update,
  and the system from two updates ago goes."""
  if os.path.exists(SSH_KEEP_PATH):
    subprocess.call(["setprop", "persist.neos.ssh", "1"])
    os.remove(SSH_KEEP_PATH)
  try:
    with open(CONTINUE_PATH) as f:
      old = f.read()
    if old != CONTINUE_SH:
      write_synced(CONTINUE_PATH, CONTINUE_SH, 0o700)
  except OSError:
    pass
  shutil.rmtree(NEW_DIR, ignore_errors=True)


def main():
  from openpilot.common.params import Params
  from openpilot.selfdrive.dragonpilot.dp_parked import Parked
  from openpilot.system.swaglog import cloudlog
  params = Params()
  parked = Parked(params)
  first_start()
  updater = Updater()
  cloudlog.event("dp_updater", source="network" if updater.network else "computer", version=current_version())
  started = time.monotonic()
  while True:
    cmd = updater.take_command()
    ok = parked.update()
    if cmd and not ok:
      updater.error = "put the car in P"
      updater.write()
    elif cmd == "check":
      updater.check()
    elif cmd == "install":
      if not updater.target:
        updater.check()
      before = current_version()
      if updater.install(lambda: params.put_bool("DoReboot", True)):
        cloudlog.event("dp_update_installed", before=before, after=updater.available)
        time.sleep(60)
    elif ok and updater.network and time.monotonic() - started > 120 and time.time() > CLOCK_VALID and \
         time.time() - updater.checked > CHECK_S and not updater.error:
      updater.check()  # once a day by itself: only the question, the download waits for the button
    else:
      updater.write()
    time.sleep(1.)


if __name__ == "__main__":
  main()
