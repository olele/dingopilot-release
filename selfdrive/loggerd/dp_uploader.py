#!/usr/bin/env python3
"""Sends the logged drives to the dingopilot cloud while the car is parked.

openpilot's own uploader does the work, pointed at our server and with a registration of its own: the device's
DongleId stays "UnregisteredDevice", so nothing else on the phone starts talking to a server.

While it may talk to the server it also reports in once a minute: that it is there, how much is left to send, and
the phone's settings when they changed, so the people who look after the phone see what it is set to.

Plain files in /data switch it, the settings write them:
  dp_cloud_upload   "1" connects and uploads, anything else or no file: nothing leaves the phone
It works while the car is parked: not in the driving state, or in gear P and standing still.
  dp_cloud_video    "0" keeps the road video on the phone, only the drive logs go
  dp_cloud_metered  "1" also uploads over a connection the phone calls metered (a hotspot)
  dp_cloud_host     another server than the default
"""
import base64
import hashlib
import json
import os
import random
import threading
import time
from datetime import datetime, timedelta

import jwt
import requests

import cereal.messaging as messaging
from cereal import log
from openpilot.common.basedir import PERSIST
from openpilot.common.dp_version import DP_VERSION
from openpilot.common.params import Params
from openpilot.selfdrive.dragonpilot.dp_parked import Parked
from openpilot.selfdrive.loggerd.config import ROOT
from openpilot.selfdrive.loggerd.uploader import Uploader
from openpilot.system.hardware import HARDWARE
from openpilot.system.swaglog import cloudlog

NetworkType = log.DeviceState.NetworkType
DEFAULT_HOST = "https://dingo.21kol.com"
DATA = os.getenv("DP_CLOUD_DATA", "/data")
IDENTITY_PATH = os.path.join(DATA, "dp_cloud_identity")  # the server and the id it gave this phone
STATE_PATH = "/dev/shm/dp_cloud_status"  # for the home screen and the settings page
CMD_PATH = "/dev/shm/dp_cloud_cmd"  # from the settings page: pair, confirm, reject, unpair, restore, keep
# A phone that meets the server without an identity of its own was wiped and installed again (or is new). While this
# file is there it sends none of its settings, so the copy the server holds from before stays, and offers to bring
# that copy back (Settings > Dingopilot > Cloud). "restore" or "keep" on the page ends it.
FRESH_PATH = os.path.join(DATA, "dp_cloud_fresh")
MAP_CMD_PATH = "/dev/shm/dp_map_cmd"
LAST_SYNC_PATH = os.path.join(DATA, "dp_cloud_last_sync")  # when everything had been sent, kept over a restart
IDLE_S = 60.
HEARTBEAT_S = 60.
PARAMS_DIR = os.getenv("DP_CLOUD_PARAMS", "/data/params/d")
MAPS_PATH = "/data/media/0/osm/tiles/installed.json"
# not settings: who the phone is, what it learned, what the running system keeps there
PARAMS_SKIP = {
  "DongleId", "HardwareSerial", "IMEI", "SubscriberInfo", "GithubSshKeys", "GithubUsername", "AthenadPid",
  "AthenadUploadQueue", "AthenadRecentlyViewedRoutes", "ApiCache_Device", "ApiCache_DriveStats", "ApiCache_NavDestinations",
  "CarParams", "CarParamsCache", "CarParamsPersistent", "CarParamsPrevRoute", "CarVin", "LiveParameters",
  "LiveTorqueParameters", "LiveTorqueCarParams", "LastGPSPosition", "LastUpdateTime", "LastUpdateException",
  "LastAthenaPingTime", "LastPowerDropDetected", "LastSystemShutdown", "LastManagerExitReason", "IsOnroad", "IsOffroad",
  "IsEngaged", "IsTakingSnapshot", "IsDriverViewEnabled", "BootCount", "CurrentRoute", "CurrentBootlog", "GitCommit",
  "GitBranch", "GitRemote", "GitDiff", "Version", "TermsVersion", "TrainingVersion", "InstallDate", "NetworkMetered",
  "PandaSignatures", "PandaHeartbeatLost", "UbloxAvailable", "UpdateAvailable", "UpdateFailedCount", "UpdaterState",
  "UpdaterFetchAvailable", "UpdaterTargetBranch", "UpdaterAvailableBranches", "UpdaterCurrentDescription",
  "UpdaterCurrentReleaseNotes", "UpdaterNewDescription", "UpdaterNewReleaseNotes", "DoReboot", "DoShutdown", "DoUninstall",
  "ForcePowerDown", "PrimeType", "dp_car_list", "dp_reset_conf",
}
SETTING_FILES = ("dp_speed_limit_priority", "dp_mapd_roundabout", "dp_map_schedule", "dp_cloud_video", "dp_cloud_metered")
COUNTER_FILES = ("dp_engaged_distance_m", "dp_total_share", "dp_route_number")


def flag(name, default=""):
  try:
    with open(os.path.join(DATA, name)) as f:
      return f.read().strip()
  except OSError:
    return default


class CloudApi:
  """What Uploader asks of common.api.Api, towards our server and with our id."""

  def __init__(self, host, dongle_id=""):
    self.host = host.rstrip("/")
    self.dongle_id = dongle_id
    with open(PERSIST + "/comma/id_rsa") as f:
      self.private_key = f.read()

  def sign(self, payload):
    token = jwt.encode(payload, self.private_key, algorithm="RS256")
    return token.decode("utf8") if isinstance(token, bytes) else token

  def get_token(self, expiry_hours=1):
    now = datetime.utcnow()
    return self.sign({"identity": self.dongle_id, "nbf": now, "iat": now, "exp": now + timedelta(hours=expiry_hours)})

  def request(self, method, endpoint, timeout=None, access_token=None, **params):
    headers = {"User-Agent": "dingopilot-" + DP_VERSION}
    if access_token is not None:
      headers["Authorization"] = "JWT " + access_token
    return requests.request(method, self.host + "/" + endpoint, timeout=timeout, headers=headers, params=params)

  def get(self, *args, **kwargs):
    return self.request("GET", *args, **kwargs)

  def register(self):
    # the serial is read from the hardware here: the HardwareSerial parameter can be another phone's after a clone
    serial = HARDWARE.get_serial()
    with open(PERSIST + "/comma/id_rsa.pub") as f:
      public_key = f.read()
    token = self.sign({"register": True, "exp": datetime.utcnow() + timedelta(hours=1)})
    r = self.request("POST", "v2/pilotauth/", timeout=15, imei="", imei2="", serial=serial, public_key=public_key,
                     register_token=token, device_type=HARDWARE.get_device_type(), dp_version=DP_VERSION)
    if r.status_code != 200:
      raise RuntimeError(f"registration refused: {r.status_code} {r.text[:120]}")
    self.dongle_id = r.json()["dongle_id"]
    return self.dongle_id


def read_text(path, limit=4000):
  try:
    with open(path, "rb") as f:
      raw = f.read(limit + 1)
  except OSError:
    return None
  if len(raw) > limit:
    return None
  try:
    text = raw.decode("utf8")
  except UnicodeDecodeError:
    return None
  return text if text.isprintable() or "\n" in text and text.replace("\n", "").isprintable() else None


def settings_snapshot():
  """What the phone is set to, as the settings pages write it. The calibration goes along for this phone's own use."""
  params = {}
  try:
    names = sorted(os.listdir(PARAMS_DIR))
  except OSError:
    names = []
  for name in names:
    if name in PARAMS_SKIP or name.startswith("."):
      continue
    path = os.path.join(PARAMS_DIR, name)
    if name == "CalibrationParams":
      try:
        with open(path, "rb") as f:
          params[name] = "base64:" + base64.b64encode(f.read(4000)).decode()
      except OSError:
        pass
      continue
    text = read_text(path)
    if text is not None:
      params[name] = text.strip()
  files = {name: (read_text(os.path.join(DATA, name)) or "").strip() for name in SETTING_FILES
           if os.path.exists(os.path.join(DATA, name))}
  maps = {}
  try:
    with open(MAPS_PATH) as f:
      maps = {k: v.get("date", "") for k, v in json.load(f).get("regions", {}).items()}
  except (OSError, ValueError):
    pass
  settings = {"params": params, "files": files, "maps": maps}
  digest = hashlib.sha1(json.dumps(settings, sort_keys=True).encode()).hexdigest()[:16]
  counters = {name: (read_text(os.path.join(DATA, name)) or "").strip() for name in COUNTER_FILES
              if os.path.exists(os.path.join(DATA, name))}
  return settings, digest, counters


def write_file(path, data, mode=0o644):
  """On the disk before it counts: the power is cut without warning."""
  tmp = path + ".tmp"
  with open(tmp, "wb") as f:
    f.write(data if isinstance(data, bytes) else str(data).encode())
    f.flush()
    os.fsync(f.fileno())
  os.chmod(tmp, mode)
  os.replace(tmp, path)


def number(text):
  try:
    return float(str(text).split()[-1])
  except (ValueError, IndexError):
    return -1.


def restore_counters(counters, names=COUNTER_FILES):
  """Distances driven and the number drives are named by: taken from the server where it holds more."""
  done = []
  for name in names:
    there = str((counters or {}).get(name, "")).strip()
    if name not in COUNTER_FILES or number(there) <= number(read_text(os.path.join(DATA, name)) or ""):
      continue
    write_file(os.path.join(DATA, name), there)
    done.append(name)
  return done


def apply_settings(settings):
  """Puts a copy from the server in place. The software reads most of it at its start: a restart follows."""
  count = 0
  for name, value in (settings.get("params") or {}).items():
    if name in PARAMS_SKIP or "/" in name or name.startswith("."):
      continue
    data = base64.b64decode(value[7:]) if isinstance(value, str) and value.startswith("base64:") else str(value).encode()
    write_file(os.path.join(PARAMS_DIR, name), data, 0o600)
    count += 1
  for name, value in (settings.get("files") or {}).items():
    if name in SETTING_FILES:
      write_file(os.path.join(DATA, name), value)
      count += 1
  regions = [r for r in (settings.get("maps") or {}) if r.replace("-", "").isalnum()]
  if regions:  # the maps the phone had: the downloader fetches them while parked
    with open(MAP_CMD_PATH, "a") as f:
      f.write("".join(f"download {r}\n" for r in regions))
  return count, regions


def identity(host):
  """The id this server knows the phone by, asked for once and again when the server or the software changed."""
  try:
    with open(IDENTITY_PATH) as f:
      saved = json.load(f)
  except (OSError, ValueError):
    saved = {}
  if saved.get("host") == host and saved.get("version") == DP_VERSION and saved.get("dongle_id"):
    return saved["dongle_id"]
  dongle_id = CloudApi(host).register()
  if not saved:
    write_file(FRESH_PATH, "1")
  tmp = IDENTITY_PATH + ".tmp"
  with open(tmp, "w") as f:
    json.dump({"host": host, "version": DP_VERSION, "dongle_id": dongle_id}, f)
    f.flush()
    os.fsync(f.fileno())
  os.replace(tmp, IDENTITY_PATH)
  cloudlog.event("cloud_registered", host=host, dongle_id=dongle_id, version=DP_VERSION)
  return dongle_id


class CloudUploader(Uploader):
  def __init__(self, host, dongle_id, root, video):
    self.dongle_id = dongle_id
    self.api = CloudApi(host, dongle_id)
    self.root = root
    self.upload_thread = None
    self.last_resp = None
    self.last_exc = None
    self.immediate_size = 0
    self.immediate_count = 0
    self.last_time = 0
    self.last_speed = 0
    self.last_filename = ""
    self.immediate_folders = ["crash/", "boot/"]
    # the drive log first: the page shows a drive from it alone, the video follows
    self.immediate_priority = {"qlog.bz2": 0, "qcamera.ts": 1} if video else {"qlog.bz2": 0}

  def next_file_to_upload(self):
    # every drive log before any video: Uploader takes a segment's log and its video together
    files = list(self.list_upload_files())
    for _, key, fn in files:
      if any(f in fn for f in self.immediate_folders):
        return key, fn
    for wanted in sorted(self.immediate_priority, key=self.immediate_priority.get):
      for name, key, fn in files:
        if name == wanted:
          return key, fn
    return None


class Link:
  """The phone's word to the server once a minute, and what the screen shows of it."""

  def __init__(self):
    self.connected = False
    self.approved = True  # until the server says otherwise
    self.last_ok = 0
    self.next_t = 0.
    self.known_hash = None  # the settings the server holds
    try:
      with open(LAST_SYNC_PATH) as f:
        self.last_sync = int(f.read().strip() or 0)
    except (OSError, ValueError):
      self.last_sync = 0
    self.shown = {}
    # whose phone this is: the masked address of the account it is paired with, and a pairing under way
    self.owner = ""
    self.pair_code = ""     # shown on the phone, to be typed on the web page
    self.pair_expires = 0
    self.pair_claim = ""    # who typed it there, waiting for a yes on the phone
    self.pair_error = ""
    # a copy of the settings from before a wipe, offered on the settings page
    self.restore_at = 0
    self.restore_params = 0
    self.restore_state = ""  # "", "restoring", "restored", or what went wrong

  def write(self, **state):
    self.shown = dict(state)
    try:
      tmp = STATE_PATH + ".tmp"
      with open(tmp, "w") as f:
        if self.pair_code and time.time() > self.pair_expires:
          self.pair_code, self.pair_claim = "", ""
        json.dump(dict(state, owner=self.owner, pair_code=self.pair_code, pair_expires=self.pair_expires,
                       pair_claim=self.pair_claim, pair_error=self.pair_error, restore_at=self.restore_at,
                       restore_params=self.restore_params, restore_state=self.restore_state,
                       connected=self.connected, approved=self.approved, last_ok=self.last_ok,
                       last_sync=self.last_sync, t=int(time.time())), f)
      os.replace(tmp, STATE_PATH)
    except OSError:
      pass

  def synced(self):
    now = int(time.time())
    if now > 1600000000 and now - self.last_sync > 30:
      self.last_sync = now
      try:
        with open(LAST_SYNC_PATH, "w") as f:
          f.write(str(now))
      except OSError:
        pass

  def heartbeat(self, uploader, state, force=False):
    now = time.monotonic()
    if not force and now < self.next_t:
      return
    self.next_t = now + HEARTBEAT_S
    settings, digest, counters = settings_snapshot()
    body = {"state": state, "waiting": uploader.immediate_count, "waiting_mb": round(uploader.immediate_size / 1e6, 1),
            "version": DP_VERSION, "last_sync": self.last_sync, "settings_hash": digest, "counters": counters}
    fresh = os.path.exists(FRESH_PATH)
    if fresh:
      body = dict(body, fresh=True, settings_hash="", counters={})
    elif digest != self.known_hash:
      body["settings"] = settings
    try:
      r = requests.post(f"{uploader.api.host}/v1/devices/{uploader.dongle_id}/heartbeat", json=body, timeout=15,
                        headers={"Authorization": "JWT " + uploader.api.get_token(), "User-Agent": "dingopilot-" + DP_VERSION})
      if r.status_code == 401:
        raise PermissionError("the server does not know this phone")
      r.raise_for_status()
      answer = r.json()
      self.connected, self.last_ok = True, int(time.time())
      self.approved = bool(answer.get("approved", True))
      self.known_hash = answer.get("settings_hash")
      self.owner = answer.get("owner") or ""
      pair = answer.get("pair") or {}
      self.pair_claim = pair.get("by", "") if pair.get("state") == "claimed" else ""
      if self.owner or not pair:
        self.pair_code = ""
      if fresh and self.approved:
        offer = answer.get("restore")
        # the number drives are named by comes back by itself: a name used twice would write over a drive on the server
        restore_counters(answer.get("counters"), ("dp_route_number",))
        if offer:
          self.restore_at, self.restore_params = int(offer.get("at", 0)), int(offer.get("params", 0))
        else:  # the server holds nothing of this phone: a new one
          os.remove(FRESH_PATH)
          self.next_t = 0.
      elif not fresh:
        self.restore_at = self.restore_params = 0
    except PermissionError:
      self.connected = False
      raise
    except Exception:
      self.connected = False


def pause(exit_event, link, seconds):
  """Waits, but not past a request from the settings page, and not long while someone is pairing."""
  if link.pair_code:
    seconds = min(seconds, 2.)
    link.next_t = min(link.next_t, time.monotonic() + 3.)
  end = time.monotonic() + seconds
  while not exit_event.is_set() and time.monotonic() < end:
    if os.path.exists(CMD_PATH):
      return
    exit_event.wait(min(0.3, max(0.01, end - time.monotonic())))


def take_command():
  try:
    os.replace(CMD_PATH, CMD_PATH + ".taken")
    with open(CMD_PATH + ".taken") as f:
      cmd = f.read().strip()
    os.remove(CMD_PATH + ".taken")
    return cmd
  except OSError:
    return ""


def restore_command(link, uploader, cmd, params):
  """The answer at the phone to the offered copy: bring it back and restart, or keep what is here."""
  if not os.path.exists(FRESH_PATH):
    return
  try:
    if cmd == "restore":
      link.restore_state = "restoring"
      link.write(**link.shown)
      r = requests.get(f"{uploader.api.host}/v1/devices/{uploader.dongle_id}/settings/latest", timeout=20,
                       headers={"Authorization": "JWT " + uploader.api.get_token(), "User-Agent": "dingopilot-" + DP_VERSION})
      r.raise_for_status()
      answer = r.json()
      count, regions = apply_settings(answer["settings"])
      counters = restore_counters(answer.get("counters"))
      cloudlog.event("cloud_restore", at=answer.get("at"), written=count, maps=regions, counters=counters)
      link.restore_state = "restored"
    else:
      cloudlog.event("cloud_restore", kept=True)
      link.restore_state = ""
    os.remove(FRESH_PATH)
    link.restore_at = link.restore_params = 0
    link.next_t = 0.
    if cmd == "restore":
      link.write(**link.shown)
      time.sleep(2.)  # the page shows it
      params.put_bool("DoReboot", True)
  except Exception as e:
    link.restore_state = "no connection" if isinstance(e, requests.RequestException) else str(e)[:60]
    cloudlog.event("cloud_restore", error=str(e)[:120])


def pair_command(link, uploader, cmd):
  """What the person at the phone asked for on the settings page. The server makes the code, nothing here does."""
  action = {"pair": "code", "confirm": "confirm", "reject": "reject", "unpair": "unpair"}.get(cmd)
  if action is None:
    return
  link.pair_error = ""
  try:
    r = requests.post(f"{uploader.api.host}/v1/devices/{uploader.dongle_id}/pair/{action}", json={}, timeout=15,
                      headers={"Authorization": "JWT " + uploader.api.get_token(), "User-Agent": "dingopilot-" + DP_VERSION})
    answer = r.json() if r.content else {}
    if action == "code":
      if r.status_code == 200:
        link.pair_code, link.pair_expires, link.pair_claim = answer["code"], int(time.time()) + int(answer.get("seconds", 300)), ""
      elif r.status_code == 409:
        link.owner = answer.get("owner", link.owner)
      elif r.status_code == 403:
        link.pair_error = "waiting for approval"
      else:
        link.pair_error = f"server answered {r.status_code}"
    elif r.status_code == 200:
      link.owner = answer.get("owner", "") if action == "confirm" else ("" if action == "unpair" else link.owner)
      link.pair_code, link.pair_claim = "", ""
    else:
      link.pair_error = f"server answered {r.status_code}"
    cloudlog.event("cloud_pair", action=action, status=r.status_code)
  except Exception as e:
    link.pair_error = "no connection"
    cloudlog.event("cloud_pair", action=action, error=str(e)[:80])
  link.next_t = 0.  # the next report says how it stands


def uploader_fn(exit_event):
  params = Params()
  sm = messaging.SubMaster(["deviceState"])
  parked = Parked(params)
  link = Link()
  uploader = None
  made_for = None
  backoff = 1.
  sent = 0

  while not exit_event.is_set():
    sm.update(0)
    cmd = take_command()
    if cmd:
      if uploader is not None and link.connected and parked.update():
        if cmd in ("restore", "keep"):
          restore_command(link, uploader, cmd, params)
        else:
          pair_command(link, uploader, cmd)
      else:
        link.pair_error = "not connected"
      link.write(**link.shown)
    host = flag("dp_cloud_host", DEFAULT_HOST) or DEFAULT_HOST
    video = flag("dp_cloud_video", "1") != "0"
    if flag("dp_cloud_upload") != "1":
      link.connected = False
      link.write(state="off")
      pause(exit_event, link, IDLE_S / 6)
      continue
    if not parked.update():
      # one file is the unit of work, a megabyte or two: the check comes again before the next one
      link.write(state="driving")
      pause(exit_event, link, 1.)
      continue
    network = sm["deviceState"].networkType
    if network == NetworkType.none or (sm["deviceState"].networkMetered and flag("dp_cloud_metered") != "1"):
      link.connected = False
      link.write(state="no network" if network == NetworkType.none else "metered")
      pause(exit_event, link, IDLE_S / 6)
      continue

    ok = False
    try:
      if uploader is None or made_for != (host, video):
        uploader = CloudUploader(host, identity(host), ROOT, video)
        made_for = (host, video)
        link.next_t = 0.
      d = uploader.next_file_to_upload()  # also counts what waits
      link.heartbeat(uploader, "uploading" if d is not None else "done")
      if not link.connected:
        link.write(state="no server", dongle_id=uploader.dongle_id)
        pause(exit_event, link, IDLE_S / 2)
        continue
      if not link.approved:
        link.write(state="pending", dongle_id=uploader.dongle_id, waiting=uploader.immediate_count)
        link.next_t = min(link.next_t, time.monotonic() + 15.)  # asks again soon, someone is approving it now
        pause(exit_event, link, 5.)
        continue
      if d is None:
        if link.shown.get("state") != "done":
          link.synced()
          link.heartbeat(uploader, "done", force=True)
        link.write(state="done", dongle_id=uploader.dongle_id, sent=sent, waiting=0, waiting_mb=0)
        pause(exit_event, link, IDLE_S / 3)
        continue
      key, fn = d
      link.write(state="uploading", dongle_id=uploader.dongle_id, file=key, waiting=uploader.immediate_count,
                 waiting_mb=round(uploader.immediate_size / 1e6, 1), sent=sent)
      ok = uploader.upload(key, fn, getattr(network, "raw", network))
      if not ok and uploader.last_resp is not None and uploader.last_resp.status_code == 401:
        raise PermissionError("the server does not know this phone")
    except PermissionError:
      # the server does not know this phone (any more): ask again
      try:
        os.remove(IDENTITY_PATH)
      except OSError:
        pass
      uploader = None
    except Exception as e:
      cloudlog.exception("cloud_upload_error")
      link.write(state="error", error=str(e)[:120])

    if ok:
      sent += 1
      backoff = 1.
    else:
      pause(exit_event, link, backoff + random.uniform(0, backoff))
      backoff = min(backoff * 2, 300.)


def main():
  try:
    os.nice(10)  # it also runs with the car on, in P: never in the way of the driving processes
  except OSError:
    pass
  uploader_fn(threading.Event())


if __name__ == "__main__":
  main()
