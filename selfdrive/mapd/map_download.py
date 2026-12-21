#!/usr/bin/env python3
"""Downloads and updates the road maps (selfdrive/mapd/lib/tiles.py reads them). Runs only while parked.

The settings page and this process talk through plain files:

  /dev/shm/dp_map_cmd         the page appends a line: "download <region>", "remove <region>", "update", "cancel"
  /data/dp_map_schedule       0 by hand (default), 1 every week, 2 every month: look for newer maps and get them
  /dev/shm/dp_map_status      written here every second, json: what is being done and the state of every region
  <osm>/catalog.json          the last list of regions from the server, the page builds its rows from it
  <osm>/tiles/installed.json  what is on the phone: {"regions": {id: {sha256, date, files}}, "wanted": [ids],
                              "checked": time of the last look at the server}

A region is one archive of map files. Neighbouring regions share the files along their border, so a file is removed
only when no region left on the phone lists it. A region stays "wanted" until it is on the phone, so a download cut
short by driving off goes on at the next stop, from where it stopped. An update only ever concerns the regions that
are on the phone: each one whose archive on the server differs from the one installed is fetched again.
"""
import hashlib
import json
import os
import tarfile
import time
import urllib.request

BASE_URL = "https://github.com/olele/dpmap-tiles/releases/download/maps/"
OSM_DIR = "/data/media/0/osm"
TILE_DIR = os.path.join(OSM_DIR, "tiles")
CATALOG_PATH = os.path.join(OSM_DIR, "catalog.json")
INSTALLED_PATH = os.path.join(TILE_DIR, "installed.json")
PART_DIR = os.path.join(TILE_DIR, ".part")
CMD_PATH = "/dev/shm/dp_map_cmd"
STATUS_PATH = "/dev/shm/dp_map_status"
SCHEDULE_PATH = "/data/dp_map_schedule"
SCHEDULE_S = {1: 7 * 86400, 2: 30 * 86400}
CATALOG_PERIOD_S = 6 * 3600  # the list is 20 kB, looked at now and then so the page can say an update is there
RETRY_S = 60
CLOCK_VALID = 1700000000  # without a clock neither https nor the schedule works
CHUNK = 256 * 1024


class Paused(Exception):
  """The car left P: what is downloaded stays, the work goes on at the next stop."""


class Cancelled(Exception):
  pass


def write_json(path, data):
  with open(path + ".tmp", "w") as f:
    json.dump(data, f)
    f.flush()
    if not path.startswith("/dev/shm"):
      os.fsync(f.fileno())
  os.replace(path + ".tmp", path)


def read_json(path, default):
  try:
    with open(path) as f:
      return json.load(f)
  except (OSError, ValueError):
    return default


class MapDownloader:
  def __init__(self):
    os.makedirs(PART_DIR, exist_ok=True)
    self.catalog = read_json(CATALOG_PATH, {"countries": []})
    self.installed = read_json(INSTALLED_PATH, {})
    self.installed.setdefault("regions", {})
    self.installed.setdefault("wanted", [])
    self.installed.setdefault("checked", 0)
    for here in self.installed["regions"].values():  # put here before the time was recorded: the files tell
      if not here.get("installed_t") and here.get("files"):
        try:
          t = int(os.path.getmtime(os.path.join(TILE_DIR, here["files"][0])))
          here["installed_t"] = t if t > CLOCK_VALID else 0
        except OSError:
          pass
    self.busy = ""  # region being fetched
    self.phase = ""
    self.done = 0
    self.total = 0
    self.error = ""
    self.cancel = False
    self.update_asked = False
    self.catalog_t = None  # monotonic time of the last look, of this run
    self.retry_t = 0.
    self.status_t = 0.
    self.used = 0
    self.used_t = -100.
    self.parked = None  # set by main: the laptop tests run without the car's messages
    self.is_parked = True

  # the server's list

  def regions(self):
    return {r["id"]: dict(r, country=c["name"], date=c.get("date", ""))
            for c in self.catalog.get("countries", []) for r in c.get("regions", [])}

  def fetch_catalog(self):
    self.phase = "checking"
    self.write_status()
    try:
      with urllib.request.urlopen(BASE_URL + "catalog.json", timeout=20) as r:
        catalog = json.loads(r.read())
      if not catalog.get("countries"):
        raise ValueError("empty list")
      self.catalog = catalog
      write_json(CATALOG_PATH, catalog)
      self.catalog_t = time.monotonic()
      if time.time() > CLOCK_VALID:
        self.installed["checked"] = int(time.time())
        write_json(INSTALLED_PATH, self.installed)
      self.error = ""
      return True
    except Exception as e:
      self.error = self.explain(e)
      return False
    finally:
      self.phase = ""

  def explain(self, e):
    if time.time() < CLOCK_VALID:
      return "clock not set yet"
    text = str(getattr(e, "reason", e)) or type(e).__name__
    return "no connection" if "resolution" in text or "unreachable" in text or "timed out" in text else text[:80]

  def outdated(self, region_id):
    here = self.installed["regions"].get(region_id)
    there = self.regions().get(region_id)
    return here is not None and there is not None and here.get("sha256") != there["sha256"]

  # commands of the page

  def read_commands(self):
    try:
      os.replace(CMD_PATH, CMD_PATH + ".taken")
      with open(CMD_PATH + ".taken") as f:
        lines = f.read().split("\n")
      os.remove(CMD_PATH + ".taken")
    except OSError:
      return
    for line in lines:
      word, _, region_id = line.strip().partition(" ")
      if word == "download" and region_id in self.regions():
        if region_id not in self.installed["wanted"]:
          self.installed["wanted"].append(region_id)
        self.cancel = False
        self.error = ""
        self.retry_t = 0.
      elif word == "remove":
        self.remove(region_id)
      elif word == "update":
        self.update_asked = True
        self.cancel = False
        self.error = ""
        self.retry_t = 0.
      elif word == "cancel":
        # what is being fetched and what waits: nothing goes on by itself afterwards
        self.cancel = True
        self.update_asked = False
        self.installed["wanted"] = []
      else:
        continue
      write_json(INSTALLED_PATH, self.installed)

  def remove(self, region_id):
    if region_id in self.installed["wanted"]:
      self.installed["wanted"].remove(region_id)
    if region_id == self.busy:
      self.cancel = True
    gone = self.installed["regions"].pop(region_id, None)
    if gone is not None:
      self.delete_unused(gone.get("files", []))

  def delete_unused(self, names):
    kept = {n for r in self.installed["regions"].values() for n in r.get("files", [])}
    for name in names:
      if name not in kept and name.endswith(".dpmap") and "/" not in name:
        try:
          os.remove(os.path.join(TILE_DIR, name))
        except OSError:
          pass

  # one region

  def fetch(self, region_id):
    region = self.regions()[region_id]
    self.busy, self.phase, self.done, self.total = region_id, "downloading", 0, region["bytes"]
    part = os.path.join(PART_DIR, region["sha256"] + ".part")
    for name in os.listdir(PART_DIR):  # what is left of other archives
      if name != os.path.basename(part):
        os.remove(os.path.join(PART_DIR, name))
    try:
      have = os.path.getsize(part) if os.path.exists(part) else 0
      if have > region["bytes"]:
        os.remove(part)
        have = 0
      if have < region["bytes"]:
        request = urllib.request.Request(BASE_URL + region["file"], headers={"Range": f"bytes={have}-"} if have else {})
        with urllib.request.urlopen(request, timeout=30) as r:
          if have and r.status != 206:  # the server sends the whole archive again
            have = 0
          with open(part, "ab" if have else "wb") as f:
            self.done = have
            while True:
              data = r.read(CHUNK)
              if not data:
                break
              f.write(data)
              self.done += len(data)
              self.tick()
      self.phase = "installing"
      self.write_status()
      digest = hashlib.sha256()
      with open(part, "rb") as f:
        for data in iter(lambda: f.read(CHUNK), b""):
          digest.update(data)
      if digest.hexdigest() != region["sha256"]:
        # the server swapped the archive for a newer one meanwhile: its list is read again before the next try
        os.remove(part)
        self.catalog_t = None
        raise ValueError("archive changed on the server, trying again")
      names = []
      with tarfile.open(part) as tar:
        for member in tar:
          if not member.isfile() or "/" in member.name or not member.name.endswith(".dpmap"):
            continue
          # mapd may be reading the old file: the new one is put in its place in one step
          tmp = os.path.join(PART_DIR, member.name)
          with tar.extractfile(member) as src, open(tmp, "wb") as dst:
            for data in iter(lambda: src.read(CHUNK), b""):
              dst.write(data)
            dst.flush()
            os.fsync(dst.fileno())
          os.replace(tmp, os.path.join(TILE_DIR, member.name))
          names.append(member.name)
          self.tick()
      old = self.installed["regions"].get(region_id, {}).get("files", [])
      # date: the day the map's data is from; installed_t: when it was put here
      self.installed["regions"][region_id] = {"sha256": region["sha256"], "date": region["date"], "files": names,
                                              "installed_t": int(time.time()) if time.time() > CLOCK_VALID else 0}
      if region_id in self.installed["wanted"]:
        self.installed["wanted"].remove(region_id)
      self.delete_unused(old)
      write_json(INSTALLED_PATH, self.installed)
      os.remove(part)
      self.error = ""
    except (Cancelled, Paused):
      pass
    except Exception as e:
      self.error = self.explain(e)
      self.retry_t = time.monotonic() + RETRY_S
    finally:
      self.busy, self.phase = "", ""
      self.write_status()

  def tick(self):
    """Between two pieces of a download: the page's commands and the status."""
    self.read_commands()
    if self.cancel:
      raise Cancelled()
    if not self.may_work():
      raise Paused()
    self.write_status()

  # what the page shows

  def write_status(self, force=False):
    now = time.monotonic()
    if not force and now - self.status_t < 0.5:
      return
    self.status_t = now
    regions = {}
    for region_id, r in self.regions().items():
      here = self.installed["regions"].get(region_id)
      regions[region_id] = {"installed": here.get("date", "") or "?" if here else "", "update": self.outdated(region_id),
                            "installed_t": here.get("installed_t", 0) if here else 0, "latest": r.get("date", ""),
                            "wanted": region_id in self.installed["wanted"] or (self.update_asked and self.outdated(region_id))}
    if force or now - self.used_t > 10.:
      self.used_t = now
      try:
        self.used = sum(os.path.getsize(os.path.join(TILE_DIR, n)) for n in os.listdir(TILE_DIR) if n.endswith(".dpmap"))
      except OSError:
        pass
    write_json(STATUS_PATH, {"t": int(time.time()), "parked": self.is_parked, "busy": self.busy, "phase": self.phase, "done": self.done,
                             "total": self.total, "error": self.error, "checked": self.installed["checked"],
                             "used": self.used, "regions": regions})

  def schedule_due(self):
    try:
      with open(SCHEDULE_PATH) as f:
        period = SCHEDULE_S.get(int(f.read().strip() or 0))
    except (OSError, ValueError):
      period = None
    return period is not None and time.time() > CLOCK_VALID and self.installed["regions"] and \
           time.time() - self.installed["checked"] > period

  def may_work(self):
    self.is_parked = self.parked.update() if self.parked is not None else True
    return self.is_parked

  def step(self):
    self.read_commands()
    self.cancel = False
    if not self.may_work():
      return
    now = time.monotonic()
    if now < self.retry_t:
      return
    if self.schedule_due():
      self.update_asked = True
    work = self.update_asked or bool(self.installed["wanted"])
    # before any download the list is read again, the archives on the server change every week
    if self.catalog_t is None or now - self.catalog_t > (60 if work else CATALOG_PERIOD_S):
      if not self.fetch_catalog():
        self.retry_t = now + RETRY_S
        return
    queue = [r for r in self.installed["wanted"] if r in self.regions() and
             (r not in self.installed["regions"] or self.outdated(r))]
    self.installed["wanted"] = list(queue)
    if self.update_asked:
      queue += [r for r in self.installed["regions"] if self.outdated(r) and r not in queue]
    if queue:
      self.fetch(queue[0])
    else:
      self.update_asked = False


def main():
  try:
    os.nice(10)
  except OSError:
    pass
  d = MapDownloader()
  from openpilot.common.params import Params
  from openpilot.selfdrive.dragonpilot.dp_parked import Parked
  d.parked = Parked(Params())
  while True:
    try:
      d.step()
    except Exception as e:  # nothing here may stop the next try
      d.error = str(e)[:80]
      d.retry_t = time.monotonic() + RETRY_S
    d.write_status()
    time.sleep(1.)


if __name__ == "__main__":
  main()
