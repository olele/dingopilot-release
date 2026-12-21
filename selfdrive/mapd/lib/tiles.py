"""Reads the road map files made by maps/make_tiles.py: one file per square degree, mapped into memory, with the
ways listed per cell of 0.025 degrees. A query touches the cells its box covers and nothing else, so its cost does
not grow with the area that is on the phone. The format is described in make_tiles.py.
"""
import json
import math
import os
import struct

import numpy as np

MAGIC = b"DPMAP\x00\x00\x01"
UNIT = 10 ** 7  # per degree
TILE_DIR = "/data/media/0/osm/tiles"
TYPES = {"q": "<i8", "i": "<i4", "I": "<u4", "B": "u1"}


class Node():
  __slots__ = ('id', 'lat', 'lon')

  def __init__(self, node_id, lat, lon):
    self.id = node_id
    self.lat = lat
    self.lon = lon


class Way():
  __slots__ = ('id', 'nodes', 'tags', 'node_map')

  def __init__(self, way_id, nodes, tags, node_map):
    self.id = way_id
    self.nodes = nodes
    self.tags = tags
    self.node_map = node_map


class MapFile():
  def __init__(self, path):
    with open(path, "rb") as f:
      if f.read(len(MAGIC)) != MAGIC:
        raise ValueError(f"{path}: not a map file")
      self.header = json.loads(f.read(struct.unpack("<I", f.read(4))[0]))
    self.south = self.header["south"] * UNIT
    self.west = self.header["west"] * UNIT
    self.cells = self.header["cells"]
    self.cell_units = self.header["degrees"] * UNIT // self.cells
    data = np.memmap(path, dtype=np.uint8, mode="r")
    for name, (at, items, code) in self.header["arrays"].items():
      setattr(self, name, np.frombuffer(data, dtype=TYPES[code], count=items, offset=at))
    self.way_box = self.way_box.reshape(-1, 4)
    self.texts = {}

  def text(self, n):
    t = self.texts.get(n)
    if t is None:
      t = self.texts[n] = bytes(self.str[self.str_at[n]:self.str_at[n + 1]]).decode()
    return t

  def ways_in(self, south, west, north, east):
    """Numbers of the ways that pass the box, corners in 1e-7 degrees."""
    rows = range(max((south - self.south) // self.cell_units, 0), min((north - self.south) // self.cell_units, self.cells - 1) + 1)
    columns = range(max((west - self.west) // self.cell_units, 0), min((east - self.west) // self.cell_units, self.cells - 1) + 1)
    parts = [self.cell_way[self.cell_at[r * self.cells + c]:self.cell_at[r * self.cells + c + 1]] for r in rows for c in columns]
    if not parts:
      return []
    ways = np.unique(np.concatenate(parts))
    box = self.way_box[ways]
    near = (box[:, 0] <= north) & (box[:, 2] >= south) & (box[:, 1] <= east) & (box[:, 3] >= west)
    ways, box = ways[near], box[near]
    # most ways lie whole in the box, only the ones over its edge need their nodes looked at
    inside = (box[:, 0] >= south) & (box[:, 2] <= north) & (box[:, 1] >= west) & (box[:, 3] <= east)
    return [w for w, whole in zip(ways.tolist(), inside.tolist()) if whole or self.passes(w, south, west, north, east)]

  def passes(self, w, south, west, north, east):
    a, b = self.way_node[w], self.way_node[w + 1]
    lat = self.node_lat[a:b].astype(np.float64)
    lon = self.node_lon[a:b].astype(np.float64)
    if np.any((lat >= south) & (lat <= north) & (lon >= west) & (lon <= east)):
      return True
    # no node inside: a piece between two nodes can still cross the box. Each piece is cut to the box side by side
    t0 = np.zeros(len(lat) - 1)
    t1 = np.ones(len(lat) - 1)
    ok = np.ones(len(lat) - 1, dtype=bool)
    for start, delta, low, high in ((lat[:-1], np.diff(lat), south, north), (lon[:-1], np.diff(lon), west, east)):
      flat = delta == 0
      ok &= ~flat | ((start >= low) & (start <= high))
      with np.errstate(divide="ignore", invalid="ignore"):
        ta = np.where(flat, 0., (low - start) / delta)
        tb = np.where(flat, 1., (high - start) / delta)
      t0 = np.maximum(t0, np.minimum(ta, tb))
      t1 = np.minimum(t1, np.maximum(ta, tb))
    return bool(np.any(ok & (t0 <= t1)))

  def way(self, w, node_map):
    a, b = int(self.way_node[w]), int(self.way_node[w + 1])
    nodes = []
    for node_id, lat, lon in zip(self.node_id[a:b].tolist(), self.node_lat[a:b].tolist(), self.node_lon[a:b].tolist()):
      node = node_map.get(node_id)
      if node is None:
        # the division gives the same double as reading the decimal text osm has
        node = node_map[node_id] = Node(node_id, lat / UNIT, lon / UNIT)
      nodes.append(node)
    pairs = self.tag[2 * int(self.way_tag[w]):2 * int(self.way_tag[w + 1])].tolist()
    tags = {self.text(pairs[n]): self.text(pairs[n + 1]) for n in range(0, len(pairs), 2)}
    return Way(int(self.way_id[w]), nodes, tags, node_map)


class Tiles():
  def __init__(self, tile_dir=TILE_DIR):
    self.dir = tile_dir
    self.files = {}  # (south, west) in degrees -> (time of the file, MapFile), None when it is not on the phone

  def available(self):
    return os.path.isdir(self.dir) and any(n.endswith(".dpmap") for n in os.listdir(self.dir))

  def file(self, row, column):
    # looked at again on every query: a download adds files and replaces old ones while mapd runs
    key = (row, column)
    path = os.path.join(self.dir, f"{row:+03d}_{column:+04d}.dpmap")
    try:
      mtime = os.stat(path).st_mtime_ns
    except OSError:
      self.files.pop(key, None)
      return None
    if key not in self.files or self.files[key][0] != mtime:
      self.files[key] = (mtime, MapFile(path))
    return self.files[key][1]

  def covers(self, lat, lon):
    return self.file(math.floor(lat), math.floor(lon)) is not None

  def ways(self, south, west, north, east):
    """Every road way that passes the box given in degrees, whole, as overpass returns them for way(box)."""
    box = [round(v * UNIT) for v in (south, west, north, east)]
    node_map = {}
    found = {}
    for row in range(math.floor(south), math.floor(north) + 1):
      for column in range(math.floor(west), math.floor(east) + 1):
        mf = self.file(row, column)
        if mf is None:
          continue
        for w in mf.ways_in(*box):
          way_id = int(mf.way_id[w])
          if way_id not in found:  # a way over the border is in both files
            found[way_id] = mf.way(w, node_map)
    return [found[way_id] for way_id in sorted(found)]  # the order overpass gives
