import overpy
import subprocess
import xml.etree.ElementTree as ET
import numpy as np
from openpilot.selfdrive.mapd.lib.geo import R
import os
from openpilot.selfdrive.mapd.config import QUERY_RADIUS
from openpilot.selfdrive.mapd.lib.tiles import Tiles

OSM_QUERY = ["/data/media/0/osm/bin/osm3s_query", "--db-dir=/data/media/0/osm/db/"]

class OsmNode():
  """Minimal stand-in for overpy.Node, parsing the local query output with overpy is too slow."""
  __slots__ = ('id', 'lat', 'lon')

  def __init__(self, node_id, lat, lon):
    self.id = node_id
    self.lat = lat
    self.lon = lon


class OsmWay():
  """Minimal stand-in for overpy.Way."""
  __slots__ = ('id', 'nodes', 'tags', 'node_map')

  def __init__(self, way_id, nodes, tags, node_map):
    self.id = way_id
    self.nodes = nodes
    self.tags = tags
    self.node_map = node_map


def parse_ways(xml):
  """Parses the xml output of a local osm3s query into OsmWay objects."""
  root = ET.fromstring(xml)
  node_map = {}
  for el in root.iter('node'):
    node_id = int(el.get('id'))
    node_map[node_id] = OsmNode(node_id, float(el.get('lat')), float(el.get('lon')))

  ways = []
  for el in root.iter('way'):
    nodes = [node_map[int(nd.get('ref'))] for nd in el.iter('nd')]
    tags = {tag.get('k'): tag.get('v') for tag in el.iter('tag')}
    ways.append(OsmWay(int(el.get('id')), nodes, tags, node_map))
  return ways


def create_way(way_id, node_ids, from_way):
  """
  Creates and OSM Way with the given `way_id` and list of `node_ids`, copying attributes and tags from `from_way`
  """
  if hasattr(from_way, 'node_map'):
    return OsmWay(way_id, [from_way.node_map[int(i)] for i in node_ids], from_way.tags, from_way.node_map)
  return overpy.Way(way_id, node_ids=node_ids, attributes={}, result=from_way._result,
                    tags=from_way.tags)


class OSM():
  def __init__(self, last_gps_pos):
    self.api = overpy.Overpass()
    # self.api = overpy.Overpass(url='http://3.65.170.21/api/interpreter')

    self.local_osm_query_fail_count = 0
    # Map files by square degree, downloaded region by region. Where the car is on one of them it answers the query,
    # the osm3s database and then the overpass server remain for everywhere else and for a file that cannot be read
    self.tiles = Tiles()
    self.source = None  # of the last query, for the log
    self.ways = []

    self.last_gps_pos = last_gps_pos

    if os.path.isdir("/data/media/0/osm/bin/") and os.path.isdir("/data/media/0/osm/db/"):
      self.local_osm_enabled = True
      print("Local OSM installed")
      try:
        print("Testing local OSM...")
        if len(last_gps_pos) > 0:
          ways = self.fetch_road_ways_around_location(last_gps_pos['latitude'], last_gps_pos['longitude'], QUERY_RADIUS)
          self.local_osm_enabled = len(ways) > 0
          if self.local_osm_enabled:
            self.ways = ways

      except Exception as e:
        self.local_osm_enabled = False
        print(f"Local OSM test failed:\n{e}")
    else:
      self.local_osm_enabled = False
    print("Local OSM enabled = %s" % self.local_osm_enabled)

  def fetch_road_ways_around_location(self, lat, lon, radius):
    # when lat/lon is same as last_gps_pos lat, lon, we can just use cached way data
    # this only happened when we are using lastGPSPosition params
    if len(self.ways) > 0 and len(self.last_gps_pos) > 0 and self.last_gps_pos["latitude"] == lat and self.last_gps_pos["longitude"] == lon:
      return self.ways
    # Calculate the bounding box coordinates for the bbox containing the circle around location.
    bbox_angle = np.degrees(radius / R)
    # dp - a degree of longitude is shorter by cos(lat): the same angle reached only 1.58 km east and west in
    # Melbourne while the route and the next query assume the full radius, the route ended at the edge of the data
    # and its last bend showed as a curve on a straight road (Belmore Road at Balwyn Road)
    lon_angle = bbox_angle / max(np.cos(np.radians(lat)), 0.1)
    # fetch all ways and nodes on this ways in bbox
    bbox_str = f'{str(lat - bbox_angle)},{str(lon - lon_angle)},{str(lat + bbox_angle)},{str(lon + lon_angle)}'
    q = """
        way(""" + bbox_str + """)
          [highway]
          [highway!~"^(footway|path|corridor|bridleway|steps|cycleway|construction|bus_guideway|escape|service|track)$"];
        (._;>;);
        out;
        """
    try:
      if self.tiles.covers(lat, lon):
        self.ways = self.tiles.ways(lat - bbox_angle, lon - lon_angle, lat + bbox_angle, lon + lon_angle)
        self.source = "tiles"
        return self.ways
    except Exception as e:
      print(f'Exception while reading map files:\n{e}')
    self.source = "osm3s" if self.local_osm_enabled and self.local_osm_query_fail_count < 5 else "overpass"
    if self.local_osm_enabled:
      try:
        completion = subprocess.run(OSM_QUERY + [f"--request={q}"], check=True, capture_output=True)
        self.ways = parse_ways(completion.stdout)

      except Exception as e:
        self.local_osm_query_fail_count += 1
        print(f'Exception while querying local OSM:\n{e}')
        pass

    # use remote OSM when local osm is not enabled or failed too many times
    if not self.local_osm_enabled or self.local_osm_query_fail_count >= 5:
      try:
        self.ways = self.api.query(q).ways
        self.local_osm_query_fail_count = 0
      except Exception as e:
        print(f'Exception while querying OSM:\n{e}')

    return self.ways
