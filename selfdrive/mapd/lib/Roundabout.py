import numpy as np
from openpilot.selfdrive.mapd.lib.geo import distance_to_points

ROUNDABOUT_ENABLED_PATH = "/data/dp_mapd_roundabout"
ROUNDABOUT_PATH = "/dev/shm/dp_roundabout"  # read by dp_roundabout.py, the format is documented there
ROUNDABOUT_HORIZON = 600.  # mts. Enough to slow down smoothly from 100 km/h.
ROUNDABOUT_KEEP_MARGIN = 100.  # mts. Past the ring by this much it is forgotten.
ROUNDABOUT_MAX_RADIUS = 50.  # mts. Bigger rings are one way road systems, driven at the speed of the road.


class Roundabout():
  """A closed ring of ways, it is usually split into several ways at every arm.
  """
  def __init__(self, nodes):
    points = np.radians(np.array([[nd.lat, nd.lon] for nd in nodes], dtype=float))
    self.id = min(nd.id for nd in nodes)
    self.center_rad = (points.min(axis=0) + points.max(axis=0)) / 2.
    self.radius = float(np.mean(distance_to_points(self.center_rad, points)))


def find_roundabouts(way_relations):
  """Returns a dict with the Roundabout every node of a ring belongs to.
  """
  ways_by_node = {}
  ways = [wr.way for wr in way_relations if wr.is_roundabout]
  for way in ways:
    for nd in way.nodes:
      ways_by_node.setdefault(nd.id, []).append(way)

  roundabouts = {}
  seen = set()
  for way in ways:
    if way.id in seen:
      continue
    seen.add(way.id)
    stack, nodes = [way], {}
    while len(stack) > 0:
      for nd in stack.pop().nodes:
        nodes[nd.id] = nd
        for other in ways_by_node[nd.id]:
          if other.id not in seen:
            seen.add(other.id)
            stack.append(other)
    ring = Roundabout(list(nodes.values()))
    if ring.radius > ROUNDABOUT_MAX_RADIUS:
      continue
    for node_id in nodes:
      roundabouts[node_id] = ring

  return roundabouts
