#!/usr/bin/env python3
import os
import threading
import time
from traceback import print_exception
import numpy as np
# from time import strftime, gmtime
import cereal.messaging as messaging
from openpilot.common.realtime import Ratekeeper, set_core_affinity, set_realtime_priority
from openpilot.selfdrive.mapd.lib.osm import OSM
from openpilot.selfdrive.mapd.lib.geo import R, distance_to_points
from openpilot.selfdrive.mapd.lib.WayCollection import WayCollection
from openpilot.selfdrive.mapd.lib.Roundabout import ROUNDABOUT_ENABLED_PATH, ROUNDABOUT_HORIZON, ROUNDABOUT_KEEP_MARGIN, ROUNDABOUT_PATH
from openpilot.selfdrive.mapd.config import QUERY_RADIUS, QUERY_BEHIND, QUERY_AHEAD_MIN_SPEED, MIN_DISTANCE_FOR_NEW_QUERY, \
  QUERY_MIN_TRAVEL, FULL_STOP_MAX_SPEED, LOOK_AHEAD_HORIZON_TIME, \
  MAP_TURN_PATH, MAP_TURN_HORIZON
from openpilot.system.swaglog import cloudlog
from openpilot.common.params import Params
import json
from cereal import log
import math


_DEBUG = False
_CLOUDLOG_DEBUG = True


RING_CURVE_MARGIN = 70.  # mts. A map bend this close to a ring is where a road meets it, see write_turns. 40 let a
                         # R80 bend 50 m out of a ring through
RING_CURVE_STEP = 10.  # mts. Points checked along a bend.
# A residential street the map has no limit for is driven at the built-up area default, not at the limit of the road
# the car came from. dp_speed_limit.py reads the file and uses it below every sign and every limit on the map.
DEFAULT_LIMIT_PATH = "/dev/shm/dp_map_default_limit"
DEFAULT_LIMITS_KPH = {"residential": 50}
DEFAULT_LIMIT_CONFIRM = 3  # publishes, one a second: a fix that lands on a side street for a moment is not a turn into it


def roundabout_enabled():
  try:
    with open(ROUNDABOUT_ENABLED_PATH) as f:
      return f.read().strip() == "1"
  except OSError:
    return False


def _debug(msg, log_to_cloud=True):
  if _CLOUDLOG_DEBUG and log_to_cloud:
    cloudlog.debug(msg)
  if _DEBUG:
    print(msg)


def excepthook(args):
  _debug(f'MapD: Threading exception:\n{args}')
  print_exception(args.exc_type, args.exc_value, args.exc_traceback)


threading.excepthook = excepthook


class MapD():
  def __init__(self, position_service):
    last_gps_params = Params().get('LastGPSPosition')
    self.last_gps_pos = json.loads(last_gps_params) if last_gps_params is not None else []

    self.osm = OSM(self.last_gps_pos)
    self.way_collection = None
    self.route = None
    self.last_gps_fix_timestamp = 0
    self.last_gps = None
    self.location_deg = None  # The current location in degrees.
    self.location_rad = None  # The current location in radians as a Numpy array.
    self.bearing_rad = None
    self.location_stdev = None  # The current location accuracy in mts. 1 standard devitation.
    self.gps_speed = 0.
    self.last_fetch_location = None  # the centre of the last query
    self.last_fetch_car = None  # where the car was when it was asked for
    self.last_route_update_fix_timestamp = 0
    self.last_publish_fix_timestamp = 0
    # self._op_enabled = False
    self._disengaging = False
    self._query_thread = None
    self._lock = threading.RLock()
    self._logged_limit = None
    self._default_count = 0
    self._logged_default = None
    self._next_speed_log = 0.
    self._roundabout = None  # kept past the end of the route, the planner needs it to see the car leave
    self._roundabout_fix = 0
    self._roundabout_fix_t = 0.
    self.position_service = position_service

  # def udpate_state(self, sm):
  #   sock = 'controlsState'
  #   if not sm.updated[sock] or not sm.valid[sock]:
  #     return
  #
  #   controls_state = sm[sock]
  #   self._disengaging = not controls_state.enabled and self._op_enabled
  #   self._op_enabled = controls_state.enabled

  def apply_last_gps_pos(self):
    # use last gps position before first fixed
    if self.last_gps_pos is not None and len(self.last_gps_pos) > 0:
      self.location_rad = np.radians(np.array([self.last_gps_pos["latitude"], self.last_gps_pos["longitude"]], dtype=float))
      self.location_deg = (self.last_gps_pos["latitude"], self.last_gps_pos["longitude"])
      self.bearing_rad = np.radians(0., dtype=float)
      self.location_stdev = 5.

  def update_position(self, sm):
    if self.position_service == "liveLocationKalman":
      self.update_locationd(sm)
    else:
      self.update_gps(sm)

  def update_car_state(self, sm):
    sock = 'carState'
    if not sm.updated[sock] or not sm.valid[sock]:
      return
    car_state = sm[sock]
    self.gps_speed = car_state.vEgo
    self._disengaging = abs(car_state.steeringRateDeg) > 60

  def update_locationd(self, sm):
    sock = 'liveLocationKalman'
    if not sm.updated[sock] or not sm.valid[sock]:
      return

    location = sm[sock]
    location_valid = (location.status == log.LiveLocationKalman.Status.valid) and location.positionGeodetic.valid

    if not location_valid:
      return

    lat = location.positionGeodetic.value[0]
    lon = location.positionGeodetic.value[1]
    self.last_gps_fix_timestamp = location.unixTimestampMillis
    self.location_rad = np.radians(np.array([lat, lon], dtype=float))
    self.location_deg = (lat, lon)
    self.bearing_rad = np.radians(math.degrees(location.calibratedOrientationNED.value[2]), dtype=float)
    # use actual car speed
    # self.gps_speed = log.speed
    self.location_stdev = 1.25

  def update_gps(self, sm):
    sock = 'gpsLocationExternal'
    if not sm.updated[sock] or not sm.valid[sock]:
      return

    log = sm[sock]
    self.last_gps = log

    # compare gps and wheel speed, to tell how far the car's speed is from the true speed
    now = time.monotonic()
    if now >= self._next_speed_log and log.flags % 2 == 1 and log.speed > 5.:
      self._next_speed_log = now + 30.
      cs = sm['carState']
      cloudlog.event("gps_speed_compare", gps_kph=round(log.speed * 3.6, 1), v_ego_kph=round(cs.vEgo * 3.6, 1),
                     cluster_kph=round(cs.vEgoCluster * 3.6, 1), accuracy=round(log.accuracy, 1))

    # ignore the message if the fix is invalid
    if log.flags % 2 == 0:
      return

    self.last_gps_fix_timestamp = log.unixTimestampMillis  # Unix TS. Milliseconds since January 1, 1970.
    self.location_rad = np.radians(np.array([log.latitude, log.longitude], dtype=float))
    self.location_deg = (log.latitude, log.longitude)
    self.bearing_rad = np.radians(log.bearingDeg, dtype=float)
    # use actual car speed
    # self.gps_speed = log.speed
    self.location_stdev = log.accuracy  # log accuracies are presumably 1 standard deviation.

    # _debug('Mapd: ********* Got GPS fix'
    #        + f'Pos: {self.location_deg} +/- {self.location_stdev * 2.} mts.\n'
    #        + f'Bearing: {log.bearingDeg} +/- {log.bearingAccuracyDeg * 2.} deg.\n'
    #        + f'timestamp: {strftime("%d-%m-%y %H:%M:%S", gmtime(self.last_gps_fix_timestamp * 1e-3))}'
    #        + '*******', log_to_cloud=False)

  def query_center(self):
    """(deg, rad) of the centre of the next query: ahead of the moving car, the car itself when slow, see QUERY_BEHIND."""
    if self.gps_speed < QUERY_AHEAD_MIN_SPEED or self.bearing_rad is None:
      return self.location_deg, self.location_rad
    lat, lon = self.location_rad
    d = (QUERY_RADIUS - QUERY_BEHIND) / R
    b = float(self.bearing_rad)
    lat2 = math.asin(math.sin(lat) * math.cos(d) + math.cos(lat) * math.sin(d) * math.cos(b))
    lon2 = lon + math.atan2(math.sin(b) * math.sin(d) * math.cos(lat), math.cos(d) - math.sin(lat) * math.sin(lat2))
    return (math.degrees(lat2), math.degrees(lon2)), np.array([lat2, lon2], dtype=float)

  def _query_osm_not_blocking(self):
    def query(osm, location_deg, location_rad, radius):
      _debug(f'Mapd: Start query for OSM map data at {location_deg}')
      lat, lon = location_deg
      start = time.monotonic()
      ways = osm.fetch_road_ways_around_location(lat, lon, radius)
      fetched = time.monotonic()
      _debug(f'Mapd: Query to OSM finished with {len(ways)} ways')

      # Only issue an update if we received some ways. Otherwise it is most likely a conectivity issue.
      # Will retry on next loop.
      if len(ways) > 0:
        new_way_collection = WayCollection(ways, location_rad)
        cloudlog.event("map_query", lat=round(lat, 6), lon=round(lon, 6), ways=len(ways), fetch_s=round(fetched - start, 2),
                       build_s=round(time.monotonic() - fetched, 2), ahead=bool(location_rad is not car_rad),
                       source=str(getattr(osm, "source", None)))

        # Use the lock to update the way_collection as it might be being used to update the route.
        _debug('Mapd: Locking to write results from osm.', log_to_cloud=False)
        with self._lock:
          self.way_collection = new_way_collection
          self.last_fetch_location = location_rad
          _debug(f'Mapd: Updated map data @ {location_deg} - got {len(ways)} ways')

        _debug('Mapd: Releasing Lock to write results from osm', log_to_cloud=False)

    # Ignore if we have a query thread already running.
    if self._query_thread is not None and self._query_thread.is_alive():
      return

    center_deg, center_rad = self.query_center()
    car_rad = self.location_rad
    self.last_fetch_car = car_rad
    self._query_thread = threading.Thread(target=query, args=(self.osm, center_deg, center_rad, QUERY_RADIUS))
    self._query_thread.start()

  def updated_osm_data(self):
    if self.route is not None:
      distance_to_end = self.route.distance_to_end
      if distance_to_end is not None and distance_to_end >= MIN_DISTANCE_FOR_NEW_QUERY:
        # do not query as long as we have a route with enough distance ahead.
        return

    if self.location_rad is None:
      return

    if self.last_fetch_car is not None:
      travelled = distance_to_points(self.last_fetch_car, np.array([self.location_rad]))[0]
      if travelled < QUERY_MIN_TRAVEL:
        # the last query is that recent, its data still reaches far enough or the road ahead is not on the map
        return

    self._query_osm_not_blocking()

  def update_route(self):
    def update_proc():
      # Ensure we clear the route on op disengage, this way we can correct possible incorrect map data due
      # to wrongly locating or picking up the wrong route.
      if self._disengaging:
        self.route = None
        _debug('Mapd *****: Clearing Route as system is disengaging. ********')

      if self.way_collection is None or self.location_rad is None or self.bearing_rad is None:
        _debug('Mapd *****: Can not update route. Missing WayCollection, location or bearing ********')
        return

      # the position saved at the last stop only loads the map early. The car may be anywhere by the time the
      # first fix comes: no route, so no limit, curve or roundabout, before the gps says where the car is
      if self.last_gps_fix_timestamp == 0:
        return

      if self.route is not None and self.last_route_update_fix_timestamp == self.last_gps_fix_timestamp:
        _debug('Mapd *****: Skipping route update. No new fix since last update ********')
        return

      self.last_route_update_fix_timestamp = self.last_gps_fix_timestamp

      # Create the route if not existent or if it was generated by an older way collection
      if self.route is None or self.route.way_collection_id != self.way_collection.id:
        self.route = self.way_collection.get_route(self.location_rad, self.bearing_rad, self.location_stdev)
        _debug(f'Mapd *****: Route created: \n{self.route}\n********')
        return

      # Do not attempt to update the route if the car is going close to a full stop, as the bearing can start
      # jumping and creating unnecesary loosing of the route. Since the route update timestamp has been updated
      # a new liveMapData message will be published with the current values (which is desirable)
      if self.gps_speed < FULL_STOP_MAX_SPEED:
        _debug('Mapd *****: Route Not updated as car has Stopped ********')
        return

      self.route.update(self.location_rad, self.bearing_rad, self.location_stdev)
      if self.route.located:
        _debug(f'Mapd *****: Route updated: \n{self.route}\n********')
        return

      # if an old route did not mange to locate, attempt to regenerate form way collection.
      self.route = self.way_collection.get_route(self.location_rad, self.bearing_rad, self.location_stdev)
      _debug(f'Mapd *****: Failed to update location in route. Regenerated with route: \n{self.route}\n********')

    # We use the lock when updating the route, as it reads `way_collection` which can ben updated by
    # a new query result from the _query_thread.
    _debug('Mapd: Locking to update route.', log_to_cloud=False)
    with self._lock:
      update_proc()

    _debug('Mapd: Releasing Lock to update route', log_to_cloud=False)

  def update_roundabout(self):
    """Tells the planner about the ring ahead. The route can be lost at any time on a ring, it is cleared on
    fast steering and the bearing changes quickly, so what the planner needs does not depend on it after the entry.
    """
    if not roundabout_enabled():
      return
    if self.location_rad is None:
      return

    now = time.monotonic()
    if self.last_gps_fix_timestamp != self._roundabout_fix:
      self._roundabout_fix, self._roundabout_fix_t = self.last_gps_fix_timestamp, now
    fresh = self._roundabout_fix != 0 and now - self._roundabout_fix_t < 3.
    accuracy = self.location_stdev if fresh and self.location_stdev is not None else 99.

    distance = -1.
    with self._lock:
      if self.route is not None and self.way_collection is not None:
        ring, ahead = self.route.next_roundabout(self.way_collection.roundabouts, ROUNDABOUT_HORIZON)
        if ring is not None:
          self._roundabout, distance = ring, ahead

    ring_id, radius, center = 0, 0., 0.
    if self._roundabout is not None:
      center = distance_to_points(self._roundabout.center_rad, np.array([self.location_rad]))[0]
      if distance < 0. and center > self._roundabout.radius + ROUNDABOUT_KEEP_MARGIN:
        self._roundabout = None
      else:
        ring_id, radius = self._roundabout.id, self._roundabout.radius

    with open(ROUNDABOUT_PATH + ".tmp", "w") as f:
      f.write(f"{ring_id} {distance:.1f} {radius:.1f} {center:.1f} {accuracy:.1f}")
    os.replace(ROUNDABOUT_PATH + ".tmp", ROUNDABOUT_PATH)

    # the track, a ring the map missed leaves no other trace in the log
    cloudlog.event("roundabout_gps", lat=round(self.location_deg[0], 6), lon=round(self.location_deg[1], 6),
                   bearing=round(math.degrees(self.bearing_rad), 1), accuracy=round(accuracy, 1), ring=ring_id,
                   distance=round(distance, 1), center=round(float(center), 1),
                   located=bool(self.route is not None and self.route.located))

  def write_turns(self):
    """The curves on the road ahead, from the shape of the map, so the planner can slow down long before the camera
    sees them. Sections were already computed with the route, this only picks the ones ahead.
    """
    sections = [s for s in self.route.curvature_speed_limits_ahead if s.start <= MAP_TURN_HORIZON]
    # the roundabout controller handles a ring and the roads into and out of it, the map bends there are the
    # flare of the junction, a curve on the screen after the exit
    if roundabout_enabled():
      sections = [s for s in sections if not self.near_ring(s)]
    accuracy = self.location_stdev if self.location_stdev is not None else 99.
    current = self.route.current_wr
    highway = (current.highway_type if current is not None else None) or "unknown"
    lines = [f"{accuracy:.1f} {highway}"] + [f"{s.start:.1f} {s.end:.1f} {s.curv:.5f}" for s in sections]
    try:
      with open(MAP_TURN_PATH + ".tmp", "w") as f:
        f.write("\n".join(lines))
      os.replace(MAP_TURN_PATH + ".tmp", MAP_TURN_PATH)
    except OSError:
      pass

  def near_ring(self, section):
    with self._lock:
      rings = list({id(r): r for r in self.way_collection.roundabouts.values()}.values()) \
        if self.way_collection is not None else []
    if len(rings) == 0:
      return False
    points = self.route.points_ahead(np.arange(section.start, section.end + RING_CURVE_STEP, RING_CURVE_STEP))
    if points is None:
      return False
    return any(np.amin(distance_to_points(r.center_rad, points)) < r.radius + RING_CURVE_MARGIN for r in rings)

  def publish(self, pm): #, sm):
    # Ensure we have a route currently located
    if self.route is None or not self.route.located:
      _debug('Mapd: Skipping liveMapData message as there is no route or is not located.')
      return

    # Ensure we have a route update since last publish
    if self.last_publish_fix_timestamp == self.last_route_update_fix_timestamp:
      _debug('Mapd: Skipping liveMapData since there is no new gps fix.')
      return

    self.last_publish_fix_timestamp = self.last_route_update_fix_timestamp

    speed_limit = self.route.current_speed_limit
    next_speed_limit_section = self.route.next_speed_limit_section
    # turn_speed_limit_section = self.route.current_curvature_speed_limit_section
    # horizon_mts = self.gps_speed * LOOK_AHEAD_HORIZON_TIME
    # next_turn_speed_limit_sections = self.route.next_curvature_speed_limit_sections(horizon_mts)
    current_road_name = self.route.current_road_name

    map_data_msg = messaging.new_message('liveMapData')
    # map_data_msg.valid = sm.all_alive(service_list=[self.position_service]) and \
    #                      sm.all_valid(service_list=[self.position_service])

    # map_data_msg.liveMapData.lastGpsTimestamp = self.last_gps.unixTimestampMillis
    # map_data_msg.liveMapData.lastGpsLatitude = float(self.last_gps.latitude)
    # map_data_msg.liveMapData.lastGpsLongitude = float(self.last_gps.longitude)
    # map_data_msg.liveMapData.lastGpsSpeed = float(self.last_gps.speed)
    # map_data_msg.liveMapData.lastGpsBearingDeg = float(self.last_gps.bearingDeg)
    # map_data_msg.liveMapData.lastGpsAccuracy = float(self.last_gps.accuracy)
    # map_data_msg.liveMapData.lastGpsBearingAccuracyDeg = float(self.last_gps.bearingAccuracyDeg)

    map_data_msg.liveMapData.speedLimitValid = bool(speed_limit is not None)
    map_data_msg.liveMapData.speedLimit = float(speed_limit if speed_limit is not None else 0.0)
    map_data_msg.liveMapData.speedLimitAheadValid = bool(next_speed_limit_section is not None)
    map_data_msg.liveMapData.speedLimitAhead = float(next_speed_limit_section.value
                                                     if next_speed_limit_section is not None else 0.0)
    map_data_msg.liveMapData.speedLimitAheadDistance = float(next_speed_limit_section.start
                                                             if next_speed_limit_section is not None else 0.0)

    # map_data_msg.liveMapData.turnSpeedLimitValid = bool(turn_speed_limit_section is not None)
    # map_data_msg.liveMapData.turnSpeedLimit = float(turn_speed_limit_section.value
    #                                                 if turn_speed_limit_section is not None else 0.0)
    # map_data_msg.liveMapData.turnSpeedLimitSign = int(turn_speed_limit_section.curv_sign
    #                                                   if turn_speed_limit_section is not None else 0)
    # map_data_msg.liveMapData.turnSpeedLimitEndDistance = float(turn_speed_limit_section.end
    #                                                            if turn_speed_limit_section is not None else 0.0)
    # map_data_msg.liveMapData.turnSpeedLimitsAhead = [float(s.value) for s in next_turn_speed_limit_sections]
    # map_data_msg.liveMapData.turnSpeedLimitsAheadDistances = [float(s.start) for s in next_turn_speed_limit_sections]
    # map_data_msg.liveMapData.turnSpeedLimitsAheadSigns = [float(s.curv_sign) for s in next_turn_speed_limit_sections]

    map_data_msg.liveMapData.currentRoadName = str(current_road_name if current_road_name is not None else "")

    pm.send('liveMapData', map_data_msg)

    limit_kph = round(speed_limit * 3.6) if speed_limit is not None else 0
    try:
      with open("/dev/shm/dp_map_speed_limit.tmp", "w") as f:
        f.write(str(limit_kph))
      os.replace("/dev/shm/dp_map_speed_limit.tmp", "/dev/shm/dp_map_speed_limit")
    except OSError:
      pass

    current = self.route.current_wr
    highway = current.highway_type if current is not None else None
    self._default_count = self._default_count + 1 if limit_kph == 0 and highway in DEFAULT_LIMITS_KPH else 0
    default_kph = DEFAULT_LIMITS_KPH[highway] if self._default_count >= DEFAULT_LIMIT_CONFIRM else 0
    try:
      with open(DEFAULT_LIMIT_PATH + ".tmp", "w") as f:
        f.write(str(default_kph))
      os.replace(DEFAULT_LIMIT_PATH + ".tmp", DEFAULT_LIMIT_PATH)
    except OSError:
      pass

    self.write_turns()

    if limit_kph != self._logged_limit or default_kph != self._logged_default:
      self._logged_limit = limit_kph
      self._logged_default = default_kph
      cloudlog.event("map_speed_limit", limit_kph=limit_kph, default_kph=default_kph, highway=str(highway),
                     road=str(current_road_name))

    _debug(f'Mapd *****: Publish: \n{map_data_msg}\n********', log_to_cloud=False)


# provides live map data information
def mapd_thread(sm=None, pm=None):
  use_locationd = False
  position_service = "liveLocationKalman" if use_locationd else "gpsLocationExternal"

  # parsing map data can take 25 s of cpu, so never compete with anything else
  set_core_affinity([1,])
  os.nice(19)  # the lowest: loading the map must wait for the driving processes, 10 still starved them when hot
  mapd = MapD(position_service)
  rk = Ratekeeper(1., print_delay_threshold=None)  # Keeps rate at 1 hz

  # *** setup messaging
  if sm is None:
    sm = messaging.SubMaster(["carState", position_service])
  if pm is None:
    pm = messaging.PubMaster(['liveMapData'])

  mapd.apply_last_gps_pos()
  while True:
    sm.update()
    # mapd.udpate_state(sm)
    mapd.update_car_state(sm)
    mapd.update_position(sm)
    mapd.updated_osm_data()
    mapd.update_route()
    try:
      mapd.update_roundabout()
    except Exception:
      cloudlog.exception("roundabout_map_failed")
    mapd.publish(pm) #, sm)
    rk.keep_time()


def main(sm=None, pm=None):
  mapd_thread(sm, pm)


if __name__ == "__main__":
  main()
