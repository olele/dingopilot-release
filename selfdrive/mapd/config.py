# Map query config

QUERY_RADIUS = 1000  # mts. Half the size of the box of OSM data queried. A 3 km query loaded the cpu long enough to slow
                     # the model, and a 2 km box around the car loaded 1500 ways: on a hot day the load and the route
                     # built from it took the cpu the driving processes needed, twice "low communication rate between
                     # processes". Half of a box around the car is road already driven, so the box is put ahead.
QUERY_BEHIND = 300  # mts. Kept behind the car while it moves: the box centre is QUERY_RADIUS - QUERY_BEHIND ahead,
                    # 1.7 km ahead are loaded with 40 % of the data of a 1.6 km box around the car
QUERY_AHEAD_MIN_SPEED = 4.  # m/s. Slower the heading is not trusted, the box is put around the car.
MIN_DISTANCE_FOR_NEW_QUERY = 1000  # mts. The route ahead shorter than this asks for new data ...
QUERY_MIN_TRAVEL = 200  # mts. ... once the car moved this far since the last query, a turn off the route too.
FULL_STOP_MAX_SPEED = 0.1  # m/s Max speed for considering car is stopped.
LOOK_AHEAD_HORIZON_TIME = 15.  # s. Time horizon for look ahead of turn speed sections to provide on liveMapData msg.
MAP_TURN_PATH = "/dev/shm/dp_map_turn"  # read by dp_map_turn.py, the format is documented there
MAP_TURN_HORIZON = 1000.  # mts. Enough to slow down gently from 110 km/h.
LANE_WIDTH = 2.7  # Lane width estimate. Used for detecting departures from way.
