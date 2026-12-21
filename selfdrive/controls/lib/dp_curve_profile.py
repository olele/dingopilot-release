import math

from openpilot.common.numpy_fast import interp
from openpilot.common.conversions import Conversions as CV

# How the car slows for a curve or a roundabout on the map, one profile for both. A little speed to lose is lost
# gently, more a little firmer, never more than a light touch of the brake: a car behind must never be surprised.
# The rate depends on the set speed and the curve speed, not the car's speed, so it does not change on the way.
DECEL_LOSS_BP = [10., 20., 30., 40.]  # km/h to lose
DECEL_V = [0.5, 0.6, 0.7, 0.8]  # m/s^2


def decel_for(v_cruise, v_target):
  return interp((v_cruise - v_target) * CV.MS_TO_KPH, DECEL_LOSS_BP, DECEL_V)


def allowed_speed(v_target, distance, reach_s, decel):
  """The speed allowed `distance` m before a curve driven at `v_target`, reached `reach_s` before it."""
  return math.sqrt(v_target ** 2 + 2. * decel * max(distance - v_target * reach_s, 0.))
