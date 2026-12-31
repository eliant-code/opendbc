"""EliPilot: full steering effort for a turn asked for with the blinker (low-speed turns), angle mode only.

The rack is slow to turn in at low speed, so the car falls behind the turn the model plans. While it is behind, more is asked
of the rack, up to the most the path angle signal and its limits allow; the extra goes as the car catches up.
Nothing changes without the blinker, above the speed below which the blinker means a turn, or on gentle bends.
"""
from numpy import interp

TURN_EFFORT = 3.0  # extra request per curvature that is missing
TURN_SPEED = (30 / 3.6, 32 / 3.6)  # m/s, full effort below, none above (the blinker means a lane change from 32 km/h)
TURN_CURVATURE = (0.005, 0.010)  # 1/m, none below, full above (200 m and 100 m radius)


def turn_effort(CS, v_ego: float, desired_curvature: float) -> float:
  """0 to 1. Curvature is positive to the right."""
  if CS.leftBlinker == CS.rightBlinker:
    return 0.0
  if (desired_curvature > 0) != CS.rightBlinker:
    return 0.0
  # steeringTorque is positive to the left: never push harder against the driver
  if CS.steeringPressed and (CS.steeringTorque < 0) != CS.rightBlinker:
    return 0.0
  return float(interp(v_ego, TURN_SPEED, [1.0, 0.0]) * interp(abs(desired_curvature), TURN_CURVATURE, [0.0, 1.0]))


def missing_curvature(desired_curvature: float, current_curvature: float) -> float:
  """What the car still has to turn in, never less than nothing."""
  if desired_curvature > 0:
    return max(0.0, desired_curvature - current_curvature)
  return min(0.0, desired_curvature - current_curvature)
