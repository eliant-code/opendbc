"""EliPilot: full steering effort for a turn asked for with the blinker (low-speed turns), angle mode only.

The Focus rack follows a path angle slowly (0.1 rad/s) and only so far (0.5 rad): about 28 deg/s and 140 deg of wheel. The
curvature signal has its own rate and range in the rack and adds to it, so in these turns both are sent, as Ford's own camera
does. The turn is also started and ended a little ahead of the plan, because the wheel needs the time.
Nothing changes without the blinker, above the speed below which the blinker means a turn, or on gentle bends.
"""
import numpy as np
from numpy import interp

from ..host_types import MODEL_T_IDXS

TURN_SPEED = (30 / 3.6, 32 / 3.6)  # m/s, full effort below, none above (the blinker means a lane change from 32 km/h)
TURN_CURVATURE = (0.005, 0.010)  # 1/m, none below, full above (200 m and 100 m radius)
RACK_GAIN = 0.12  # 1/m per rad: what the rack makes of a path angle at low speed (from the 31 December turns)
MISSING_GAIN = 0.5  # extra request per curvature that is missing
CURVATURE_RATE = 0.005  # 1/m/s: how fast the rack is taken to follow the curvature signal (0.003 to 0.01 on its relatives)
CURVATURE_MAX = 0.0198  # 1/m, just inside the end of the curvature signal and its safety limit (0.02)
CURVATURE_STEP_BP = (5., 16., 25.)  # m/s
CURVATURE_STEP_V = (0.00225, 0.00126, 0.00016)  # 1/m per frame, 10% inside the safety limit
TURN_IN = (0.04, 1.5)  # 1/m/s and s: the turn starts ahead by about half of what the rack needs, not to cut the corner
HELP_AHEAD = 1.0  # s: the driver helps as long as the car turns no more than the plan does by then (it starts from how the car turns now)
HELP_MARGIN = 0.004  # 1/m, about 10 deg of wheel: ...and this much
TURN_OUT = (0.012, 2.5)  # ...and ends ahead by all of it, not to keep turning after the corner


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


def room_after_peak(plan, t, rate: float, ahead: float) -> float:
  """The most curvature from which the wheel, at this rate, can still follow the plan's way out of the bend. The plan starts from
  how the car turns now, so what comes before its peak is the way in, and says nothing about the end."""
  horizon = int(np.sum(t <= ahead))
  peak = int(np.argmax(plan[:horizon]))
  return float(np.min((plan + rate * t)[peak:horizon]))


def start_early(desired_curvature: float, model) -> float:
  """The curvature to ask for now, so that the planned one can be reached in time. Never the other way."""
  if model is None:
    return desired_curvature
  yaw_rate, speed, t = np.array(model.orientationRate.z), np.array(model.velocity.x), np.array(MODEL_T_IDXS)
  if not len(yaw_rate) == len(speed) == len(t):
    return desired_curvature
  sign = 1.0 if desired_curvature > 0 else -1.0
  plan = sign * yaw_rate / np.maximum(speed, 1.5)
  now = abs(desired_curvature)
  need = max(now, float(np.max((plan - TURN_IN[0] * t)[t <= TURN_IN[1]])))  # what comes needs at least this much now
  room = min(now, room_after_peak(plan, t, *TURN_OUT))  # what comes allows at most this much now
  return sign * max(0.0, need + room - now)


def turn_to_come(desired_curvature: float, model) -> float:
  """The curvature the plan has HELP_AHEAD from now, or the one it has now if that is more. Never the other way."""
  if model is None:
    return desired_curvature
  yaw_rate, speed, t = np.array(model.orientationRate.z), np.array(model.velocity.x), np.array(MODEL_T_IDXS)
  if not len(yaw_rate) == len(speed) == len(t):
    return desired_curvature
  sign = 1.0 if desired_curvature > 0 else -1.0
  return sign * max(abs(desired_curvature), sign * float(interp(HELP_AHEAD, t, yaw_rate / np.maximum(speed, 1.5))))


def driver_helps(CS, effort: float, to_come: float, current_curvature: float) -> bool:
  """The driver pushes the wheel into an indicated turn, and not further than the plan goes. turn_effort is nothing already when
  the push is to the other side, without the blinker and from 32 km/h."""
  sign = 1.0 if to_come > 0 else -1.0
  return bool(CS.steeringPressed and effort > 0.0 and sign * (current_curvature - to_come) <= HELP_MARGIN)


def keep_turned(target: float, desired_curvature: float, to_come: float, current_curvature: float) -> float:
  """While the driver helps on the way in, what the wheel has been turned ahead of the plan is not taken back."""
  sign = 1.0 if desired_curvature > 0 else -1.0
  if abs(to_come) <= abs(desired_curvature):
    return target
  return sign * max(sign * target, min(sign * current_curvature, abs(to_come)))


def step_curvature(target: float, last: float, v_ego: float) -> float:
  step = float(interp(v_ego, CURVATURE_STEP_BP, CURVATURE_STEP_V))
  return float(np.clip(np.clip(target, -CURVATURE_MAX, CURVATURE_MAX), last - step, last + step))


def follow_curvature(sent: float, followed: float) -> float:
  """How much of the curvature signal the rack follows by now, one frame later."""
  return float(np.clip(sent, followed - CURVATURE_RATE * 0.05, followed + CURVATURE_RATE * 0.05))


def without_followed(path_angle: float, followed: float, desired_curvature: float, current_curvature: float) -> float:
  """The path angle left to ask for beside the curvature the rack follows. To the other side only as far as the car is seen to
  turn too much: how fast the rack lets go of the curvature signal is not known, and it must not be steered past straight."""
  side = 1.0 if followed > 0 else -1.0
  too_much = max(0.0, side * (current_curvature - desired_curvature))
  lowest = min(0.0, side * path_angle) - too_much / RACK_GAIN
  return side * max(side * path_angle - abs(followed) / RACK_GAIN, lowest)
