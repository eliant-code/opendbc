"""EliPilot: full steering effort for low-speed turns (core/turn_boost.py)."""
import unittest
from types import SimpleNamespace

import numpy as np

from ..core import turn_boost
from ..core.human_turn import HumanTurnDetector
from ..core.lateral_angle_ext import PATH_ANGLE_LIMIT, LateralAngleExt
from ..core.lateral_inputs import ModelView
from ..host_types import MODEL_PATH_POINTS, MODEL_T_IDXS, LateralInputs

LEFT, RIGHT = -1, 1  # sign of the curvature


class Car:
  """The angle strategy with a car that turns as told, not as asked."""
  def __init__(self, enabled=True):
    self.curvature = 0.
    self.shared = SimpleNamespace(path_angle_last=0., human_turn_detector=HumanTurnDetector(), precision_type=1,
                                  bp_curvature_deviation_limited=False)
    inputs = SimpleNamespace(get_current_curvature=lambda CS: self.curvature, lp=None, lateral_delay=.15, model=None)
    self.ext = LateralAngleExt(SimpleNamespace(carFingerprint=""), inputs, self.shared)
    self.ext.update_angle_params(None)
    self.ext.low_speed_turns = enabled

  def run(self, desired, frames=60, v=4.5, blinker=None, curvature=0., pressed=False, torque=0., active=True):
    """The (path angle, curvature) of each frame."""
    self.curvature = curvature
    out = SimpleNamespace(vEgoRaw=v, vEgo=v, steeringPressed=pressed, steeringTorque=torque, steeringAngleDeg=0.,
                          leftBlinker=blinker in (LEFT, "both"), rightBlinker=blinker in (RIGHT, "both"))
    results = [self.ext.update_angle_strategy(SimpleNamespace(latActive=active), SimpleNamespace(out=out),
                                              SimpleNamespace(curvature=desired)) for _ in range(frames)]
    return [(r.path_angle, r.apply_curvature) for r in results]


def plan(curvatures, v=4.5):
  """A model plan with these curvatures, evenly spread over 2.5 s, as the car controller gets it."""
  li = LateralInputs(pathSpeed=[v] * MODEL_PATH_POINTS)
  li.pathYawRate = [float(k) * v for k in np.interp(MODEL_T_IDXS, np.linspace(0, 2.5, len(curvatures)), curvatures)]
  return ModelView(li)


class TestTurnBoost(unittest.TestCase):
  def assertUnchanged(self, *args, **kwargs):
    self.assertEqual(Car(True).run(*args, **kwargs), Car(False).run(*args, **kwargs))

  def test_full_effort_while_behind(self):
    for side, limit in ((LEFT, -PATH_ANGLE_LIMIT), (RIGHT, PATH_ANGLE_LIMIT)):
      angle, curvature = Car().run(side * .08, blinker=side, curvature=side * .02)[-1]
      self.assertAlmostEqual(angle, limit)
      self.assertAlmostEqual(curvature, side * turn_boost.CURVATURE_MAX)

  def test_nothing_extra_once_it_has_caught_up(self):
    for side in (LEFT, RIGHT):
      for measured in (.05, .08):
        angle, curvature = Car().run(side * .05, frames=200, blinker=side, curvature=side * measured)[-1]
        self.assertAlmostEqual(angle * turn_boost.RACK_GAIN + curvature, side * .05)

  def test_starts_and_ends_ahead_of_the_plan(self):
    for side in (LEFT, RIGHT):
      def ahead(now, curvatures, side=side):
        return side * turn_boost.start_early(side * now, plan([side * k for k in curvatures]))
      self.assertAlmostEqual(ahead(.05, [.05] * 11), .05)
      self.assertGreater(ahead(.02, [.02, .03, .05, .08, .1] + [.1] * 6), .02)
      self.assertLess(ahead(.08, [.08, .06, .04, .02] + [0.] * 7), .08)
      self.assertGreaterEqual(ahead(.02, [.02, 0., -.1] + [-.1] * 8), 0.)  # never the other way
      # the plan starts from how the car turns now: on the way in that isn't the end of the turn
      self.assertGreaterEqual(ahead(.08, [0., .04, .07, .08] + [.08] * 7), .08)
    self.assertEqual(turn_boost.start_early(.05, None), .05)
    self.assertEqual(turn_boost.start_early(.05, ModelView(LateralInputs(pathYawRate=[.5] * MODEL_PATH_POINTS))), .05)  # a host without the speed

  def test_not_steered_past_straight(self):
    for side in (LEFT, RIGHT):
      car = Car()
      car.run(side * .08, blinker=side)
      for angle, _ in car.run(0., frames=100, blinker=side):  # the car already goes straight
        self.assertGreaterEqual(side * angle, -1e-9)
      car.run(side * .08, blinker=side)
      still_turning = car.run(0., frames=30, blinker=side, curvature=side * .01)
      self.assertLess(min(side * angle for angle, _ in still_turning), -.05)
      self.assertGreaterEqual(min(side * angle for angle, _ in still_turning), -.01 / turn_boost.RACK_GAIN - 1e-9)

  def test_no_curvature_without_steering(self):
    car = Car()
    car.run(-.08, blinker=LEFT)
    self.assertEqual(car.run(-.08, frames=1, blinker=LEFT, active=False)[0], (0., 0.))
    self.assertLessEqual(abs(car.run(-.08, frames=1, blinker=LEFT)[0][1]), .0025)  # and from zero again after that

  def test_only_in_a_turn_to_the_side_of_the_blinker(self):
    for side in (LEFT, RIGHT):
      self.assertUnchanged(side * .07)
      self.assertUnchanged(side * .07, blinker=-side)
      self.assertUnchanged(side * .07, blinker="both")
      self.assertUnchanged(side * .004, blinker=side)  # a gentle bend
      self.assertUnchanged(side * .03, blinker=side, v=32 / 3.6 + .01)

  def test_never_harder_against_the_driver(self):
    for side in (LEFT, RIGHT):  # steeringTorque is positive to the left
      along, against = -2. * side, 2. * side
      opposed = Car().run(side * .07, blinker=side, pressed=True, torque=against, curvature=side * .02)
      self.assertEqual(opposed, Car(False).run(side * .07, blinker=side, pressed=True, torque=against, curvature=side * .02))
      helped = Car().run(side * .07, blinker=side, pressed=True, torque=along, curvature=side * .02)
      self.assertGreater(abs(helped[-1][0]), abs(opposed[-1][0]))
      self.assertEqual(opposed[-1][1], 0.)
      self.assertNotEqual(helped[-1][1], 0.)

  def test_limits(self):
    for v in (1.5, 3., 5., 8.):
      for side in (LEFT, RIGHT):
        car, last, last_curvature = Car(), 0., 0.
        for desired, blinker in ((.12, side), (.02, side), (.12, side), (0., None)):
          for angle, curvature in car.run(side * desired, frames=40, v=v, blinker=blinker):
            self.assertLessEqual(abs(curvature - last_curvature), .0025)
            self.assertLessEqual(abs(curvature), .02)
            last_curvature = curvature
            self.assertLessEqual(abs(angle - last), .055 + 1e-9)
            self.assertLessEqual(abs(angle), PATH_ANGLE_LIMIT)
            last = angle

  def test_lets_go_at_the_end(self):
    for blinker in (LEFT, None):  # the blinker can go off by itself first
      car = Car()
      self.assertAlmostEqual(car.run(-.1, blinker=LEFT)[-1][0], -PATH_ANGLE_LIMIT)
      self.assertEqual(car.run(0., frames=12, blinker=blinker)[-1][1], 0.)
      self.assertAlmostEqual(car.run(0., frames=90, blinker=blinker)[-1][0], 0.)


if __name__ == "__main__":
  unittest.main()
