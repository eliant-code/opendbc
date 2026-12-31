"""EliPilot: full steering effort for low-speed turns (core/turn_boost.py)."""
import unittest
from types import SimpleNamespace

from ..core.human_turn import HumanTurnDetector
from ..core.lateral_angle_ext import FORD_DBC_PATH_ANGLE_MAX, FORD_DBC_PATH_ANGLE_MIN, LateralAngleExt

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

  def run(self, desired, frames=60, v=4.5, blinker=None, curvature=0., pressed=False, torque=0.):
    self.curvature = curvature
    out = SimpleNamespace(vEgoRaw=v, vEgo=v, steeringPressed=pressed, steeringTorque=torque, steeringAngleDeg=0.,
                          leftBlinker=blinker in (LEFT, "both"), rightBlinker=blinker in (RIGHT, "both"))
    return [self.ext.update_angle_strategy(SimpleNamespace(latActive=True), SimpleNamespace(out=out),
                                           SimpleNamespace(curvature=desired)).path_angle for _ in range(frames)]


class TestTurnBoost(unittest.TestCase):
  def assertUnchanged(self, *args, **kwargs):
    self.assertEqual(Car(True).run(*args, **kwargs), Car(False).run(*args, **kwargs))

  def test_full_effort_while_behind(self):
    for side, limit in ((LEFT, FORD_DBC_PATH_ANGLE_MIN), (RIGHT, FORD_DBC_PATH_ANGLE_MAX)):
      self.assertAlmostEqual(Car().run(side * .07, blinker=side, curvature=side * .02)[-1], limit)

  def test_nothing_extra_once_it_has_caught_up(self):
    for side in (LEFT, RIGHT):
      for curvature in (.05, .08):
        self.assertAlmostEqual(Car().run(side * .05, v=4.5, blinker=side, curvature=side * curvature)[-1], side * .05 * 4.5 * 1.3)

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
      self.assertGreater(abs(helped[-1]), abs(opposed[-1]))

  def test_limits(self):
    for v in (1.5, 3., 5., 8.):
      for side in (LEFT, RIGHT):
        car, last = Car(), 0.
        for desired, blinker in ((.12, side), (.02, side), (.12, side), (0., None)):
          for angle in car.run(side * desired, frames=40, v=v, blinker=blinker):
            self.assertLessEqual(abs(angle - last), .055 + 1e-9)
            self.assertTrue(FORD_DBC_PATH_ANGLE_MIN <= angle <= FORD_DBC_PATH_ANGLE_MAX)
            last = angle

  def test_lets_go_at_the_end(self):
    for blinker in (LEFT, None):  # the blinker can go off by itself first
      car = Car()
      self.assertAlmostEqual(car.run(-.1, blinker=LEFT)[-1], FORD_DBC_PATH_ANGLE_MIN)
      self.assertAlmostEqual(car.run(0., frames=12, blinker=blinker)[-1], 0.)


if __name__ == "__main__":
  unittest.main()
