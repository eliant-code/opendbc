"""EliPilot: the speed limit for the Low Speed Adjustment Factor (FordLowSpeedBoostBelow_ang)."""
import unittest

from numpy import interp

from opendbc.bluepilot_lateral.core.lateral_angle_ext import LateralAngleExt


def ext(factor, below_kph, high=1.0):
  e = LateralAngleExt.__new__(LateralAngleExt)
  e.low_speed_curv_factor, e.low_speed_boost_below_kph = factor, below_kph
  e.path_angle_gain_highC_highV, e.high_speed_curv_factor = high, 1.0
  return e


def bluepilot(v, factor, high=1.0):
  # BluePilot's original expression
  return float(interp(v, [13.5, 26.82], [1.30 * factor, high]))


class TestLowSpeedBoost(unittest.TestCase):
  def test_default_is_bluepilot(self):
    for v in (0.0, 5.0, 13.5, 20.0, 30.0):
      for f in (0.5, 1.0, 1.3, 1.5):
        self.assertAlmostEqual(ext(f, 0.0).high_curvature_gain(v), bluepilot(v, f))

  def test_below_30(self):
    e = ext(1.3, 30)
    self.assertAlmostEqual(e.high_curvature_gain(25 / 3.6), 1.30 * 1.3)   # full below 30 km/h
    self.assertAlmostEqual(e.high_curvature_gain(35 / 3.6), 1.30 * 1.15)  # half way to 40 km/h
    self.assertAlmostEqual(e.high_curvature_gain(40 / 3.6), 1.30)         # none from 40 km/h
    self.assertAlmostEqual(e.high_curvature_gain(60 / 3.6), bluepilot(60 / 3.6, 1.0))

  def test_factor_one_changes_nothing(self):
    for v in (2.0, 8.0, 13.5, 20.0, 30.0):
      self.assertAlmostEqual(ext(1.0, 30).high_curvature_gain(v), bluepilot(v, 1.0))


if __name__ == "__main__":
  unittest.main()
