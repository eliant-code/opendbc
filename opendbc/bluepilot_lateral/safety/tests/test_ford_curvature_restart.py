#!/usr/bin/env python3
"""EliPilot: in curvature mode, steering that starts from zero in a bend (engaging, or after the driver's own turn) is accepted by
the safety checks from the first frame, and gets there. It used to be refused until the bend eased (BluePilot's later fix)."""
import unittest
from types import SimpleNamespace

from ...core.lateral_curv_ext import apply_ford_curvature_limits_ext
from .ford_bluepilot_common import CURVATURE_TO_CAN, BPFordTestCase


class TestFordCurvatureRestart(BPFordTestCase):
  CANFD = False

  def test_start_in_a_bend(self):
    CP = SimpleNamespace(flags=0)
    for v in range(10, 34):
      for lateral_accel in (0.8, 1.5, 2.5):
        for side in (-1, 1):
          with self.subTest(v=v, lateral_accel=lateral_accel, side=side):
            curvature = side * min(lateral_accel / v ** 2, .019)
            self.set_meas(curvature, v)
            self.tx(self.lat(False, 0, 0, 0, 0))
            last = 0.
            for frame in range(40):  # 2 s
              last, _, _ = apply_ford_curvature_limits_ext(curvature, last, curvature, v, 0, True, CP)
              self.safety.set_timer(frame * 50000)
              self.assertTrue(self.tx(self.lat(True, 0, 0, last, 0)), frame)
            self.assertAlmostEqual(last, curvature, delta=2 / CURVATURE_TO_CAN)


if __name__ == "__main__":
  unittest.main()
