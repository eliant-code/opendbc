#!/usr/bin/env python3
"""EliPilot: every frame of a low-speed turn (path angle and curvature together, core/turn_boost.py) passes the safety checks,
and the checks on both signals still hold in angle mode."""
import unittest
from types import SimpleNamespace

from ...core.human_turn import HumanTurnDetector
from ...core.lateral_angle_ext import LateralAngleExt
from ...core.turn_boost import CURVATURE_MAX
from .ford_bluepilot_common import BPFordTestCase


class TestFordTurnSignals(BPFordTestCase):
  CANFD = False

  def test_a_whole_turn_is_accepted(self):
    for v in (2., 4., 6., 8.3, 8.8):
      for side in (-1, 1):
        shared = SimpleNamespace(path_angle_last=0., human_turn_detector=HumanTurnDetector(), precision_type=1,
                                 bp_curvature_deviation_limited=False)
        ext = LateralAngleExt(SimpleNamespace(carFingerprint=""), SimpleNamespace(get_current_curvature=lambda CS: 0., lp=None, lateral_delay=.15,
                                                                                  model=None), shared)
        ext.update_angle_params(None)
        ext.low_speed_turns = True
        self.set_meas(0, v)
        self.tx(self.lka_bp_status_msg(True, 0.0))
        self.tx(self.lat(False, 0, 0, 0, 0))
        most = 0.
        for frame in range(260):
          desired, blinker = (side * .1, True) if frame < 100 else (0., True) if frame < 160 else (side * .1, frame % 7 > 2)
          out = SimpleNamespace(vEgoRaw=v, vEgo=v, steeringPressed=False, steeringTorque=0., steeringAngleDeg=0.,
                                leftBlinker=blinker and side < 0, rightBlinker=blinker and side > 0)
          r = ext.update_angle_strategy(SimpleNamespace(latActive=True), SimpleNamespace(out=out), SimpleNamespace(curvature=desired))
          most = max(most, abs(r.apply_curvature))
          self.safety.set_timer(frame * 50000)  # 20 Hz
          with self.subTest(v=v, side=side, frame=frame):
            self.assertTrue(self.tx(self.lat(True, 0, -r.path_angle, -r.apply_curvature, 0)))
        self.assertAlmostEqual(most, CURVATURE_MAX if v < 8.5 else most)
        self.assertGreater(most, .01)

  def test_the_limits_still_hold(self):
    self.set_meas(0, 4.)
    self.tx(self.lka_bp_status_msg(True, 0.0))
    for path_angle, curvature in ((0., .004), (.1, .001), (.6, 0.)):  # curvature step, path angle step, path angle range
      self.tx(self.lat(False, 0, 0, 0, 0))
      self.assertFalse(self.tx(self.lat(True, 0, path_angle, curvature, 0)))


if __name__ == "__main__":
  unittest.main()
