#!/usr/bin/env python3
"""EliPilot: at full request the path angle still steers to the side asked for (it used to be packed as the other side)."""
import unittest
from types import SimpleNamespace

import numpy as np

from ....can.dbc import DBC
from ...core.human_turn import HumanTurnDetector
from ...core.lateral_angle_ext import LateralAngleExt
from .ford_bluepilot_common import BPFordTestCase

PATH_ANGLE = DBC("ford_lincoln_base_pt").name_to_msg["LateralMotionControl"].sigs["LatCtlPath_An_Actl"]


def path_angle_on_wire(data: bytes) -> float:
  bit, raw = PATH_ANGLE.start_bit, 0
  for _ in range(PATH_ANGLE.size):
    raw = raw << 1 | (data[bit // 8] >> (bit % 8) & 1)
    bit = bit - 1 if bit % 8 else bit + 15
  return raw * PATH_ANGLE.factor + PATH_ANGLE.offset


class TestFordPathAngleSide(BPFordTestCase):
  CANFD = False

  def test_never_packed_as_the_other_side(self):
    for low_speed_turns in (False, True):
      for v in (5., 6.1, 7., 8.):
        for side in (-1, 1):
          for start in np.arange(0., .03, .001):
            shared = SimpleNamespace(path_angle_last=0., human_turn_detector=HumanTurnDetector(), precision_type=1,
                                     bp_curvature_deviation_limited=False)
            inputs = SimpleNamespace(get_current_curvature=lambda CS: 0., lp=None, lateral_delay=.15, model=None)
            ext = LateralAngleExt(SimpleNamespace(carFingerprint=""), inputs, shared)
            ext.update_angle_params(None)
            ext.low_speed_turns = low_speed_turns
            out = SimpleNamespace(vEgoRaw=v, vEgo=v, steeringPressed=False, steeringTorque=0., steeringAngleDeg=0.,
                                  leftBlinker=side < 0, rightBlinker=side > 0)
            for frame in range(30):
              k = side * min(.5 / (1.3 * v) + .02, start + .006 * frame)
              inputs.model = SimpleNamespace(orientationRate=SimpleNamespace(z=[k * v] * 33, t=[.1 * i for i in range(33)]),
                                             velocity=SimpleNamespace(x=[v] * 33), meta=SimpleNamespace(laneChangeState=0, laneChangeDirection=0))
              r = ext.update_angle_strategy(SimpleNamespace(latActive=True), SimpleNamespace(out=out), SimpleNamespace(curvature=k))
              data = bytes(self.lat(True, 0, -r.path_angle, -r.apply_curvature, 0)[0].data[0:8])
              sent = path_angle_on_wire(data)
              self.assertAlmostEqual(sent, -r.path_angle, delta=.0006, msg=f"{low_speed_turns=} {v=} {side=} {start=} {frame=}")


if __name__ == "__main__":
  unittest.main()
