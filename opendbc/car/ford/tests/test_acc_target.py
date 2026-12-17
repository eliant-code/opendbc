from opendbc.car.common.conversions import Conversions as CV
from opendbc.car.ford.carcontroller import acc_target_kph
from opendbc.car.interfaces import V_CRUISE_MAX


class TestAccTarget:
  def test_set_speed_while_active(self):
    for kph in (30, 50, 80, 110, 144):
      assert abs(acc_target_kph(True, kph * CV.KPH_TO_MS) - kph) < 1e-3

  def test_inactive_keeps_upstream(self):
    assert acc_target_kph(False, 50 * CV.KPH_TO_MS) == V_CRUISE_MAX

  def test_unset_or_out_of_range_keeps_upstream(self):
    # openpilot's unset cruise speed is 255 km/h; 0 or negative is never a real set speed
    for kph in (255, V_CRUISE_MAX, 200, 0, -5):
      assert acc_target_kph(True, kph * CV.KPH_TO_MS) == V_CRUISE_MAX

  def test_always_within_signal_range(self):
    for kph in range(-10, 300, 5):
      for active in (True, False):
        assert 0. <= acc_target_kph(active, kph * CV.KPH_TO_MS) <= 255.
