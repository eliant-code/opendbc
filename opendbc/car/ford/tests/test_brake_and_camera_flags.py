"""EliPilot: Ford brake, stability and camera flags that openpilot longitudinal has to act on (from BluePilot's fixes)."""
import unittest

from opendbc.can import CANPacker, CANParser
from opendbc.car import Bus, gen_empty_fingerprint, structs
from opendbc.car.ford.fordcan import CanBus
from opendbc.car.ford.interface import CarInterface
from opendbc.car.ford.values import CAR, DBC
from opendbc.car.structs import CarParams
from opendbc.safety.tests.common import CANPackerSafety
from opendbc.safety.tests.libsafety import libsafety_py

DT_NS = 10_000_000


class Car:
  def __init__(self, longitudinal=True):
    fingerprint = gen_empty_fingerprint()
    fingerprint[0][0x5A] = 8  # Gear_Shift_by_Wire_FD1: an automatic
    self.CP = CarInterface.get_params(CAR.FORD_FOCUS_MK4, fingerprint, [], longitudinal, False, False)
    assert self.CP.openpilotLongitudinalControl == longitudinal
    self.CI = CarInterface(self.CP)
    self.CAN = CanBus(self.CP)
    self.packer = CANPacker(DBC[CAR.FORD_FOCUS_MK4][Bus.pt])
    self.t = 0
    self.step()  # the parsers learn the messages that are read

  def step(self, **messages):
    """One 10 ms step with these messages: name={signal: value}. ACCDATA and IPMA_Data come from the camera."""
    self.t += DT_NS
    msgs = [self.packer.make_can_msg(name, self.CAN.camera if name in ("ACCDATA", "IPMA_Data") else self.CAN.main, values)
            for name, values in messages.items()]
    return self.CI.update([(self.t, msgs)])

  def engine_cut_sent(self):
    """CmbbEngTqMn_B_Rq in the ACCDATA openpilot sends next."""
    CC = structs.CarControl(enabled=True, longActive=True).as_reader()
    for _ in range(2):
      _, sends = self.CI.apply(CC, self.t)
      for addr, dat, bus in sends:
        if addr == 0x186:
          parser = CANParser(DBC[CAR.FORD_FOCUS_MK4][Bus.pt], [("ACCDATA", float("nan"))], bus)
          parser.update([(self.t, [(addr, dat, bus)])])
          return parser.vl["ACCDATA"]["CmbbEngTqMn_B_Rq"]
    raise AssertionError("no ACCDATA sent")


class TestBrakeAndCameraFlags(unittest.TestCase):
  def test_stability_control_or_abs(self):
    for abs_active in (0, 1):
      for stability in (0, 1):
        ret = Car().step(DesiredTorqBrk={"AbsActv_B_Actl": abs_active, "StabCtlBrkActv_B_Actl": stability})
        self.assertEqual(ret.espActive, bool(abs_active or stability))

  def test_hot_brakes(self):
    for longitudinal, cruise, disabled, warm, fault in ((True, 5, 1, 1, True), (True, 5, 0, 1, False), (True, 3, 1, 0, False), (False, 5, 1, 1, False)):
      with self.subTest(longitudinal=longitudinal, cruise=cruise, disabled=disabled):
        ret = Car(longitudinal).step(EngBrakeData={"CcStat_D_Actl": cruise}, ACCDATA={},
                                     DesiredTorqBrk={"AccBrkDis_B_Actl": disabled, "AccBrkWarm_B_Actl": warm})
        self.assertEqual(ret.accFaulted, fault)

  def test_camera_engine_cut_is_passed_on(self):
    car = Car()
    self.assertEqual(car.engine_cut_sent(), 0)
    for cut in (0, 1, 0, 1):
      car.step(ACCDATA={"CmbbEngTqMn_B_Rq": cut})
      self.assertEqual(car.engine_cut_sent(), cut)
    for _ in range(10):  # between messages, or a few missed
      car.step()
    self.assertEqual(car.engine_cut_sent(), 1)
    for _ in range(10):  # the camera is gone
      car.step()
    self.assertEqual(car.engine_cut_sent(), 0)

  def test_safety_accepts_the_engine_cut(self):
    safety = libsafety_py.libsafety
    safety.set_safety_hooks(CarParams.SafetyModel.ford, Car().CP.safetyConfigs[-1].safetyParam)
    safety.init_tests()
    packer = CANPackerSafety(DBC[CAR.FORD_FOCUS_MK4][Bus.pt])
    for cut in (0, 1):
      values = {"AccPrpl_A_Rq": -5., "AccPrpl_A_Pred": -5., "AccBrkTot_A_Rq": 0., "CmbbEngTqMn_B_Rq": cut}
      self.assertTrue(safety.safety_tx_hook(packer.make_can_msg_safety("ACCDATA", 0, values)))

  def test_a_burst_of_camera_status_is_not_its_rate(self):
    car = Car()
    for i in range(400):  # 20 in the first second, then 1 Hz
      if i % 5 == 0 if i < 105 else i % 100 == 0:
        car.step(IPMA_Data={})
      else:
        car.step()
    state = car.CI.can_parsers[Bus.cam].message_states[0x3D8]
    self.assertEqual(state.timeout_threshold, 10e9)

  def test_the_camera_messages_are_optional_where_they_were(self):
    states = Car().CI.can_parsers[Bus.cam].message_states
    self.assertTrue(states[0x186].ignore_alive)
    self.assertFalse(states[0x3D8].ignore_alive)


if __name__ == "__main__":
  unittest.main()
