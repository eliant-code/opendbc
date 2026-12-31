from opendbc.can import CANDefine, CANParser
from opendbc.car import Bus, create_button_events, structs
from opendbc.car.common.conversions import Conversions as CV
from opendbc.car.ford.fordcan import CanBus
from opendbc.car.ford.intelligent_speed import learn_tolerance
from opendbc.car.ford.values import DBC, CarControllerParams, FordFlags
from opendbc.car.interfaces import CarStateBase

ButtonType = structs.CarState.ButtonEvent.Type
GearShifter = structs.CarState.GearShifter
TransmissionType = structs.CarParams.TransmissionType


CAMERA_ACC_MAX_AGE = 20  # carState frames (0.2 s): 10 missed camera ACCDATA


class CarState(CarStateBase):
  def __init__(self, CP):
    super().__init__(CP)
    can_define = CANDefine(DBC[CP.carFingerprint][Bus.pt])
    if CP.transmissionType == TransmissionType.automatic:
      self.shifter_values = can_define.dv["PowertrainData_10"]["TrnRng_D_Rq"]

    self.distance_button = 0
    self.lc_button = 0
    # EliPilot: iACC set-speed request in openpilot longitudinal (intelligent_speed.py). speed_sign_follow is set by
    # openpilot at car start (FordFollowSpeedSigns); the tolerance is learned from the camera, and openpilot saves
    # and restores it across drives (FordSpeedSignTolerance).
    self.speed_sign_follow = False
    self.speed_sign_tolerance_kph: int | None = None
    # EliPilot: the camera's request to cut engine torque in an emergency braking event (camera_aeb_torque_cut)
    self.stock_aeb_torque_cut = False
    self._camera_acc_age = CAMERA_ACC_MAX_AGE

  def update(self, can_parsers) -> structs.CarState:
    cp = can_parsers[Bus.pt]
    cp_cam = can_parsers[Bus.cam]

    ret = structs.CarState()

    # Occasionally on startup, the ABS module recalibrates the steering pinion offset, so we need to block engagement
    # The vehicle usually recovers out of this state within a minute of normal driving
    ret.vehicleSensorsInvalid = cp.vl["SteeringPinion_Data"]["StePinCompAnEst_D_Qf"] != 3

    # car speed
    ret.vEgoRaw = cp.vl["BrakeSysFeatures"]["Veh_V_ActlBrk"] * CV.KPH_TO_MS
    ret.vEgo, ret.aEgo = self.update_speed_kf(ret.vEgoRaw)
    ret.yawRate = cp.vl["Yaw_Data_FD1"]["VehYaw_W_Actl"]
    ret.standstill = cp.vl["DesiredTorqBrk"]["VehStop_D_Stat"] == 1

    # gas pedal
    ret.gasPressed = cp.vl["EngVehicleSpThrottle"]["ApedPos_Pc_ActlArb"] / 100. > 1e-6

    # brake pedal
    ret.brakePressed = cp.vl["EngBrakeData"]["BpedDrvAppl_D_Actl"] == 2
    ret.parkingBrake = cp.vl["DesiredTorqBrk"]["PrkBrkStatus"] in (1, 2)

    # steering wheel
    ret.steeringAngleDeg = cp.vl["SteeringPinion_Data"]["StePinComp_An_Est"]
    ret.steeringTorque = cp.vl["EPAS_INFO"]["SteeringColumnTorque"]
    ret.steeringPressed = self.update_steering_pressed(abs(ret.steeringTorque) > CarControllerParams.STEER_DRIVER_ALLOWANCE, 5)
    ret.steerFaultTemporary = cp.vl["EPAS_INFO"]["EPAS_Failure"] == 1
    ret.steerFaultPermanent = cp.vl["EPAS_INFO"]["EPAS_Failure"] in (2, 3)
    ret.espDisabled = cp.vl["Cluster_Info1_FD1"]["DrvSlipCtlMde_D_Rq"] != 0  # 0 is default mode
    # the PSCM stops lane assist (LaActAvail_D_Actl -> 0) when ABS is active
    # EliPilot: or stability-control braking, on which it stops as well (as BluePilot)
    ret.espActive = bool(cp.vl["DesiredTorqBrk"]["AbsActv_B_Actl"]) or bool(cp.vl["DesiredTorqBrk"]["StabCtlBrkActv_B_Actl"])

    if self.CP.flags & FordFlags.CANFD:
      # this signal is always 0 on non-CAN FD cars
      ret.steerFaultTemporary |= cp.vl["Lane_Assist_Data3_FD1"]["LatCtlSte_D_Stat"] not in (1, 2, 3)

    # cruise state
    is_metric = cp.vl["INSTRUMENT_PANEL"]["METRIC_UNITS"] == 1 if not self.CP.flags & FordFlags.CANFD else False
    ret.cruiseState.speed = cp.vl["EngBrakeData"]["Veh_V_DsplyCcSet"] * (CV.KPH_TO_MS if is_metric else CV.MPH_TO_MS)
    ret.cruiseState.enabled = cp.vl["EngBrakeData"]["CcStat_D_Actl"] in (4, 5)
    ret.cruiseState.available = cp.vl["EngBrakeData"]["CcStat_D_Actl"] in (3, 4, 5)
    ret.cruiseState.nonAdaptive = cp.vl["Cluster_Info1_FD1"]["AccEnbl_B_RqDrv"] == 0
    ret.cruiseState.standstill = cp.vl["EngBrakeData"]["AccStopMde_D_Rq"] == 3
    ret.accFaulted = cp.vl["EngBrakeData"]["CcStat_D_Actl"] in (1, 2)
    if not self.CP.openpilotLongitudinalControl:
      ret.accFaulted = ret.accFaulted or cp_cam.vl["ACCDATA"]["CmbbDeny_B_Actl"] == 1
    else:
      # EliPilot: with very hot brakes the ABS stops braking for cruise, and cruise itself stays on (as BluePilot). Only with
      # cruise on: the ABS also sets this for a few seconds after the ignition is turned on
      ret.accFaulted = ret.accFaulted or (ret.cruiseState.enabled and cp.vl["DesiredTorqBrk"]["AccBrkDis_B_Actl"] == 1)
      self.stock_aeb_torque_cut = self.camera_aeb_torque_cut(cp_cam)

    # gear
    if self.CP.transmissionType == TransmissionType.automatic:
      gear = self.shifter_values.get(cp.vl["PowertrainData_10"]["TrnRng_D_Rq"])
      ret.gearShifter = self.parse_gear_shifter(gear)
    elif self.CP.transmissionType == TransmissionType.manual:
      if bool(cp.vl["BCM_Lamp_Stat_FD1"]["RvrseLghtOn_B_Stat"]):
        ret.gearShifter = GearShifter.reverse
      else:
        ret.gearShifter = GearShifter.drive

    # safety
    ret.stockFcw = bool(cp_cam.vl["ACCDATA_3"]["FcwVisblWarn_B_Rq"])
    ret.stockAeb = bool(cp_cam.vl["ACCDATA_2"]["CmbbBrkDecel_B_Rq"])

    # button presses
    ret.leftBlinker = cp.vl["Steering_Data_FD1"]["TurnLghtSwtch_D_Stat"] == 1
    ret.rightBlinker = cp.vl["Steering_Data_FD1"]["TurnLghtSwtch_D_Stat"] == 2
    # TODO: block this going to the camera otherwise it will enable stock TJA
    ret.genericToggle = bool(cp.vl["Steering_Data_FD1"]["TjaButtnOnOffPress"])
    prev_distance_button = self.distance_button
    prev_lc_button = self.lc_button
    self.distance_button = cp.vl["Steering_Data_FD1"]["AccButtnGapTogglePress"]
    self.lc_button = bool(cp.vl["Steering_Data_FD1"]["TjaButtnOnOffPress"])

    # lock info
    ret.doorOpen = any([cp.vl["BodyInfo_3_FD1"]["DrStatDrv_B_Actl"], cp.vl["BodyInfo_3_FD1"]["DrStatPsngr_B_Actl"],
                        cp.vl["BodyInfo_3_FD1"]["DrStatRl_B_Actl"], cp.vl["BodyInfo_3_FD1"]["DrStatRr_B_Actl"]])
    ret.seatbeltUnlatched = cp.vl["RCMStatusMessage2_FD1"]["FirstRowBuckleDriver"] == 2

    # blindspot sensors
    if self.CP.flags & FordFlags.HAS_BSM:
      cp_bsm = cp_cam if self.CP.flags & FordFlags.CANFD else cp
      ret.leftBlindspot = cp_bsm.vl["Side_Detect_L_Stat"]["SodDetctLeft_D_Stat"] != 0
      ret.rightBlindspot = cp_bsm.vl["Side_Detect_R_Stat"]["SodDetctRight_D_Stat"] != 0

    # Stock steering buttons so that we can passthru blinkers etc.
    self.buttons_stock_values = cp.vl["Steering_Data_FD1"]
    # Stock values from IPMA so that we can retain some stock functionality
    self.acc_tja_status_stock_values = cp_cam.vl["ACCDATA_3"]
    self.lkas_status_stock_values = cp_cam.vl["IPMA_Data"]
    # EliPilot: camera IPMA_Data2 (1 Hz, optional) for the iACC set-speed request; new_ = arrived this frame
    self.ipma_data2_stock_values = cp_cam.vl["IPMA_Data2"]
    self.ipma_data2_new = len(cp_cam.vl_all["IPMA_Data2"]["IsaVLim_D_Rq"]) > 0
    if self.ipma_data2_new:
      tolerance = learn_tolerance(self.ipma_data2_stock_values)
      if tolerance is not None:
        self.speed_sign_tolerance_kph = tolerance

    ret.buttonEvents = [
      *create_button_events(self.distance_button, prev_distance_button, {1: ButtonType.gapAdjustCruise}),
      *create_button_events(self.lc_button, prev_lc_button, {1: ButtonType.lkas}),
    ]

    return ret

  def camera_aeb_torque_cut(self, cp_cam) -> bool:
    """EliPilot: in openpilot longitudinal the camera's ACCDATA doesn't reach the car, and with it this request to the engine. The
    car controller copies it into its own ACCDATA (as BluePilot). The braking itself (ACCDATA_2) isn't blocked."""
    self._camera_acc_age = 0 if len(cp_cam.vl_all["ACCDATA"]["CmbbEngTqMn_B_Rq"]) else min(self._camera_acc_age + 1, CAMERA_ACC_MAX_AGE)
    return self._camera_acc_age < CAMERA_ACC_MAX_AGE and cp_cam.vl["ACCDATA"]["CmbbEngTqMn_B_Rq"] == 1

  @staticmethod
  def get_can_parsers(CP):
    cam = [
      # EliPilot: IPMA_Data2 (1 Hz) is optional, so a car without it never makes the parser invalid
      ("IPMA_Data2", float("nan")),
      # EliPilot: 1 Hz, and more often when it changes: a rate learned from such a burst would make it invalid later (as BluePilot)
      ("IPMA_Data", 1),
    ]
    if CP.openpilotLongitudinalControl:
      cam.append(("ACCDATA", float("nan")))  # EliPilot: optional, see camera_aeb_torque_cut
    return {
      Bus.pt: CANParser(DBC[CP.carFingerprint][Bus.pt], [], CanBus(CP).main),
      Bus.cam: CANParser(DBC[CP.carFingerprint][Bus.pt], cam, CanBus(CP).camera),
    }
