import copy
from opendbc.can import CANDefine, CANParser
from opendbc.car import Bus, create_button_events, structs
from opendbc.car.common.conversions import Conversions as CV
from opendbc.car.interfaces import CarStateBase
from opendbc.car.tesla.values import DBC, CANBUS, GEAR_MAP, STEER_DISENGAGE_THRESHOLD, STEER_THRESHOLD, TeslaFlags

# VCLEFT/VCRIGHT_doorStatus latch values: 1 OPENED, 4 OPENING, 5 AJAR
LATCH_OPEN = (1, 4, 5)
DOOR_LATCHES = (
  ("VCLEFT_doorStatus", "VCLEFT_frontLatchStatus"),
  ("VCLEFT_doorStatus", "VCLEFT_rearLatchStatus"),
  ("VCRIGHT_doorStatus", "VCRIGHT_frontLatchStatus"),
  ("VCRIGHT_doorStatus", "VCRIGHT_rearLatchStatus"),
  ("VCRIGHT_doorStatus", "VCRIGHT_trunkLatchStatus"),
)


from opendbc.sunnypilot.car.tesla.carstate_ext import CarStateExt

ButtonType = structs.CarState.ButtonEvent.Type
STEERING_KNUCKLE_ARM_LENGTH_M = 0.11


class CarState(CarStateBase, CarStateExt):
  def __init__(self, CP, CP_SP):
    CarStateBase.__init__(self, CP, CP_SP)
    CarStateExt.__init__(self, CP, CP_SP)
    self.can_define = CANDefine(DBC[CP.carFingerprint][Bus.party])
    self.shifter_values = self.can_define.dv["DI_systemStatus"]["DI_gear"]

    self.summon = False
    self.summon_prev = False
    self.cruise_override = False
    self.cruise_enabled_prev = False

    self.hands_on_level = 0
    self.prev_acc_state = 0
    self.das_control = None
    self.seatbelt_unlatched = True
    self.door_open = False
    self.door_bit_ignored = False

  def update_summon_state(self, summon_state: str, cruise_enabled: bool):
    summon_now = summon_state in ("ACTIVE", "COMPLETE", "SELFPARK_STARTED")
    if summon_now and not self.summon_prev and not self.cruise_enabled_prev:
      self.summon = True
    if not summon_now:
      self.summon = False
    self.summon_prev = summon_now
    self.cruise_enabled_prev = cruise_enabled

  def update(self, can_parsers) -> tuple[structs.CarState, structs.CarStateSP]:
    cp_party = can_parsers[Bus.party]
    cp_ap_party = can_parsers[Bus.ap_party]
    ret = structs.CarState()
    ret_sp = structs.CarStateSP()

    # Vehicle speed
    ret.vEgoRaw = cp_party.vl["DI_speed"]["DI_vehicleSpeed"] * CV.KPH_TO_MS
    ret.vEgo, ret.aEgo = self.update_speed_kf(ret.vEgoRaw)

    # Displayed speed: ~1% scale vs DI_vehicleSpeed, with half-unit hysteresis
    ui_speed_units = self.can_define.dv["DI_speed"]["DI_uiSpeedUnits"].get(int(cp_party.vl["DI_speed"]["DI_uiSpeedUnits"]), None)
    ui_speed_scale = 1.01
    if ui_speed_units == "DI_SPEED_KPH":
      ret.vEgoCluster = cp_party.vl["DI_speed"]["DI_uiSpeed"] * CV.KPH_TO_MS
    elif ui_speed_units == "DI_SPEED_MPH":
      ret.vEgoCluster = cp_party.vl["DI_speed"]["DI_uiSpeed"] * CV.MPH_TO_MS

    # Gas pedal
    ret.gasPressed = cp_party.vl["DI_speed"]["DI_accelPedalPressed"] == 1

    # Brake pedal
    ret.brakePressed = cp_party.vl["ESP_status"]["ESP_driverBrakeApply"] == 2

    # Steering wheel
    epas_status = cp_party.vl["EPAS3S_sysStatus"]
    self.hands_on_level = epas_status["EPAS3S_handsOnLevel"]
    ret.steeringAngleDeg = -epas_status["EPAS3S_internalSAS"]
    ret.steeringRateDeg = -cp_ap_party.vl["SCCM_steeringAngleSensor"]["SCCM_steeringAngleSpeed"]
    ret.steeringTorque = -epas_status["EPAS3S_torsionBarTorque"]
    # Convert rack force to estimated steering-wheel torque using static rack geometry only - as if EPS was not present
    ret.steeringTorqueEps = -epas_status["EPAS3S_steeringRackForce"] * STEERING_KNUCKLE_ARM_LENGTH_M / self.CP.steerRatio

    # stock handsOnLevel uses >0.5 for 0.25s, but is too slow
    ret.steeringPressed = self.update_steering_pressed(abs(ret.steeringTorque) > STEER_THRESHOLD, 5)

    eac_status = self.can_define.dv["EPAS3S_sysStatus"]["EPAS3S_eacStatus"].get(int(epas_status["EPAS3S_eacStatus"]), None)
    ret.steerFaultPermanent = eac_status == "EAC_FAULT"
    ret.steerFaultTemporary = eac_status == "EAC_INHIBITED"

    # Tesla EPS enforces steering disengagement on union of handsOnLevel (slow overrides) and high angle rate faults (fast overrides, high speed)
    eac_error_code = self.can_define.dv["EPAS3S_sysStatus"]["EPAS3S_eacErrorCode"].get(int(epas_status["EPAS3S_eacErrorCode"]), None)
    eps_disengages = self.hands_on_level >= 3 or (eac_status == "EAC_INHIBITED" and
                                                         eac_error_code == "EAC_ERROR_HIGH_ANGLE_RATE_SAFETY")
    ret.steeringDisengage = eps_disengages or abs(ret.steeringTorque) > STEER_DISENGAGE_THRESHOLD

    # Cruise state
    cruise_state = self.can_define.dv["DI_state"]["DI_cruiseState"].get(int(cp_party.vl["DI_state"]["DI_cruiseState"]), None)
    speed_units = self.can_define.dv["DI_state"]["DI_speedUnits"].get(int(cp_party.vl["DI_state"]["DI_speedUnits"]), None)

    # DI_autoparkState is used by Summon, not autopark (which uses DAS_autopilotState = ACTIVE_AUTOPARK)
    summon_state = self.can_define.dv["DI_state"]["DI_autoparkState"].get(int(cp_party.vl["DI_state"]["DI_autoparkState"]), None)
    cruise_enabled = cruise_state in ("ENABLED", "STANDSTILL", "OVERRIDE", "PRE_FAULT", "PRE_CANCEL")
    self.cruise_override = cruise_state in ("OVERRIDE")
    self.update_summon_state(summon_state, cruise_enabled)

    # Match panda safety cruise engaged logic
    ret.cruiseState.enabled = cruise_enabled and not self.summon
    if speed_units == "KPH":
      ret.cruiseState.speedCluster = cp_party.vl["DI_state"]["DI_digitalSpeed"] * CV.KPH_TO_MS
    elif speed_units == "MPH":
      ret.cruiseState.speedCluster = cp_party.vl["DI_state"]["DI_digitalSpeed"] * CV.MPH_TO_MS
    # compensate cruising speed to avoid tesla speedometer showing above the max set speed
    ret.cruiseState.speed = max(ret.cruiseState.speedCluster / ui_speed_scale, 1e-3)

    ret.cruiseState.available = cruise_state == "STANDBY" or ret.cruiseState.enabled
    ret.cruiseState.standstill = False  # This needs to be false, since we can resume from stop without sending anything special
    ret.standstill = cp_party.vl["ESP_B"]["ESP_vehicleStandstillSts"] == 1
    ret.accFaulted = cruise_state == "FAULT"

    acc_state = cp_ap_party.vl["DAS_control"]["DAS_accState"]
    ret.buttonEvents = [
      *create_button_events(
        acc_state,
        self.prev_acc_state,
        {13: ButtonType.cancel},
      ),
    ]
    self.prev_acc_state = acc_state

    # Gear
    ret.gearShifter = GEAR_MAP[self.can_define.dv["DI_systemStatus"]["DI_gear"].get(int(cp_party.vl["DI_systemStatus"]["DI_gear"]), "DI_GEAR_INVALID")]

    # HW4 gen2 doesn't send UI_warning, and moved DAS_status from 0x39b to 0x399
    if self.CP.flags & TeslaFlags.HW4_GEN2:
      # Yaw rate from the restraint control module, positive to the left
      ret.yawRate = cp_party.vl["RCM_inertial1"]["RCM_yawRate"]

      # allDoorsClosed is really "autopark available": it also drops above ~37 km/h and stays down after stopping,
      # so a drop while driving isn't a door. The latches below replace it when the VEHICLE bus is tapped
      if cp_party.vl["VehicleStatus"]["allDoorsClosed"] == 1:
        self.door_open = self.door_bit_ignored = False
      elif not self.door_open and not self.door_bit_ignored:
        self.door_bit_ignored = ret.vEgo > 5.
        self.door_open = not self.door_bit_ignored
      ret.doorOpen = self.door_open

      # Blindspot
      ret.leftBlindspot = cp_ap_party.vl["DAS_statusGen2"]["DAS_blindSpotRearLeft"] != 0
      ret.rightBlindspot = cp_ap_party.vl["DAS_statusGen2"]["DAS_blindSpotRearRight"] != 0

      # Blinkers, seatbelt and doors, only available with the VEHICLE bus tapped
      if self.CP.flags & TeslaFlags.HW4_GEN2_VEHICLE_BUS:
        cp_vehicle = can_parsers[Bus.adas]
        ret.leftBlinker = cp_vehicle.vl["VCFRONT_lighting"]["VCFRONT_indicatorLeftRequest"] != 0
        ret.rightBlinker = cp_vehicle.vl["VCFRONT_lighting"]["VCFRONT_indicatorRightRequest"] != 0
        # VCFRONT_vehicleStatus is multiplexed, the restraint signals are on page 0
        if cp_vehicle.vl["VCFRONT_vehicleStatus"]["VCFRONT_vehicleStatusIndex"] == 0:
          self.seatbelt_unlatched = cp_vehicle.vl["VCFRONT_vehicleStatus"]["VCFRONT_driverBuckleStatus"] != 1
        ret.seatbeltUnlatched = self.seatbelt_unlatched

        # Doors and trunk from their latches, closing counts as closed (the latch is cinching)
        ret.doorOpen = any(cp_vehicle.vl[msg][sig] in LATCH_OPEN for msg, sig in DOOR_LATCHES)
    else:
      # Doors
      ret.doorOpen = cp_party.vl["UI_warning"]["anyDoorOpen"] == 1

      # Blinkers
      ret.leftBlinker = cp_party.vl["UI_warning"]["leftBlinkerBlinking"] in (1, 2)
      ret.rightBlinker = cp_party.vl["UI_warning"]["rightBlinkerBlinking"] in (1, 2)

      # Seatbelt
      ret.seatbeltUnlatched = cp_party.vl["UI_warning"]["buckleStatus"] != 1

      # Blindspot
      ret.leftBlindspot = cp_ap_party.vl["DAS_status"]["DAS_blindSpotRearLeft"] != 0
      ret.rightBlindspot = cp_ap_party.vl["DAS_status"]["DAS_blindSpotRearRight"] != 0

    # AEB
    ret.stockAeb = cp_ap_party.vl["DAS_control"]["DAS_aebEvent"] == 1

    # LKAS
    ret.stockLkas = cp_ap_party.vl["DAS_steeringControl"]["DAS_steeringControlType"] == 2  # LANE_KEEP_ASSIST

    # Stock Autosteer should be disengaged (includes FSD)
    # TODO: find for TESLA_MODEL_X and HW2.5 vehicles
    if not (self.CP.flags & TeslaFlags.MISSING_DAS_SETTINGS):
      if self.CP.flags & TeslaFlags.HW4_GEN2:
        # HW4 gen2 sends DAS_settings on the party bus instead of the autopilot party bus
        ret.invalidLkasSetting = cp_party.vl["DAS_settings"]["DAS_autosteerEnabled"] != 0
      else:
        ret.invalidLkasSetting = cp_ap_party.vl["DAS_status"]["DAS_autopilotState"] not in (0, 1, 2) # DISABLED, UNAVAILABLE, AVAILABLE

    # Buttons # ToDo: add Gap adjust button

    # Messages needed by carcontroller
    self.das_control = copy.copy(cp_ap_party.vl["DAS_control"])

    CarStateExt.update_ext(self, ret, ret_sp, can_parsers)

    return ret, ret_sp

  @staticmethod
  def get_can_parsers(CP, CP_SP):
    parsers = {
      Bus.party: CANParser(DBC[CP.carFingerprint][Bus.party], [], CANBUS.party),
      Bus.ap_party: CANParser(DBC[CP.carFingerprint][Bus.party], [], CANBUS.autopilot_party),
      **CarStateExt.get_parser(CP, CP_SP),
    }

    if CP.flags & TeslaFlags.HW4_GEN2_VEHICLE_BUS:
      parsers[Bus.adas] = CANParser(DBC[CP.carFingerprint][Bus.adas], [], CANBUS.vehicle)

    return parsers
