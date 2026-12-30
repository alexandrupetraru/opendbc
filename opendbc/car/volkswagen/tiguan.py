"""MQB Evo Gen 2 Tiguan Mk3 receive and control profile.

The profile is selected explicitly or through the passive automatic fallback.
CAN layout checks establish only that the selected harness is compatible; they
are not vehicle identity. Factory radar and Front Assist remain responsible for
collision avoidance.
"""
from opendbc.can import CANDefine
from opendbc.car import Bus, get_safety_config, structs
from opendbc.car.common.conversions import Conversions as CV
from opendbc.car.ecu_addrs import get_ecu_addrs
from opendbc.car.interfaces import CarControllerBase, CarStateBase
from opendbc.car.volkswagen.tiguan_acc import FactoryAcc, TiguanParser
from opendbc.car.volkswagen.values import (
  CAR, CarControllerParams, DBC, NetworkLocation, TransmissionType,
  VOLKSWAGEN_RX_OFFSET, VolkswagenFlags, VolkswagenSafetyFlags,
)

DISPLAY_TIMEOUT_MS = 500  # ACC_19
RADAR_ADDR = 0x757

PROFILE_SIGNATURES = {
  0x86: 8,
  0x9F: 8,
  0xFC: 64,
  0xFD: 8,
  0x102: 48,
  0x10B: 48,
  0x12B: 8,
  0x139: 32,
  0x13D: 32,
  0x14C: 32,
  0x366: 8,
  0x3BE: 8,
  0x3DB: 8,
  0x3DC: 8,
  0x520: 8,
  0x583: 8,
}
EXT_SIGNATURES = {
  0x14D: 32,  # ACC_18
  0x300: 48,  # ACC_19
  0x0DB: 48,  # AWV_03
}


def profile_supported(fingerprint, harness):
  """Return whether the manual Tiguan layout is compatible with a harness."""
  if harness not in (1, 2):
    return False
  pt = fingerprint.get(0, {})
  if any(pt.get(addr) != size for addr, size in PROFILE_SIGNATURES.items()):
    return False
  ext = fingerprint.get(2 if harness == 2 else 0, {})
  return all(ext.get(addr) == size for addr, size in EXT_SIGNATURES.items())


def configure(cp, fingerprint):
  """Set the conservative Tiguan profile before an explicit harness is applied."""
  cp.dashcamOnly = True
  cp.passive = True
  cp.safetyConfigs = [get_safety_config(structs.CarParams.SafetyModel.noOutput)]
  cp.pcmCruise = True
  cp.autoResumeSng = False
  cp.openpilotLongitudinalControl = cp.alphaLongitudinalAvailable = False
  cp.radarUnavailable = True
  cp.transmissionType = TransmissionType.direct
  cp.steerControlType = structs.CarParams.SteerControlType.curvature
  cp.steerAtStandstill = True
  cp.steerLimitTimer = 0.4
  cp.steerActuatorDelay = cp.longitudinalActuatorDelay = 0.3
  cp.radarDelay = 0.15
  cp.stopAccel = -0.55

  fp0, fp2 = fingerprint.get(0, {}), fingerprint.get(2, {})
  # Keep the passive auto-detection compatible with older fingerprints; the
  # explicit gateway profile additionally requires ACC_18 in EXT_SIGNATURES.
  gateway = all(fp2.get(addr) == 48 and addr not in fp0 for addr in (0x300, 0x0DB))
  cp.networkLocation = NetworkLocation.gateway if gateway else NetworkLocation.fwdCamera

  # ID.4 Gen 2 lateral baseline with feedforward curvature control.
  cp.lateralTuning.init("pid")
  cp.lateralTuning.pid.kpBP = [10., 40.]
  cp.lateralTuning.pid.kpV = [0., 1.45]
  cp.lateralTuning.pid.kiBP = [10., 40.]
  cp.lateralTuning.pid.kiV = [0., 0.12]
  cp.lateralTuning.pid.kf = 1.

  for addr, flag in ((0x24C, VolkswagenFlags.HAS_BSM), (0x3DC, VolkswagenFlags.ALT_GEAR), (0x30B, VolkswagenFlags.KOMBI_PRESENT)):
    if addr in fp0:
      cp.flags |= int(flag)
  return cp


def apply_manual_profile(cp, harness, alpha_long, radar=False):
  """Apply an explicit camera or gateway harness before constructing the interface.

  With radar, openpilot longitudinal also uses the vehicle that VW's ACC has selected (tiguan_radar).
  """
  if cp.carFingerprint != CAR.VOLKSWAGEN_TIGUAN_MK3:
    return False

  if harness == 2:
    cp.networkLocation = NetworkLocation.gateway
    cp.dashcamOnly = False
    cp.passive = False
    cp.radarUnavailable = not (radar and alpha_long)
    if not cp.radarUnavailable:
      cp.radarDelay = 0.  # already projected to the time it is published
    cp.alphaLongitudinalAvailable = True
    cp.openpilotLongitudinalControl = bool(alpha_long)
    cp.pcmCruise = not cp.openpilotLongitudinalControl
    cp.autoResumeSng = bool(alpha_long)
    safety_param = int(VolkswagenSafetyFlags.MEB_ALT_CRC)
    safety_param |= int(VolkswagenSafetyFlags.GATEWAY_HARNESS)
    if cp.openpilotLongitudinalControl:
      safety_param |= int(VolkswagenSafetyFlags.LONG_CONTROL)
    cp.safetyConfigs = [get_safety_config(structs.CarParams.SafetyModel.volkswagenMqbEvo, safety_param)]
    return True

  if harness == 1:
    cp.networkLocation = NetworkLocation.fwdCamera
    cp.dashcamOnly = True
    cp.passive = True
    cp.radarUnavailable = True
    cp.alphaLongitudinalAvailable = False
    cp.openpilotLongitudinalControl = False
    cp.pcmCruise = True
    cp.autoResumeSng = False
    cp.safetyConfigs = [get_safety_config(structs.CarParams.SafetyModel.noOutput)]
    return True

  return False


def car_answers(can_recv, can_send, attempts=20):
  """Does the car hear us? Asks its radar "are you there" every 0.1 s until it answers.

  openpilot replaces the messages of the car's own ACC. A car that cannot read ours switches ACC, Front Assist and
  start-stop off until the next ignition cycle. In the recorded drives the radar answered the first request at all 54
  starts without this fault, and never at the 6 with it.
  """
  request, answer = (RADAR_ADDR, None, 0), (RADAR_ADDR + VOLKSWAGEN_RX_OFFSET, None, 0)
  return any(get_ecu_addrs(can_recv, can_send, {request}, {answer}, timeout=0.1) for _ in range(attempts))


def stay_passive(cp):
  """Leave the car to its own ACC and Lane Assist. The rest of the profile stays, openpilot deletes the settings of
  features that a car does not have."""
  cp.dashcamOnly = True
  cp.passive = True
  cp.safetyConfigs = [get_safety_config(structs.CarParams.SafetyModel.noOutput)]
  cp.flags |= int(VolkswagenFlags.NO_ANSWER)


class PassiveController(CarControllerBase):
  def update(self, CC, CS, now_nanos):
    return structs.CarControl.Actuators(), []


class TiguanState(CarStateBase):
  def __init__(self, CP):
    super().__init__(CP)
    self.CCP = CarControllerParams(CP)
    self.gear = "Gateway_73" if CP.flags & VolkswagenFlags.ALT_GEAR else "Getriebe_11"
    self.gears = CANDefine(DBC[CP.carFingerprint][Bus.pt]).dv[self.gear]["GE_Fahrstufe"]
    self.factory = FactoryAcc()
    self.invalid_display_ns = 0
    self.curvature_meas = 0.
    self.hca_fault_latched = False
    self.lane_assist = (False, False)
    self.frame = 0

    self.acc_type = 0
    self.travel_assist_available = False
    self.esp_standstill = False
    self.esp_hold_confirmation = False
    self.hms_holding = False
    self.gateway_acc_fault = False
    self.stock_aeb = False
    self.stock_fcw = False
    self.ldw_stock_values = {}
    self.eps_stock_values = {}
    self.gra_stock_values = {}
    self.klr_stock_values = {}
    self.button_states = {button.event_type: False for button in self.CCP.BUTTONS}

  def create_button_events(self, pt_cp, buttons):
    button_events = []
    for button in buttons:
      state = pt_cp.vl[button.can_addr][button.can_msg] in button.values
      if self.button_states[button.event_type] != state:
        event = structs.CarState.ButtonEvent()
        event.type = button.event_type
        event.pressed = state
        button_events.append(event)
      self.button_states[button.event_type] = state
    return button_events

  def update_button_enable(self, button_events):
    if not self.CP.pcmCruise:
      for button in button_events:
        # Match Volkswagen's openpilot-long engagement: SET and RESUME engage
        # on release, as enforced independently by the Panda safety hook.
        if button.type in (structs.CarState.ButtonEvent.Type.setCruise,
                           structs.CarState.ButtonEvent.Type.resumeCruise) and not button.pressed:
          return True
    return False

  def update_low_speed_alert(self, v_ego):
    if (self.CP.minSteerSpeed - 1e-3) > CarControllerParams.DEFAULT_MIN_STEER_SPEED and v_ego < (self.CP.minSteerSpeed + 1.):
      self.low_speed_alert = True
    elif v_ego > (self.CP.minSteerSpeed + 2.):
      self.low_speed_alert = False
    return self.low_speed_alert

  @staticmethod
  def get_can_parsers(CP):
    dbc = DBC[CP.carFingerprint][Bus.pt]
    pt = [("Blinkmodi_02", 1), ("Motor_51", 50), ("Motor_54", 10), ("ESC_50", 50), ("ESC_51", 50),
          ("ESP_21", 50), ("VMM_02", 50), ("QFK_01", 100)]
    ext = [
      ("ACC_18", 50),
      ("ACC_19", 16),
      ("AWV_03", 1),
      # Optional factory displays. Ignore liveness so absence cannot invalidate
      # the control bus, while still parsing and forwarding their values.
      ("LDW_02", float("nan")),
      ("TA_01", float("nan")),
    ]
    gateway = CP.networkLocation == NetworkLocation.gateway
    return {
      Bus.pt: TiguanParser(dbc, pt if gateway else pt + ext, 0),
      Bus.cam: TiguanParser(dbc, ext if gateway else [], 2),
    }

  def update(self, can_parsers):
    pt, cam = can_parsers[Bus.pt], can_parsers[Bus.cam]
    gateway = self.CP.networkLocation == NetworkLocation.gateway
    ext = cam if gateway else pt
    v = pt.vl
    cs = structs.CarState()

    self.parse_wheel_speeds(cs, *(v["ESC_51"][k + "_Radgeschw"] for k in ("VL", "VR", "HL", "HR")))
    cs.standstill = cs.vEgoRaw == 0
    if self.CP.flags & VolkswagenFlags.KOMBI_PRESENT:
      cs.vEgoCluster = v["Kombi_01"]["KBI_angez_Geschw"] * CV.KPH_TO_MS

    def signed(msg, field, sign):
      return v[msg][field] * (-1 if v[msg][sign] else 1)

    cs.steeringAngleDeg = signed("LWI_01", "LWI_Lenkradwinkel", "LWI_VZ_Lenkradwinkel")
    cs.steeringRateDeg = signed("LWI_01", "LWI_Lenkradw_Geschw", "LWI_VZ_Lenkradw_Geschw")
    cs.steeringTorque = signed("LH_EPS_03", "EPS_Lenkmoment", "EPS_VZ_Lenkmoment")
    cs.steeringPressed = abs(cs.steeringTorque) > self.CCP.STEER_DRIVER_ALLOWANCE
    cs.yawRate = -signed("ESC_50", "Yaw_Rate", "Yaw_Rate_Sign") * CV.DEG_TO_RAD
    self.curvature_meas = -signed("QFK_01", "Curvature", "Curvature_VZ")

    # A rack FAULT can persist across engagements and be present on the first frame.
    # Check every accepted sample, even if a later frame in the batch reports READY.
    # The stock hard-fault event disables both axes and blocks re-entry despite driver torque.
    hca_states = self.CCP.hca_status_values
    if any(hca_states.get(s) == "FAULT" for s in pt.vl_all["QFK_01"]["LatCon_HCA_Status"]):
      self.hca_fault_latched = True
    cs.steerFaultPermanent = self.hca_fault_latched
    cs.steerFaultTemporary = not self.hca_fault_latched and hca_states.get(v["QFK_01"]["LatCon_HCA_Status"]) not in ("READY", "ACTIVE")

    gear_raw = v[self.gear]["GE_Fahrstufe"]
    cs.gearShifter = self.parse_gear_shifter(self.gears.get(gear_raw))
    if cs.gearShifter == structs.CarState.GearShifter.unknown and pt.ts_nanos.get(self.gear, {}).get("GE_Fahrstufe", 1) == 0:
      cs.gearShifter = structs.CarState.GearShifter.park

    cs.gasPressed = v["Motor_51"]["Accel_Pedal_Pressure"] > 0
    cs.brakePressed = bool(v["Motor_14"]["MO_Fahrer_bremst"])
    cs.parkingBrake = v["ESC_50"]["EPB_Status"] in (1, 4)
    cs.seatbeltUnlatched = v["Airbag_02"]["AB_Gurtschloss_FA"] != 3
    doors = v["ZV_02"] if v["Gateway_72"]["ZV_02_alt"] else v["Gateway_72"]
    cs.doorOpen = any(doors["ZV_" + k + "_offen"] for k in ("FT", "BT", "HFS", "HBFS", "HD"))
    cs.leftBlinker = bool(v["Blinkmodi_02"]["BM_links"])
    cs.rightBlinker = bool(v["Blinkmodi_02"]["BM_rechts"])
    cs.espActive = bool(v["ESP_21"]["ESP_Eingriff"])
    cs.espDisabled = bool(v["ESP_21"]["ESP_Tastung_passiv"])
    if self.CP.flags & VolkswagenFlags.HAS_BSM:
      bsm = v["MEB_Side_Assist_01"]
      cs.leftBlindspot = any(bsm["Blind_Spot_" + k + "_Driver"] for k in ("Info", "Warn"))
      cs.rightBlindspot = any(bsm["Blind_Spot_" + k + "_Passenger"] for k in ("Info", "Warn"))

    lamps = ext.vl["LDW_02"]
    ldw_fresh = ext.fresh("LDW_02", 1500)
    self.lane_assist = (bool(lamps["LDW_Status_LED_gruen"]), bool(lamps["LDW_Status_LED_gelb"])) if ldw_fresh else (False, False)
    self.ldw_stock_values = lamps if ldw_fresh else {}
    self.eps_stock_values = v["LH_EPS_03"]
    self.gra_stock_values = v["GRA_ACC_01"]
    self.klr_stock_values = {}
    self.acc_type = ext.vl["ACC_18"]["ACC_Typ"]
    self.travel_assist_available = bool(ext.vl["TA_01"]["Travel_Assist_Available"]) if ext.fresh("TA_01", 1500) else False

    if ext.fresh("AWV_03", 1500):
      self.stock_aeb = bool(ext.vl["AWV_03"]["AEB_Active"])
      self.stock_fcw = bool(ext.vl["AWV_03"]["FCW_Active"])
    cs.stockAeb = self.stock_aeb
    cs.stockFcw = self.stock_fcw

    self.esp_standstill = pt.fresh("ESC_50") and v["ESC_50"]["Motion_State"] == 3
    vmm_fresh = pt.fresh("VMM_02")
    self.esp_hold_confirmation = vmm_fresh and bool(v["VMM_02"]["ESP_Hold"])
    # As on MEB Gen 2, the hold manager reports its own state separately from ESP_Hold.
    self.hms_holding = vmm_fresh and v["VMM_02"]["HMS_Status"] == 1
    drive_mode = cs.gearShifter == structs.CarState.GearShifter.drive
    self.factory.update(pt, ext, cs, gateway=gateway, drive_mode=drive_mode)
    # openpilot longitudinal must not reconstruct an active ACC request from
    # TSK alone. Require a clean, fresh factory ACC_18 frame as well.
    missing_gateway_status = gateway and not self.CP.pcmCruise and not self.factory.complete
    self.gateway_acc_fault = gateway and (self.factory.gateway_fault or missing_gateway_status)
    if missing_gateway_status:
      cs.accFaulted = True
      cs.cruiseState.available = False
      cs.cruiseState.enabled = False

    if not self.CP.pcmCruise:
      cs.cruiseState.available = (not self.factory.fault and self.factory.complete and
                                  self.factory.radar in (2, 3, 4) and self.factory.tsk in (2, 3, 4, 5))
      cs.cruiseState.enabled = (cs.cruiseState.available and self.factory.radar in (3, 4) and
                                self.factory.tsk in (3, 4, 5))
    cs.carNotReady = self.factory.tsk == 5 or missing_gateway_status
    if not self.CP.pcmCruise:
      cs.cruiseState.standstill = False

    ns = ext.ts_nanos["ACC_19"]["Lead_Distance"]
    if not cs.cruiseState.available or not ext.can_valid or not ext.fresh("ACC_19", DISPLAY_TIMEOUT_MS):
      self.invalid_display_ns = ext.now
    display_valid = ns > self.invalid_display_ns
    acc = ext.vl["ACC_19"]
    if self.CP.pcmCruise:
      cs.cruiseState.nonAdaptive = display_valid and bool(acc["ACC_Limiter_Mode"])
      speed = acc["ACC_Wunschgeschw_02"] * CV.KPH_TO_MS
      cs.cruiseState.speed = speed if display_valid and speed <= 90 else 0.
    else:
      cs.cruiseState.nonAdaptive = bool(v["Motor_51"]["TSK_Limiter_ausgewaehlt"])
      cs.cruiseState.speed = 0.

    cs.buttonEvents = self.create_button_events(pt, self.CCP.BUTTONS)
    cs.lowSpeedAlert = self.update_low_speed_alert(cs.vEgo)

    self.frame += 1
    return cs


def passive_profile(vin, firmware, fingerprint, harness):
  """Backward-compatible wrapper for manual layout validation.

  VIN and radar firmware are deliberately not identity gates. Explicit
  platform/harness selection is the supported manual workflow.
  """
  return profile_supported(fingerprint, harness)
