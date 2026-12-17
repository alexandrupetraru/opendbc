"""MQB Evo Gen 2 receive path. Based on alexandrupetraru/opendbc 9c709c1c (MIT).
Identification does not grant actuation. The factory controller remains in charge.
"""
from opendbc.can import CANDefine
from opendbc.car import Bus, get_safety_config, structs
from opendbc.car.common.conversions import Conversions as CV
from opendbc.car.interfaces import CarControllerBase, CarStateBase
from opendbc.car.volkswagen.tiguan_acc import FactoryAcc, TiguanParser
from opendbc.car.volkswagen.values import DBC, NetworkLocation, TransmissionType, VolkswagenFlags
from opendbc.car.volkswagen.lead_observer import AccLeadTracker, ACC_LEAD_STALE_S


def configure(cp, fingerprint):
  cp.dashcamOnly = True
  cp.passive = True
  cp.safetyConfigs = [get_safety_config(structs.CarParams.SafetyModel.noOutput)]
  cp.pcmCruise = True
  cp.autoResumeSng = False
  cp.openpilotLongitudinalControl = cp.alphaLongitudinalAvailable = False
  cp.radarUnavailable = True  # ACC_19 is a single cluster range, never a native track list
  cp.transmissionType = TransmissionType.direct
  cp.steerControlType = structs.CarParams.SteerControlType.curvature
  cp.steerActuatorDelay = cp.longitudinalActuatorDelay = 0.3
  # Observed gateway captures put both ACC_19 and AWV_03 exclusively on bus 2.
  gateway = all(fingerprint[2].get(address) == 48 and address not in fingerprint[0] for address in (0x300, 0xdb))
  cp.networkLocation = NetworkLocation.gateway if gateway else NetworkLocation.fwdCamera
  # Feedforward-only curvature for offline replay. Base PID defaults are empty.
  cp.lateralTuning.init("pid")
  cp.lateralTuning.pid.kpBP = cp.lateralTuning.pid.kiBP = [0.]
  cp.lateralTuning.pid.kpV = cp.lateralTuning.pid.kiV = [0.]
  cp.lateralTuning.pid.kf = 1.
  for addr, flag in ((0x24c, VolkswagenFlags.HAS_BSM), (0x3dc, VolkswagenFlags.ALT_GEAR), (0x30b, VolkswagenFlags.KOMBI_PRESENT)):
    if addr in fingerprint[0]:
      cp.flags |= int(flag)
  return cp


class PassiveController(CarControllerBase):
  def update(self, CC, CS, now_nanos):
    return structs.CarControl.Actuators(), []


class TiguanState(CarStateBase):
  def __init__(self, CP):
    super().__init__(CP)
    self.gear = 'Gateway_73' if CP.flags & VolkswagenFlags.ALT_GEAR else 'Getriebe_11'
    self.gears = CANDefine(DBC[CP.carFingerprint][Bus.pt]).dv[self.gear]['GE_Fahrstufe']
    self.factory = FactoryAcc()
    self.tracker = AccLeadTracker()
    self.last_ns = 0
    self.invalid_display_ns = 0
    self.observation = None
    self.curvature_meas = 0.
    self.lane_assist = (False, False)
    self.buttons = {}

  @staticmethod
  def get_can_parsers(CP):
    dbc = DBC[CP.carFingerprint][Bus.pt]
    pt = [('Blinkmodi_02', 1), ('Motor_51', 50), ('ESC_50', 50), ('ESC_51', 50), ('ESP_21', 50), ('VMM_02', 50)]
    ext = [('ACC_18', 50), ('ACC_19', 16), ('AWV_03', 1)]
    gateway = CP.networkLocation == NetworkLocation.gateway
    return {Bus.pt: TiguanParser(dbc, pt if gateway else pt + ext, 0), Bus.cam: TiguanParser(dbc, ext if gateway else [], 2)}

  def update(self, can_parsers):
    pt, cam = can_parsers[Bus.pt], can_parsers[Bus.cam]
    ext = cam if self.CP.networkLocation == NetworkLocation.gateway else pt
    v = pt.vl
    cs = structs.CarState()
    self.parse_wheel_speeds(cs, *(v['ESC_51'][k + '_Radgeschw'] for k in ('VL', 'VR', 'HL', 'HR')))
    cs.standstill = cs.vEgoRaw == 0
    if self.CP.flags & VolkswagenFlags.KOMBI_PRESENT:
      cs.vEgoCluster = v['Kombi_01']['KBI_angez_Geschw'] * CV.KPH_TO_MS

    def signed(msg, field, sign):
      return v[msg][field] * (-1 if v[msg][sign] else 1)

    cs.steeringAngleDeg = signed('LWI_01', 'LWI_Lenkradwinkel', 'LWI_VZ_Lenkradwinkel')
    cs.steeringRateDeg = signed('LWI_01', 'LWI_Lenkradw_Geschw', 'LWI_VZ_Lenkradw_Geschw')
    cs.steeringTorque = signed('LH_EPS_03', 'EPS_Lenkmoment', 'EPS_VZ_Lenkmoment')
    cs.steeringPressed = abs(cs.steeringTorque) > 60
    cs.yawRate = -signed('ESC_50', 'Yaw_Rate', 'Yaw_Rate_Sign') * CV.DEG_TO_RAD
    self.curvature_meas = -signed('QFK_01', 'Curvature', 'Curvature_VZ')
    status = v['QFK_01']['LatCon_HCA_Status']
    cs.steerFaultPermanent = status in (3, 6)
    cs.steerFaultTemporary = status not in (2, 4) and not cs.steerFaultPermanent
    cs.gearShifter = self.parse_gear_shifter(self.gears.get(v[self.gear]['GE_Fahrstufe']))
    cs.gasPressed = v['Motor_51']['Accel_Pedal_Pressure'] > 0
    cs.brakePressed = bool(v['Motor_14']['MO_Fahrer_bremst'])
    cs.parkingBrake = v['ESC_50']['EPB_Status'] in (1, 4)
    cs.seatbeltUnlatched = v['Airbag_02']['AB_Gurtschloss_FA'] != 3
    doors = v['ZV_02'] if v['Gateway_72']['ZV_02_alt'] else v['Gateway_72']
    cs.doorOpen = any(doors['ZV_' + k + '_offen'] for k in ('FT', 'BT', 'HFS', 'HBFS', 'HD'))
    cs.leftBlinker = bool(v['Blinkmodi_02']['BM_links'])
    cs.rightBlinker = bool(v['Blinkmodi_02']['BM_rechts'])
    if self.CP.flags & VolkswagenFlags.HAS_BSM:
      bsm = v['MEB_Side_Assist_01']
      cs.leftBlindspot = any(bsm['Blind_Spot_' + k + '_Driver'] for k in ('Info', 'Warn'))
      cs.rightBlindspot = any(bsm['Blind_Spot_' + k + '_Passenger'] for k in ('Info', 'Warn'))
    lamps = cam.vl['LDW_02']
    self.lane_assist = bool(lamps['LDW_Status_LED_gruen']), bool(lamps['LDW_Status_LED_gelb'])
    cs.stockAeb = bool(ext.vl['AWV_03']['AEB_Active'])
    cs.stockFcw = bool(ext.vl['AWV_03']['FCW_Active'])
    self.factory.update(pt, ext, cs)
    ns = ext.ts_nanos['ACC_19']['Lead_Distance']
    if not cs.cruiseState.available or not ext.can_valid or not ext.fresh('ACC_19', int(ACC_LEAD_STALE_S * 1000)):
      self.invalid_display_ns = ext.now
    display_valid = ns > self.invalid_display_ns
    acc = ext.vl['ACC_19']
    cs.cruiseState.nonAdaptive = display_valid and bool(acc['ACC_Limiter_Mode'])
    speed = acc['ACC_Wunschgeschw_02'] * CV.KPH_TO_MS
    cs.cruiseState.speed = speed if display_valid and speed <= 90 else 0.
    events = []
    for key, name in [('Setzen', 'setCruise'), ('Wiederaufnahme', 'resumeCruise'), ('Hoch', 'accelCruise'), ('Runter', 'decelCruise')]:
      pressed = bool(v['GRA_ACC_01']['GRA_Tip_' + key])
      if pressed != self.buttons.get(key, False):
        events.append(structs.CarState.ButtonEvent(type=name, pressed=pressed))
      self.buttons[key] = pressed
    cs.buttonEvents = events
    if not display_valid or ns < self.last_ns:
      self.observation = None
      self.tracker.reset()
    elif ns != self.last_ns:
      self.observation = self.tracker.update(ns * 1e-9, acc['Lead_Distance'])
    self.last_ns = ns
    return cs


def passive_profile(vin, firmware, fingerprint, harness):
  """Manual receive profile for an owner-selected harness with unavailable VIN.
  Signal lengths identify a compatible layout only. They cannot establish vehicle identity.
  """
  from opendbc.car.vin import VIN_UNKNOWN
  from opendbc.car.volkswagen.values import is_shared_radar
  if harness not in (1, 2) or vin != VIN_UNKNOWN or len(firmware) != 1:
    return False
  fw = firmware[0]
  if fw.address != 0x757 or fw.ecu != structs.CarParams.Ecu.fwdRadar or fw.brand != "volkswagen" or not is_shared_radar(fw.fwVersion):
    return False
  signatures = {0x86: 8, 0x9f: 8, 0xfc: 64, 0xfd: 8, 0x102: 48, 0x10b: 48, 0x12b: 8, 0x13d: 32, 0x3dc: 8, 0x520: 8}
  ext = fingerprint[2 if harness == 2 else 0]
  return all(fingerprint[0].get(a) == n for a, n in signatures.items()) and ext.get(0x300) == ext.get(0xdb) == 48
