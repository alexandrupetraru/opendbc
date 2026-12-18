from collections import deque

from opendbc.can import CANParser
from opendbc.car import Bus, structs
from opendbc.car.carlog import carlog
from opendbc.car.interfaces import CarStateBase
from opendbc.car.common.conversions import Conversions as CV
from opendbc.car.volkswagen.values import CAR, DBC, CanBus, NetworkLocation, TransmissionType, GearShifter, \
                                                      CarControllerParams, VolkswagenFlags, RADAR_DISABLE_STATE, RADAR_ACC_LEAD_STATE
from opendbc.car.volkswagen.speed_limit_manager import SpeedLimitManager
from opendbc.sunnypilot.car.volkswagen.mads import MadsCarState

ButtonType = structs.CarState.ButtonEvent.Type
# Buttons openpilot itself asserts in GRA_ACC_01 for Intelligent Cruise Button Management
OWN_BUTTON_TYPES = (ButtonType.setCruise, ButtonType.resumeCruise)
# ICBM's SCC-L fast steps also assert the rocker: its echo must not read as a driver +/- either
OWN_COARSE_BUTTON_TYPES = (ButtonType.accelCruise, ButtonType.decelCruise)
SPEED_LIMIT_LOG_FRAMES = 1000  # 10 s at 100 Hz: a speed limit / route ahead failure is logged at most this often


class CarState(CarStateBase, MadsCarState):
  def __init__(self, CP, CP_SP, CP_IC):
    super().__init__(CP, CP_SP, CP_IC)
    MadsCarState.__init__(self, CP, CP_SP)
    self.frame = 0
    self.eps_init_complete = False
    self.cruise_recovery_timer = 0
    self.gateway_acc_fault = False
    self.gateway_acc_latched = False
    self.CCP = CarControllerParams(CP)
    self.button_states = {button.event_type: False for button in self.CCP.BUTTONS}
    self.esp_hold_confirmation = False
    self.esp_standstill = False
    self.upscale_lead_car_signal = False
    self.eps_stock_values = False
    self.curvature = 0.
    self.enable_predicative_speed_limit = False
    self.enable_pred_react_to_speed_limits = False
    self.enable_pred_react_to_curves = False
    self.speed_limit_mgr = SpeedLimitManager(CP, speed_limit_max_kph=120, predicative=False, predicative_speed_limit=False, predicative_curve=False,
                                             lookahead=bool(CP.flags & VolkswagenFlags.STOCK_PSD_PRESENT))
    self.speed_limit_predicative_type = 0
    self.speed_limit_failures = 0  # frames the speed limits / route ahead raised (_update_speed_limits)
    self.force_rhd_for_bsm = False
    self.acc_type = 0
    self.hca_status_last = None
    self.hca_status_fluct_counter = 0
    self.hca_status_fluctuation_frames = deque()
    self.hca_inactive_since = None        # frame at which the HCA status last left ACTIVE
    self.hca_last_excursion_end = None    # frame at which it last returned to ACTIVE
    self.travel_assist_available = False
    # Frames left during which GRA_ACC_01 set/resume bits are treated as our own transmitted frame
    # echoing back through the parser (camera-integrated cars share the bus), not as driver input.
    self.own_button_frames_left = 0
    self.own_coarse_frames_left = 0

  def update_button_enable(self, buttonEvents: list[structs.CarState.ButtonEvent]):
    if not self.CP.pcmCruise:
      for b in buttonEvents:
        # Enable OP long on falling edge of enable buttons
        if b.type in (ButtonType.setCruise, ButtonType.resumeCruise) and not b.pressed:
          return True
    return False

  def create_button_events(self, pt_cp, buttons):
    button_events = []

    # ICBM transmits GRA_ACC_01 with GRA_Tip_Setzen / GRA_Tip_Wiederaufnahme asserted. On NetworkLocation.fwdCamera
    # that frame is read straight back on the bus we parse, so for a few frames after each transmission ignore
    # those two buttons entirely (state is not updated, so no fabricated press/release edges are produced).
    # Every other button, including cancel, is processed normally.
    own_buttons = OWN_BUTTON_TYPES if self.own_button_frames_left > 0 else ()
    if self.own_coarse_frames_left > 0:
      own_buttons = own_buttons + OWN_COARSE_BUTTON_TYPES
      self.own_coarse_frames_left -= 1
    if self.own_button_frames_left > 0:
      self.own_button_frames_left -= 1

    for button in buttons:
      if button.event_type in own_buttons:
        continue
      state = pt_cp.vl[button.can_addr][button.can_msg] in button.values
      if self.button_states[button.event_type] != state:
        event = structs.CarState.ButtonEvent()
        event.type = button.event_type
        event.pressed = state
        button_events.append(event)
      self.button_states[button.event_type] = state

    return button_events

  def _update_speed_limits(self, ret, ret_ic, ret_sp, psd_04, psd_05, psd_06, vze_04, raining, diagnose_01) -> None:
    """The car's speed limits and map (PSD) for sunnypilot. Never takes the car interface down with it: a failure
    leaves no speed limit and no route ahead (logged at most every SPEED_LIMIT_LOG_S), the next frame tries again."""
    try:
      self.speed_limit_mgr.enable_predicative_speed_limit(self.enable_predicative_speed_limit, self.enable_pred_react_to_speed_limits,
                                                          self.enable_pred_react_to_curves)
      self.speed_limit_mgr.update(ret.vEgo, psd_04, psd_05, psd_06, vze_04, raining, diagnose_01)
      cruise_limit = float(self.speed_limit_mgr.get_speed_limit())
      limit_pred = float(self.speed_limit_mgr.get_speed_limit_predicative())
      limit_pred_type = int(self.speed_limit_mgr.get_speed_limit_predicative_type())
      ahead, ahead_dist = self.speed_limit_mgr.get_speed_limit_ahead()
      route = None
      if self.CP.flags & VolkswagenFlags.MQB_EVO_GEN2:  # the car's map for SCC-L's bends and town stops
        valid, dists, curvs, street = self.speed_limit_mgr.get_route_ahead()
        route = (bool(valid), [float(d) for d in dists], [float(k) for k in curvs], int(street))
    except Exception:
      self.speed_limit_failures += 1
      if self.speed_limit_failures == 1 or self.speed_limit_failures % SPEED_LIMIT_LOG_FRAMES == 0:
        carlog.exception(f"volkswagen: speed limit / route ahead failed ({self.speed_limit_failures} frames)")
      cruise_limit, limit_pred, limit_pred_type, ahead, ahead_dist, route = 0., 0., 0, 0., 0., None
    ret_ic.cruiseSpeedLimit = cruise_limit
    ret_ic.cruiseSpeedLimitPredicative = limit_pred
    ret_ic.cruiseSpeedLimitPredicativeType = limit_pred_type
    self.speed_limit_predicative_type = limit_pred_type
    ret_sp.speedLimit = cruise_limit
    ret_sp.speedLimitAhead, ret_sp.speedLimitAheadDistance = float(ahead), float(ahead_dist)
    if route is not None:
      ret_sp.routeAheadValid, ret_sp.routeCurvatureDist, ret_sp.routeCurvature, ret_sp.streetType = route

  def update(self, can_parsers) -> tuple[structs.CarState, structs.CarStateSP, structs.CarStateIC]:
    pt_cp = can_parsers[Bus.pt]
    cam_cp = can_parsers[Bus.cam]
    ext_cp = pt_cp if self.CP.networkLocation == NetworkLocation.fwdCamera else cam_cp
    alt_cp = can_parsers[Bus.alt]

    if self.CP.flags & VolkswagenFlags.PQ:
      return self.update_pq(pt_cp, cam_cp, alt_cp, ext_cp)
    elif self.CP.flags & (VolkswagenFlags.MEB | VolkswagenFlags.MQB_EVO):
      return self.update_meb(pt_cp, cam_cp, alt_cp, ext_cp)
    elif self.CP.flags & VolkswagenFlags.MLB:
      return self.update_mlb(pt_cp, cam_cp, ext_cp, alt_cp)
    else:
      return self.update_mqb(pt_cp, cam_cp, ext_cp)

  def update_mqb(self, pt_cp, cam_cp, ext_cp) -> structs.CarState:
    ret = structs.CarState()
    ret_sp = structs.CarStateSP()
    ret_ic = structs.CarStateIC()

    if self.CP.transmissionType == TransmissionType.direct:
      ret.gearShifter = self.parse_gear_shifter(self.CCP.shifter_values.get(pt_cp.vl["Motor_EV_01"]["MO_Waehlpos"], None))
    elif self.CP.transmissionType == TransmissionType.manual:
      if bool(pt_cp.vl["Gateway_72"]["BCM1_Rueckfahrlicht_Schalter"]):
        ret.gearShifter = GearShifter.reverse
      else:
        ret.gearShifter = GearShifter.drive
    else:
      ret.gearShifter = self.parse_gear_shifter(self.CCP.shifter_values.get(pt_cp.vl["Gateway_73"]["GE_Fahrstufe"], None))

    if self.CP.flags & VolkswagenFlags.KOMBI_PRESENT:
      self.upscale_lead_car_signal = bool(pt_cp.vl["Kombi_03"]["KBI_Variante"])  # Analog vs digital instrument cluster

    self.parse_wheel_speeds(ret,
      pt_cp.vl["ESP_19"]["ESP_VL_Radgeschw_02"],
      pt_cp.vl["ESP_19"]["ESP_VR_Radgeschw_02"],
      pt_cp.vl["ESP_19"]["ESP_HL_Radgeschw_02"],
      pt_cp.vl["ESP_19"]["ESP_HR_Radgeschw_02"],
    )

    if self.CP.flags & VolkswagenFlags.STOCK_HCA_PRESENT:
      ret.carFaultedNonCritical = bool(cam_cp.vl["HCA_01"]["EA_Ruckfreigabe"]) or cam_cp.vl["HCA_01"]["EA_ACC_Sollstatus"] > 0  # EA

    brake_pedal_pressed = bool(pt_cp.vl["Motor_14"]["MO_Fahrer_bremst"])
    brake_pressure_detected = bool(pt_cp.vl["ESP_05"]["ESP_Fahrer_bremst"])
    ret.brakePressed = brake_pedal_pressed or brake_pressure_detected
    ret.parkingBrake = bool(pt_cp.vl["Kombi_01"]["KBI_Handbremse"])  # FIXME: need to include an EPB check as well

    ret.doorOpen = any([pt_cp.vl["Gateway_72"]["ZV_FT_offen"],
                        pt_cp.vl["Gateway_72"]["ZV_BT_offen"],
                        pt_cp.vl["Gateway_72"]["ZV_HFS_offen"],
                        pt_cp.vl["Gateway_72"]["ZV_HBFS_offen"],
                        pt_cp.vl["Gateway_72"]["ZV_HD_offen"]])

    if self.CP.flags & VolkswagenFlags.HAS_BSM:
      # Infostufe: BSM LED on, Warnung: BSM LED flashing
      ret.leftBlindspot = bool(ext_cp.vl["SWA_01"]["SWA_Infostufe_SWA_li"]) or bool(ext_cp.vl["SWA_01"]["SWA_Warnung_SWA_li"])
      ret.rightBlindspot = bool(ext_cp.vl["SWA_01"]["SWA_Infostufe_SWA_re"]) or bool(ext_cp.vl["SWA_01"]["SWA_Warnung_SWA_re"])

    ret.stockFcw = bool(ext_cp.vl["ACC_10"]["AWV2_Freigabe"])
    ret.stockAeb = bool(ext_cp.vl["ACC_10"]["ANB_Teilbremsung_Freigabe"]) or bool(ext_cp.vl["ACC_10"]["ANB_Zielbremsung_Freigabe"])

    self.acc_type = ext_cp.vl["ACC_06"]["ACC_Typ"]
    self.esp_hold_confirmation = bool(pt_cp.vl["ESP_21"]["ESP_Haltebestaetigung"])
    acc_limiter_mode = ext_cp.vl["ACC_02"]["ACC_Gesetzte_Zeitluecke"] == 0
    speed_limiter_mode = bool(pt_cp.vl["TSK_06"]["TSK_Limiter_ausgewaehlt"])

    ret.cruiseState.available = pt_cp.vl["TSK_06"]["TSK_Status"] in (2, 3, 4, 5)
    ret.cruiseState.enabled = pt_cp.vl["TSK_06"]["TSK_Status"] in (3, 4, 5)
    ret.cruiseState.speed = ext_cp.vl["ACC_02"]["ACC_Wunschgeschw_02"] * CV.KPH_TO_MS if self.CP.pcmCruise else 0
    ret.accFaulted = pt_cp.vl["TSK_06"]["TSK_Status"] in (6, 7)

    ret.leftBlinker = bool(pt_cp.vl["Blinkmodi_02"]["Comfort_Signal_Left"])
    ret.rightBlinker = bool(pt_cp.vl["Blinkmodi_02"]["Comfort_Signal_Right"])

    # Shared logic
    ret.vEgoCluster = pt_cp.vl["Kombi_01"]["KBI_angez_Geschw"] * CV.KPH_TO_MS

    self.parse_mlb_mqb_steering_state(ret, ret_ic, pt_cp)

    ret.gasPressed = pt_cp.vl["Motor_20"]["MO_Fahrpedalrohwert_01"] > 0
    ret.espActive = bool(pt_cp.vl["ESP_21"]["ESP_Eingriff"])
    ret.espDisabled = pt_cp.vl["ESP_21"]["ESP_Tastung_passiv"] != 0
    ret.seatbeltUnlatched = pt_cp.vl["Airbag_02"]["AB_Gurtschloss_FA"] != 3

    ret.standstill = ret.vEgoRaw == 0
    ret.cruiseState.standstill = self.CP.pcmCruise and self.esp_hold_confirmation
    ret.cruiseState.nonAdaptive = acc_limiter_mode or speed_limiter_mode
    if ret.cruiseState.speed > 90:
      ret.cruiseState.speed = 0

    self.eps_stock_values = pt_cp.vl["LH_EPS_03"]
    self.ldw_stock_values = cam_cp.vl["LDW_02"] if self.CP.networkLocation == NetworkLocation.fwdCamera else {}
    self.gra_stock_values = pt_cp.vl["GRA_ACC_01"]

    ret.buttonEvents = self.create_button_events(pt_cp, self.CCP.BUTTONS)

    ret.lowSpeedAlert = self.update_low_speed_alert(ret.vEgo)

    self.frame += 1
    return ret, ret_sp, ret_ic

  def update_pq(self, pt_cp, cam_cp, alt_cp, ext_cp) -> tuple[structs.CarState, structs.CarStateSP, structs.CarStateIC]:
    ret = structs.CarState()
    ret_sp = structs.CarStateSP()
    ret_ic = structs.CarStateIC()

    # vEgo obtained from Bremse_1 vehicle speed rather than Bremse_3 wheel speeds because Bremse_3 isn't present on NSF
    ret.vEgoRaw = pt_cp.vl["Bremse_1"]["BR1_Rad_kmh"] * CV.KPH_TO_MS
    ret.vEgo, ret.aEgo = self.update_speed_kf(ret.vEgoRaw)
    ret.standstill = ret.vEgoRaw == 0

    # Update EPS position and state info. For signed values, VW sends the sign in a separate signal.
    #ret.steeringAngleOffsetDeg = alt_cp.vl["Lenkhilfe_1"]["Lenkwinkel_Offset"] # no VZ known, only suited for my car right now!!!!!!!!!!!!
    #steeringAngleDeg = pt_cp.vl["Lenkhilfe_3"]["LH3_BLW"] * (1, -1)[int(pt_cp.vl["Lenkhilfe_3"]["LH3_BLWSign"])]
    #ret.steeringAngleDeg = steeringAngleDeg - ret.steeringAngleOffsetDeg
    ret.steeringAngleDeg = pt_cp.vl["Lenkhilfe_3"]["LH3_BLW"] * (1, -1)[int(pt_cp.vl["Lenkhilfe_3"]["LH3_BLWSign"])]
    ret.steeringRateDeg = pt_cp.vl["Lenkwinkel_1"]["LW1_Lenk_Gesch"] * (1, -1)[int(pt_cp.vl["Lenkwinkel_1"]["LW1_Gesch_Sign"])]
    ret.steeringTorque = pt_cp.vl["Lenkhilfe_3"]["LH3_LM"] * (1, -1)[int(pt_cp.vl["Lenkhilfe_3"]["LH3_LMSign"])]
    ret.steeringPressed = abs(ret.steeringTorque) > self.CCP.STEER_DRIVER_ALLOWANCE
    hca_status = self.CCP.hca_status_values.get(pt_cp.vl["Lenkhilfe_2"]["LH2_Sta_HCA"])
    ret.steerFaultTemporary, ret.steerFaultPermanent, ret_ic.steerFaultWarning = self.update_hca_state(hca_status)

    # Update gas, brakes, and gearshift.
    ret.gasPressed = pt_cp.vl["Motor_3"]["MO3_Pedalwert"] > 0
    ret.brakePressed = bool(pt_cp.vl["Motor_2"]["MO2_BLS"])
    ret.parkingBrake = bool(pt_cp.vl["Kombi_1"]["Bremsinfo"])

    # Update gear and/or clutch position data.
    if self.CP.transmissionType == TransmissionType.automatic:
      ret.gearShifter = self.parse_gear_shifter(self.CCP.shifter_values.get(pt_cp.vl["Getriebe_1"]["GE1_Wahl_Pos"], None))
    elif self.CP.transmissionType == TransmissionType.manual:
      reverse_light = bool(pt_cp.vl["Gate_Komf_1"]["GK1_Rueckfahr"])
      if reverse_light:
        ret.gearShifter = GearShifter.reverse
      else:
        ret.gearShifter = GearShifter.drive

    # Update door and trunk/hatch lid open status.
    ret.doorOpen = any([pt_cp.vl["Gate_Komf_1"]["GK1_Fa_Tuerkont"],
                        pt_cp.vl["Gate_Komf_1"]["BSK_BT_geoeffnet"],
                        pt_cp.vl["Gate_Komf_1"]["BSK_HL_geoeffnet"],
                        pt_cp.vl["Gate_Komf_1"]["BSK_HR_geoeffnet"],
                        pt_cp.vl["Gate_Komf_1"]["BSK_HD_Hauptraste"]])

    # Update seatbelt fastened status.
    ret.seatbeltUnlatched = not bool(pt_cp.vl["Airbag_1"]["Gurtschalter_Fahrer"])

    # Consume blind-spot monitoring info/warning LED states, if available.
    # Infostufe: BSM LED on, Warnung: BSM LED flashing
    if self.CP.flags & VolkswagenFlags.HAS_BSM:
      ret.leftBlindspot = bool(ext_cp.vl["SWA_1"]["SWA_Infostufe_SWA_li"]) or bool(ext_cp.vl["SWA_1"]["SWA_Warnung_SWA_li"])
      ret.rightBlindspot = bool(ext_cp.vl["SWA_1"]["SWA_Infostufe_SWA_re"]) or bool(ext_cp.vl["SWA_1"]["SWA_Warnung_SWA_re"])

    # Consume factory LDW data relevant for factory SWA (Lane Change Assist)
    # and capture it for forwarding to the blind spot radar controller
    self.ldw_stock_values = cam_cp.vl["LDW_Status"] if self.CP.networkLocation == NetworkLocation.fwdCamera else {}

    # Stock FCW is considered active if the release bit for brake-jerk warning
    # is set. Stock AEB considered active if the partial braking or target
    # braking release bits are set.
    # Refer to VW Self Study Program 890253: Volkswagen Driver Assistance
    # Systems, chapters on Front Assist with Braking and City Emergency
    # Braking for the 2016 Passat NMS
    # TODO: deferred until we can collect data on pre-MY2016 behavior, AWV message may be shorter with fewer signals
    ret.stockFcw = False
    ret.stockAeb = False

    # Update ACC radar status.
    self.acc_type = ext_cp.vl["ACC_System"]["ACS_Typ_ACC"]
    ret.cruiseState.available = bool(pt_cp.vl["Motor_5"]["MO5_GRA_Hauptsch"])
    ret.cruiseState.enabled = pt_cp.vl["Motor_2"]["MO2_Sta_GRA"] in (1, 2)
    if self.CP.pcmCruise:
      ret.accFaulted = alt_cp.vl["ACC_GRA_Anzeige"]["ACA_StaACC"] in (6, 7)
    else:
      ret.accFaulted = pt_cp.vl["Motor_2"]["MO2_Sta_GRA"] == 3

    # Update ACC setpoint. When the setpoint reads as 255, the driver has not
    # yet established an ACC setpoint, so treat it as zero.
    ret.cruiseState.speed = alt_cp.vl["ACC_GRA_Anzeige"]["ACA_V_Wunsch"] * CV.KPH_TO_MS
    if ret.cruiseState.speed > 70:  # 255 kph in m/s == no current setpoint
      ret.cruiseState.speed = 0

    # Update button states for turn signals and ACC controls, capture all ACC button state/config for passthrough
    ret.leftBlinker, ret.rightBlinker = self.update_blinker_from_stalk(300, pt_cp.vl["Gate_Komf_1"]["GK1_Blinker_li"],
                                                                            pt_cp.vl["Gate_Komf_1"]["GK1_Blinker_re"])
    ret.buttonEvents = self.create_button_events(pt_cp, self.CCP.BUTTONS)
    self.gra_stock_values = pt_cp.vl["GRA_Neu"]

    # Additional safety checks performed in CarInterface.
    ret.espDisabled = bool(pt_cp.vl["Bremse_1"]["BR1_ESPASR_passive"])

    ret.lowSpeedAlert = self.update_low_speed_alert(ret.vEgo)

    self.frame += 1
    return ret, ret_sp, ret_ic

  def update_meb(self, pt_cp, cam_cp, alt_cp, ext_cp) -> tuple[structs.CarState, structs.CarStateSP, structs.CarStateIC]:
    ret = structs.CarState()
    ret_sp = structs.CarStateSP()
    ret_ic = structs.CarStateIC()
    
    # Update vehicle speed and acceleration from ABS wheel speeds.
    self.parse_wheel_speeds(ret,
      pt_cp.vl["ESC_51"]["VL_Radgeschw"],
      pt_cp.vl["ESC_51"]["VR_Radgeschw"],
      pt_cp.vl["ESC_51"]["HL_Radgeschw"],
      pt_cp.vl["ESC_51"]["HR_Radgeschw"],
    )

    # only MQB Evo's DBCs carry Kombi_01: an MEB car whose fingerprint shows 0x30B would otherwise fail every frame
    if self.CP.flags & VolkswagenFlags.KOMBI_PRESENT and "Kombi_01" in pt_cp.dbc.name_to_msg:
      ret.vEgoCluster = pt_cp.vl["Kombi_01"]["KBI_angez_Geschw"] * CV.KPH_TO_MS
    ret.standstill = ret.vEgoRaw == 0

    # Update EPS position and state info. For signed values, VW sends the sign in a separate signal.
    # LWI_01, MEP_EPS_01 steering angle differs from real steering angle (dynamic steering)
    ret.steeringAngleDeg = pt_cp.vl["LWI_01"]["LWI_Lenkradwinkel"] * (1, -1)[int(pt_cp.vl["LWI_01"]["LWI_VZ_Lenkradwinkel"])]
    if self.CP.flags & VolkswagenFlags.FORD_CAR:
      ret.steeringAngleDeg *= 1.1862 # ["LWI_01"]["LWI_Lenkradwinkel"] observed with factor 0.1 instead of 0.0843
    ret.steeringRateDeg  = pt_cp.vl["LWI_01"]["LWI_Lenkradw_Geschw"] * (1, -1)[int(pt_cp.vl["LWI_01"]["LWI_VZ_Lenkradw_Geschw"])]
    ret.steeringTorque   = pt_cp.vl["LH_EPS_03"]["EPS_Lenkmoment"] * (1, -1)[int(pt_cp.vl["LH_EPS_03"]["EPS_VZ_Lenkmoment"])]
    ret.steeringPressed  = abs(ret.steeringTorque) > self.CCP.STEER_DRIVER_ALLOWANCE
    ret_ic.steeringSlightlyPressed = abs(ret.steeringTorque) > self.CCP.STEER_DRIVER_SLIGHT_PRESS
    ret_ic.steeringCurvature = -pt_cp.vl["QFK_01"]["Curvature"] * (1, -1)[int(pt_cp.vl["QFK_01"]["Curvature_VZ"])]
    
    ret.yawRate = -pt_cp.vl["ESC_50"]["Yaw_Rate"] * (1, -1)[int(pt_cp.vl["ESC_50"]["Yaw_Rate_Sign"])] * CV.DEG_TO_RAD
    
    # Update gear and/or clutch position data.
    gear_msg = "Gateway_73" if self.CP.flags & VolkswagenFlags.ALT_GEAR else "Getriebe_11"
    ret.gearShifter = self.parse_gear_shifter(self.CCP.shifter_values.get(pt_cp.vl[gear_msg]["GE_Fahrstufe"], None)) # (Gateway_73: candidate for all plattforms MEB and MQB evo)
    if self.CP.flags & VolkswagenFlags.MQB_EVO_GEN2 and ret.gearShifter == GearShifter.unknown and \
       getattr(pt_cp, "ts_nanos", {}).get(gear_msg, {}).get("GE_Fahrstufe", 1) == 0:
      # Before the gear message's first frame the parser holds its default, 0, which is no gear: on the owner's car an
      # unknown gear for card's first 1-5 frames at every start, never later (5 starts, 180 segments). Read as park until
      # the car has said anything; from its first frame on, whatever it sends is reported as it is
      ret.gearShifter = GearShifter.park
    drive_mode = ret.gearShifter == GearShifter.drive
    
    hca_status = self.CCP.hca_status_values.get(pt_cp.vl["QFK_01"]["LatCon_HCA_Status"])
    hca_status_fluctuation = self.update_hca_status_watchdog(hca_status) if not (self.CP.flags & VolkswagenFlags.STOCK_HCA_PRESENT) else False
    ret.steerFaultTemporary, ret.steerFaultPermanent, ret_ic.steerFaultWarning = self.update_hca_state(
      hca_status, drive_mode=drive_mode, hca_watchdog_fail=hca_status_fluctuation
    )

    # VW Emergency Assist status tracking and mitigation
    self.eps_stock_values = pt_cp.vl["LH_EPS_03"]
    self.klr_stock_values = pt_cp.vl["KLR_01"] if self.CP.flags & VolkswagenFlags.STOCK_KLR_PRESENT else {}
    # EA_01 is only transmitted when the stock Emergency Assist is present (not on MQBevo Gen2 camera cars);
    # reading it unconditionally auto-subscribes a message that never arrives and trips canError.
    ret.carFaultedNonCritical = (cam_cp.vl["EA_01"]["EA_Funktionsstatus"] in (3, 4, 5, 6)) if self.CP.flags & VolkswagenFlags.STOCK_EA_PRESENT else False

    # Update gas, brakes, and gearshift.
    #ret.gasPressed   = pt_cp.vl["Motor_54"]["Accelerator_Pressure"] > 0 # MQBevo offset is not reliable (fluctuation or different statically in small range)
    ret.gasPressed   = pt_cp.vl["Motor_51"]["Accel_Pedal_Pressure"] > 0 # detects accel pedal "a little bit" later than ["Motor_54"]["Accelerator_Pressure"]
    ret.brakePressed = bool(pt_cp.vl["Motor_14"]["MO_Fahrer_bremst"]) # includes regen braking by user

    ret.parkingBrake = pt_cp.vl["ESC_50"]["EPB_Status"] in (1, 4) # EPB closing or closed (candidate for all plattforms)
    #ret.parkingBrake = pt_cp.vl["Gateway_73"]["EPB_Status"] in (1, 4) # this signal is not working for newer models

    # Update door and trunk/hatch lid open status.
    doors = pt_cp.vl["ZV_02"] if bool(pt_cp.vl["Gateway_72"]["ZV_02_alt"]) else pt_cp.vl["Gateway_72"]
    ret.doorOpen = any([doors["ZV_FT_offen"],
                        doors["ZV_BT_offen"],
                        doors["ZV_HFS_offen"],
                        doors["ZV_HBFS_offen"],
                        doors["ZV_HD_offen"]])

    # Update seatbelt fastened status.
    ret.seatbeltUnlatched = pt_cp.vl["Airbag_02"]["AB_Gurtschloss_FA"] != 3
    
    # Consume blind-spot monitoring info/warning LED states, if available.
    # Infostufe: BSM LED on, Warnung: BSM LED flashing
    if self.CP.flags & VolkswagenFlags.HAS_BSM:
      # Gen 2 cars (MEB Gen 2, MQB Evo Gen 2) get the side radar's message through the gateway: on the powertrain end
      # with the harness at the camera or at the gateway (the cut ADAS CAN carries only the front radar and camera)
      bsm_bus = pt_cp if (self.CP.flags & (VolkswagenFlags.MEB_GEN2 | VolkswagenFlags.MQB_EVO_GEN2)) else ext_cp
      blindspot_driver    = bool(bsm_bus.vl["MEB_Side_Assist_01"]["Blind_Spot_Info_Driver"]) or bool(bsm_bus.vl["MEB_Side_Assist_01"]["Blind_Spot_Warn_Driver"])
      blindspot_passenger = bool(bsm_bus.vl["MEB_Side_Assist_01"]["Blind_Spot_Info_Passenger"]) or bool(bsm_bus.vl["MEB_Side_Assist_01"]["Blind_Spot_Warn_Passenger"])
      car_is_lhd = True if not self.force_rhd_for_bsm else False # TODO
      ret.leftBlindspot  = blindspot_driver if car_is_lhd else blindspot_passenger
      ret.rightBlindspot = blindspot_passenger if car_is_lhd else blindspot_driver

    # Consume factory LDW data relevant for factory SWA (Lane Change Assist)
    # and capture it for forwarding to the blind spot radar controller
    self.ldw_stock_values = cam_cp.vl["LDW_02"]

    # The car's own Lane Assist, from the stock camera's LDW_02 lamps: green alone while it is active (above ~60 km/h on
    # the Tiguan Mk3), yellow alone while it reacts to a line, both lit while it is on and standing by. On Gen 2 its
    # steering request reaches the EPS over Ethernet, which the harness cannot block, and the EPS follows it over
    # openpilot's while still reporting openpilot's HCA as active (docs/MQBEVO_GEN2_TIGUAN.md)
    if self.CP.flags & VolkswagenFlags.MQB_EVO_GEN2:
      ldw_green = bool(self.ldw_stock_values["LDW_Status_LED_gruen"])
      ldw_yellow = bool(self.ldw_stock_values["LDW_Status_LED_gelb"])
      ret_ic.stockLaneAssistActive = ldw_green != ldw_yellow
      ret_ic.stockLaneAssistIntervening = ldw_yellow and not ldw_green

    ret.stockFcw = bool(ext_cp.vl["AWV_03"]["FCW_Active"]) if not (self.CP.flags & VolkswagenFlags.DISABLE_RADAR) else False # currently most plausible candidate
    ret.stockAeb = bool(ext_cp.vl["AWV_03"]["AEB_Active"]) if not (self.CP.flags & VolkswagenFlags.DISABLE_RADAR) else False

    self.acc_type = ext_cp.vl["ACC_18"]["ACC_Typ"] if not (self.CP.flags & VolkswagenFlags.DISABLE_RADAR) else 2 # 2: acc stop and go
    if self.CP.flags & VolkswagenFlags.MQB_EVO:
      # MQB Evo Gen 2 (the 2024 DBC: Tiguan Mk3, A3 Mk4) lays ESC_50 out like MEB, a 2-bit motion state where
      # Gen 1 has a standstill bit: reading "Standstill" there raised on every frame
      esc_50 = pt_cp.vl["ESC_50"]
      self.esp_standstill = bool(esc_50["Standstill"]) if "Standstill" in esc_50 else esc_50["Motion_State"] == 3
      if self.CP.carFingerprint == CAR.VOLKSWAGEN_TIGUAN_MK3:
        # ESP_21.ESP_Haltebestaetigung was clear on every frame of 225,265 factory ACC_18 frames across three stock
        # camera-harness Tiguan Mk3 drives. VMM_02.ESP_Hold asserted during stationary HALTEN and cleared when
        # ANFAHREN began, so it is the hold-manager confirmation observed on this model.
        self.esp_hold_confirmation = bool(pt_cp.vl["VMM_02"]["ESP_Hold"])
      else:
        self.esp_hold_confirmation = bool(pt_cp.vl["ESP_21"]["ESP_Haltebestaetigung"])
    else:
      self.esp_standstill = pt_cp.vl["ESC_50"]["Motion_State"] == 3
      if self.CP.flags & VolkswagenFlags.MEB_GEN2:
        self.esp_hold_confirmation = pt_cp.vl["VMM_02"]["HMS_Status"] == 1
      else:
        self.esp_hold_confirmation = self.esp_standstill
    self.travel_assist_available = bool(cam_cp.vl["TA_01"]["Travel_Assist_Available"])

    ret.cruiseState.available = pt_cp.vl["Motor_51"]["TSK_Status"] in (2, 3, 4, 5)
    ret.cruiseState.enabled   = pt_cp.vl["Motor_51"]["TSK_Status"] in (3, 4, 5)

    if self.CP.pcmCruise:
      # Cruise Control mode; check for distance UI setting from the radar.
      # ECM does not manage this, so do not need to check for openpilot longitudinal
      ret.cruiseState.nonAdaptive = bool(ext_cp.vl["ACC_19"]["ACC_Limiter_Mode"])
    else:
      # Speed limiter mode; ECM faults if we command ACC while not pcmCruise
      ret.cruiseState.nonAdaptive = bool(pt_cp.vl["Motor_51"]["TSK_Limiter_ausgewaehlt"])

    tsk_status = pt_cp.vl["Motor_51"]["TSK_Status"]
    tsk_faulted = tsk_status in (6, 7)
    engine_off = pt_cp.vl["Motor_54"]["Engine_On"] == 0

    # Long_Control_Inhibit is currently identified only in the MEB DBC. MQB
    # Evo uses the same brake_only TSK state below, but has no verified
    # equivalent bit yet.
    long_control_inhibit = (self.CP.flags & VolkswagenFlags.MEB and
                            pt_cp.vl["VMM_02"]["Long_Control_Inhibit"] == 2)

    # MQB Evo Gen 2: AWV_Unavailable flickers for single radar frames (0.1-2 s) in normal driving while the car's own ACC
    # keeps working (owner's Tiguan Mk3: 10 of 17 drives, up to 33 times in 20 min, Nov-Dec 2026). It is no ACC fault
    # there, and with the harness at the gateway (radar on) each flicker disengaged openpilot with "Cruise Fault".
    aeb_unavailable = (not (self.CP.flags & (VolkswagenFlags.DISABLE_RADAR | VolkswagenFlags.MQB_EVO_GEN2)) and
                       bool(ext_cp.vl["AWV_03"]["AWV_Unavailable"]))
    # MEB has verified leading indicators for the short TSK fault tail, so use
    # upstream's measured 10-frame window. MQB Evo has no identified VMM
    # inhibit signal; retain the fork's conservative brake-based 300-frame
    # fallback until an equivalent signal is verified from logs.
    if self.CP.flags & VolkswagenFlags.MEB:
      transient_inhibit = engine_off or long_control_inhibit
      recovery_frames = 10
    else:
      transient_inhibit = engine_off or (ret.parkingBrake and not drive_mode) or ret.brakePressed
      recovery_frames = 300
    # On the Tiguan gateway the factory radar on CAN 2 can report a fault while TSK stays
    # ready, even with Alpha off. Do not mask an explicit radar error with TSK's recovery filter.
    if (self.CP.carFingerprint == CAR.VOLKSWAGEN_TIGUAN_MK3 and self.CP.networkLocation == NetworkLocation.gateway and
        not (self.CP.flags & VolkswagenFlags.DISABLE_RADAR)):
      status = ext_cp.vl["ACC_18"]["ACC_Status_ACC"]
      batch = ext_cp.vl_all["ACC_18"]["ACC_Status_ACC"]
      # Catch a short fault even if another frame follows it in this cycle. Keep the
      # irreversible error latched for the lifetime of this CarState instance.
      self.gateway_acc_latched |= status == 7 or 7 in batch
      self.gateway_acc_fault = self.gateway_acc_latched or status == 6 or 6 in batch

    ret.accFaulted = (self.update_acc_fault(tsk_faulted,
                                            transient_inhibit=transient_inhibit,
                                            recovery_frames=recovery_frames) or
                      self.gateway_acc_fault or aeb_unavailable)

    radar_disable_failed = bool(RADAR_DISABLE_STATE["error"] and self.CP.flags & VolkswagenFlags.DISABLE_RADAR)
    ret_ic.radarDisableFailed = radar_disable_failed

    # Stock refuses engagement while TSK is winding braking down. Requesting
    # drive-off here can fault TSK. MEB additionally exposes the VMM inhibit
    # after harsh braking. A failed camera-position radar disable must also
    # prevent engaging a controller which intentionally emits no ACC frames.
    ret.carNotReady = tsk_status == 5 or bool(long_control_inhibit) or radar_disable_failed

    ret.cruiseState.standstill = self.CP.pcmCruise and self.esp_hold_confirmation

    # Update ACC setpoint. When the setpoint is zero or there's an error, the
    # radar sends a set-speed of ~90.69 m/s / 203mph.
    if self.CP.pcmCruise:
      ret.cruiseState.speed = int(round(ext_cp.vl["ACC_19"]["ACC_Wunschgeschw_02"])) * CV.KPH_TO_MS
      if ret.cruiseState.speed > 90:
        ret.cruiseState.speed = 0

    # Weather and the radar's lead, for openpilot's fog speed cap and radar lead rules (MQB Evo Gen 2): the rear fog light
    # (Licht_hinten_01, 10 Hz on bus 0 with either harness; never on in the owner's drives so far), the wipers wiping
    # (Gateway_72, set on the owner's rainy drive cb 20 % of the time), and whether the radar's ACC lead arrives
    if self.CP.flags & VolkswagenFlags.MQB_EVO_GEN2:
      ret_sp.rearFogLight = bool(pt_cp.vl["Licht_hinten_01"]["LH_Nebelschluss_aktiv"])
      ret_sp.wipersActive = bool(pt_cp.vl["Gateway_72"]["Wischer_vorne_aktiv"])
      ret_sp.radarLeadAvailable = bool(RADAR_ACC_LEAD_STATE["available"])

    # Speed Limit
    raining = pt_cp.vl["RLS_01"]["RS_Regenmenge"] > 0
    vze_04_values = cam_cp.vl["VZE_04"] if self.CP.flags & VolkswagenFlags.STOCK_VZE_PRESENT else {} # Traffic Sign Recognition
    psd_cp = pt_cp if self.CP.flags & VolkswagenFlags.STOCK_PSD_ON_PT else alt_cp  # route data lives on bus 0 on camera-integrated cars
    psd_04_values = psd_cp.vl["PSD_04"] if self.CP.flags & VolkswagenFlags.STOCK_PSD_PRESENT else {} # Predicative Street Data
    psd_05_values = psd_cp.vl["PSD_05"] if self.CP.flags & VolkswagenFlags.STOCK_PSD_PRESENT else {}
    psd_06_values = psd_cp.vl["PSD_06"] if self.CP.flags & VolkswagenFlags.STOCK_PSD_PRESENT else {}
    psd_06_values = pt_cp.vl["PSD_06"] if not psd_06_values and self.CP.flags & VolkswagenFlags.STOCK_PSD_06_PRESENT else psd_06_values # try to get from bus 0
    diagnose_01_values = pt_cp.vl["Diagnose_01"] if self.CP.flags & VolkswagenFlags.STOCK_DIAGNOSE_01_PRESENT else {}

    self._update_speed_limits(ret, ret_ic, ret_sp, psd_04_values, psd_05_values, psd_06_values, vze_04_values, raining,
                              diagnose_01_values)
    
    # Update button states for turn signals and ACC controls, capture all ACC button state/config for passthrough
    # turn signal effect
    self.left_blinker_active  = bool(pt_cp.vl["Blinkmodi_02"]["BM_links"])
    self.right_blinker_active = bool(pt_cp.vl["Blinkmodi_02"]["BM_rechts"])
    # turn signal cause (see door logic same schema ["Gateway_72"]["SMLS_01_alt"] is not neccessary -> SMLS_01 seems to always work)
    if self.CP.flags & VolkswagenFlags.MQB_EVO_GEN2:
      # SMLS_01 is not transmitted on MQBevo Gen2; fall back to the BCM comfort-blink state
      ret.leftBlinker = self.left_blinker_active
      ret.rightBlinker = self.right_blinker_active
    else:
      ret.leftBlinker, ret.rightBlinker = self.update_blinker_from_stalk(240, pt_cp.vl["SMLS_01"]["BH_Blinker_li"],
                                                                              pt_cp.vl["SMLS_01"]["BH_Blinker_re"])

    # detect button configuration
    # for latched main cruise button (or no main button present), there is probably a physical cancel button
    # existing main cruise push button is probably used as cancel button if present
    main_cruise_latching = not bool(pt_cp.vl["GRA_ACC_01"]["GRA_Typ_Hauptschalter"])
    buttons = self.CCP.BUTTONS_ALT if main_cruise_latching else self.CCP.BUTTONS
    ret.buttonEvents = self.create_button_events(pt_cp, buttons)
    self.gra_stock_values = pt_cp.vl["GRA_ACC_01"]
    
    # Additional safety checks performed in CarInterface.
    ret.espDisabled = bool(pt_cp.vl["ESP_21"]["ESP_Tastung_passiv"]) # this is also true for ESC Sport mode
    ret.espActive   = bool(pt_cp.vl["ESP_21"]["ESP_Eingriff"])

    self.ea_hud_stock_values = cam_cp.vl["EA_02"] if self.CP.flags & VolkswagenFlags.STOCK_EA_PRESENT else {}
    self.ea_control_stock_values = cam_cp.vl["EA_01"] if self.CP.flags & VolkswagenFlags.STOCK_EA_PRESENT else {}

    if self.CP.flags & VolkswagenFlags.MEB:
      ret.fuelGauge = pt_cp.vl["Motor_16"]["MO_Energieinhalt_BMS"]
      
      # EV battery details
      ret_ic.batteryDetails.charge = pt_cp.vl["Motor_16"]["MO_Energieinhalt_BMS"] # battery charge WattHours
      if self.CP.networkLocation == NetworkLocation.gateway:
        ret_ic.batteryDetails.heaterActive = bool(alt_cp.vl["MEB_HVEM_03"]["PTC_ON"]) # battery heater active
        ret_ic.batteryDetails.voltage      = alt_cp.vl["MEB_HVEM_01"]["Battery_Voltage"] # battery voltage
        ret_ic.batteryDetails.capacity     = alt_cp.vl["BMS_04"]["BMS_Kapazitaet_02"] * ret_ic.batteryDetails.voltage # EV battery capacity WattHours
        ret_ic.batteryDetails.soc          = ret_ic.batteryDetails.charge / ret_ic.batteryDetails.capacity * 100 if ret_ic.batteryDetails.capacity > 0 else 0 # battery SoC in percent
        ret_ic.batteryDetails.power        = alt_cp.vl["MEB_HVEM_01"]["Engine_Power"] # engine power output
        ret_ic.batteryDetails.temperature  = alt_cp.vl["DCDC_03"]["DC_Temperatur"] # dcdc converter temperature
      
    MadsCarState.update_mads(self, ret, pt_cp, hca_status)

    self.frame += 1
    return ret, ret_sp, ret_ic

  def update_mlb(self, pt_cp, cam_cp, ext_cp, alt_cp) -> tuple[structs.CarState, structs.CarStateSP, structs.CarStateIC]:
    ret = structs.CarState()
    ret_sp = structs.CarStateSP()
    ret_ic = structs.CarStateIC()

    self.parse_wheel_speeds(ret,
      pt_cp.vl["ESP_03"]["ESP_VL_Radgeschw"],
      pt_cp.vl["ESP_03"]["ESP_VR_Radgeschw"],
      pt_cp.vl["ESP_03"]["ESP_HL_Radgeschw"],
      pt_cp.vl["ESP_03"]["ESP_HR_Radgeschw"],
    )

    ret.gasPressed = pt_cp.vl["Motor_03"]["MO_Fahrpedalrohwert_01"] > 0
    ret.gearShifter = self.parse_gear_shifter(self.CCP.shifter_values.get(alt_cp.vl["Getriebe_03"]["GE_Waehlhebel"], None))

    # TODO: We don't have a true mainswitch state yet, might need stateful tracking on LS_01 if momentary-press is a thing
    # TSK_04.TSK_Status_GRA_ACC_02 0 = not engaged, 1 = engaged, 2 = engaged with driver accel override, 3 = fault
    ret.cruiseState.available = alt_cp.vl["TSK_04"]["TSK_Status_GRA_ACC_02"] in (0, 1, 2)
    ret.cruiseState.enabled = alt_cp.vl["TSK_04"]["TSK_Status_GRA_ACC_02"] in (1, 2)
    ret.accFaulted = alt_cp.vl["TSK_04"]["TSK_Status_GRA_ACC_02"] == 3
    ret.cruiseState.speed = ext_cp.vl["ACC_02"]["ACC_Wunschgeschw_02"] * CV.KPH_TO_MS

    self.parse_mlb_mqb_steering_state(ret, ret_ic, pt_cp)

    brake_pedal_pressed = bool(pt_cp.vl["Motor_03"]["MO_Fahrer_bremst"])
    brake_pressure_detected = bool(pt_cp.vl["ESP_05"]["ESP_Fahrer_bremst"])
    ret.brakePressed = brake_pedal_pressed or brake_pressure_detected
    ret.parkingBrake = bool(pt_cp.vl["Kombi_01"]["KBI_Handbremse"])
    ret.espDisabled = pt_cp.vl["ESP_01"]["ESP_Tastung_passiv"] != 0

    ret.leftBlinker = bool(pt_cp.vl["BCM"]["BLINKER_LEFT"])
    ret.rightBlinker = bool(pt_cp.vl["BCM"]["BLINKER_RIGHT"])

    ret.seatbeltUnlatched = bool(pt_cp.vl["Airbag_01"]["AB_Gurtwarn_VF"])
    ret.doorOpen = any([alt_cp.vl["Gateway_05"]["FT_Tuer_geoeffnet"],
                        alt_cp.vl["Gateway_05"]["BT_Tuer_geoeffnet"],
                        alt_cp.vl["Gateway_05"]["HL_Tuer_geoeffnet"],
                        alt_cp.vl["Gateway_05"]["HR_Tuer_geoeffnet"]])

    # Consume blind-spot monitoring info/warning LED states, if available.
    # Infostufe: BSM LED on, Warnung: BSM LED flashing
    if self.CP.flags & VolkswagenFlags.HAS_BSM:
      ret.leftBlindspot = bool(ext_cp.vl["SWA_01"]["SWA_Infostufe_SWA_li"]) or bool(ext_cp.vl["SWA_01"]["SWA_Warnung_SWA_li"])
      ret.rightBlindspot = bool(ext_cp.vl["SWA_01"]["SWA_Infostufe_SWA_re"]) or bool(ext_cp.vl["SWA_01"]["SWA_Warnung_SWA_re"])

    self.ldw_stock_values = cam_cp.vl["LDW_02"] if self.CP.networkLocation == NetworkLocation.fwdCamera else {}
    self.gra_stock_values = pt_cp.vl["LS_01"]

    ret.buttonEvents = self.create_button_events(pt_cp, self.CCP.BUTTONS)

    ret.cruiseState.standstill = self.CP.pcmCruise and self.esp_hold_confirmation
    ret.standstill = ret.vEgoRaw == 0

    self.frame += 1
    return ret, ret_sp, ret_ic

  def update_low_speed_alert(self, v_ego: float) -> bool:
    # Low speed steer alert hysteresis logic
    if (self.CP.minSteerSpeed - 1e-3) > CarControllerParams.DEFAULT_MIN_STEER_SPEED and v_ego < (self.CP.minSteerSpeed + 1.):
      self.low_speed_alert = True
    elif v_ego > (self.CP.minSteerSpeed + 2.):
      self.low_speed_alert = False
    return self.low_speed_alert

  def parse_mlb_mqb_steering_state(self, ret, ret_ic, pt_cp, drive_mode=True):
    ret.steeringAngleDeg = pt_cp.vl["LWI_01"]["LWI_Lenkradwinkel"] * (1, -1)[int(pt_cp.vl["LWI_01"]["LWI_VZ_Lenkradwinkel"])]
    ret.steeringRateDeg = pt_cp.vl["LWI_01"]["LWI_Lenkradw_Geschw"] * (1, -1)[int(pt_cp.vl["LWI_01"]["LWI_VZ_Lenkradw_Geschw"])]
    ret.steeringTorque = pt_cp.vl["LH_EPS_03"]["EPS_Lenkmoment"] * (1, -1)[int(pt_cp.vl["LH_EPS_03"]["EPS_VZ_Lenkmoment"])]
    ret.steeringPressed = abs(ret.steeringTorque) > self.CCP.STEER_DRIVER_ALLOWANCE

    hca_status = self.CCP.hca_status_values.get(pt_cp.vl["LH_EPS_03"]["EPS_HCA_Status"])
    ret.steerFaultTemporary, ret.steerFaultPermanent, ret_ic.steerFaultWarning = self.update_hca_state(hca_status, drive_mode)
    return
    
  def update_hca_status_watchdog(self, hca_status):
    # On MY2025+ vehicles the steering command path moves to Automotive Ethernet, where it cannot be intercepted here.
    # Detect the resulting fluctuating HCA status so a user-facing warning can be raised.
    # Only excursions out of ACTIVE that are sustained, or that follow the previous one closely, count as a
    # fluctuation: a single-frame drop to READY once a second is harmless and steering resumes immediately.
    current_frame = self.frame
    if hca_status == "ACTIVE":
      if self.hca_inactive_since is not None:
        duration = current_frame - self.hca_inactive_since
        rapid = (self.hca_last_excursion_end is not None and
                 self.hca_inactive_since - self.hca_last_excursion_end < self.CCP.HCA_STATUS_WATCHDOG_RAPID_SPACING_FRAMES)
        if duration >= self.CCP.HCA_STATUS_WATCHDOG_MIN_EXCURSION_FRAMES or rapid:
          self.hca_status_fluctuation_frames.append(current_frame)
        self.hca_last_excursion_end = current_frame
        self.hca_inactive_since = None
    elif hca_status is not None and self.hca_status_last == "ACTIVE":
      self.hca_inactive_since = current_frame
    self.hca_status_last = hca_status
    while self.hca_status_fluctuation_frames and current_frame - self.hca_status_fluctuation_frames[0] >= self.CCP.HCA_STATUS_WATCHDOG_WINDOW_FRAMES:
      self.hca_status_fluctuation_frames.popleft()

    self.hca_status_fluct_counter = len(self.hca_status_fluctuation_frames)
    return self.hca_status_fluct_counter >= self.CCP.HCA_STATUS_WATCHDOG_MAX_FLUCTUATION_FRAMES

  def update_hca_state(self, hca_status, drive_mode=True, hca_watchdog_fail=False):
    # Treat FAULT as temporary for worst likely EPS recovery time, for cars without factory Lane Assist
    # DISABLED means the EPS hasn't been configured to support Lane Assist
    self.eps_init_complete = self.eps_init_complete or (hca_status in ("DISABLED", "READY", "ACTIVE") or self.frame > 600)
    perm_fault = (drive_mode and hca_status == "DISABLED") or (self.eps_init_complete and hca_status == "FAULT")
    warning = drive_mode and hca_watchdog_fail
    temp_fault = (drive_mode and hca_status in ("REJECTED", "PREEMPTED")) or not self.eps_init_complete
    if self.CP.flags & VolkswagenFlags.MQB_EVO_GEN2 and perm_fault:
      # This EPS steers for openpilot (it is not a rack without HCA), so DISABLED or FAULT is the rack refusing for a while
      # (on Gen 2 the car's own lateral functions also reach it over Ethernet). A permanent fault said "LKAS Fault:
      # Restart the Car" mid-drive with no way to engage again; restarting does not clear an EPS fault anyway. As a
      # temporary fault openpilot hands over the same way and engages again as soon as the rack reports ready
      temp_fault, perm_fault = True, False
    return temp_fault, perm_fault, warning
    
  def update_acc_fault(self, acc_fault, transient_inhibit=False, recovery_frames=10):
    # TSK can temporarily report a fault while the car is off, after hard
    # braking, or while VMM inhibits longitudinal control. Mask only that
    # recovery tail; carNotReady separately prevents engagement throughout the
    # brake_only/inhibit state.
    if transient_inhibit:
      self.cruise_recovery_timer = self.frame
    return acc_fault and self.frame - self.cruise_recovery_timer >= recovery_frames

  @staticmethod
  def get_can_parsers(CP, CP_SP):
    if CP.flags & VolkswagenFlags.PQ:
      return CarState.get_can_parsers_pq(CP)
    elif CP.flags & (VolkswagenFlags.MEB | VolkswagenFlags.MQB_EVO):
      return CarState.get_can_parsers_meb(CP)

    # manually configure some optional and variable-rate/edge-triggered messages
    pt_messages, cam_messages, alt_messages = [], [], []

    if not CP.flags & VolkswagenFlags.MLB:
      pt_messages += [
        ("Blinkmodi_02", 1)  # From J519 BCM (sent at 1Hz when no lights active, 50Hz when active)
      ]
    if CP.flags & VolkswagenFlags.STOCK_HCA_PRESENT:
      cam_messages += [
        ("HCA_01", 1),  # From R242 Driver assistance camera, 50Hz if steering/1Hz if not
      ]

    return {
      Bus.pt: CANParser(DBC[CP.carFingerprint][Bus.pt], pt_messages, CanBus(CP).pt),
      Bus.cam: CANParser(DBC[CP.carFingerprint][Bus.pt], cam_messages, CanBus(CP).cam),
      Bus.alt: CANParser(DBC[CP.carFingerprint][Bus.pt], alt_messages, CanBus(CP).alt),
    }

  @staticmethod
  def get_can_parsers_pq(CP):
    return {
      Bus.pt: CANParser(DBC[CP.carFingerprint][Bus.pt], [], CanBus(CP).pt),
      Bus.cam: CANParser(DBC[CP.carFingerprint][Bus.pt], [], CanBus(CP).cam),
      Bus.alt: CANParser(DBC[CP.carFingerprint][Bus.pt], [], CanBus(CP).alt),
    }

  @staticmethod
  def get_can_parsers_meb(CP):
    pt_messages = [
      # frequency changes too much for the CANParser to figure out
      ("Blinkmodi_02", 1),  # From J519 BCM (sent at 1Hz when no lights active, 50Hz when active)
    ]
    if not (CP.flags & VolkswagenFlags.MQB_EVO_GEN2):
      pt_messages.append(("SMLS_01", 1))  # From Stalk Controls (not present on MQBevo Gen2)
    else:
      # the rear fog light, for openpilot's fog speed cap: read only, never a CAN error if it stops (NaN frequency)
      pt_messages.append(("Licht_hinten_01", float('nan')))
    if CP.networkLocation == NetworkLocation.fwdCamera:
      if not (CP.flags & VolkswagenFlags.DISABLE_RADAR):
        pt_messages.append(("AWV_03", 1)) # Front Collision Detection (1 Hz when inactive, 50 Hz when active)
      
    cam_messages = []
    if CP.networkLocation == NetworkLocation.gateway:
      if not (CP.flags & VolkswagenFlags.DISABLE_RADAR):
        cam_messages.append(("AWV_03", 1)) # Front Collision Detection (1 Hz when inactive, 50 Hz when active)
      
    return {
      Bus.pt: CANParser(DBC[CP.carFingerprint][Bus.pt], pt_messages, CanBus(CP).pt),
      Bus.cam: CANParser(DBC[CP.carFingerprint][Bus.pt], cam_messages, CanBus(CP).cam),
      Bus.alt: CANParser(DBC[CP.carFingerprint][Bus.pt], [], CanBus(CP).alt),
    }
