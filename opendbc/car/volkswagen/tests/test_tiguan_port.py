from types import SimpleNamespace
import unittest

from opendbc.can import CANPacker
from opendbc.can.dbc import DBC as DBCFile
from opendbc.car import Bus, gen_empty_fingerprint, structs
from opendbc.car.volkswagen import mebcan
from opendbc.car.volkswagen.carcontroller import CarController
from opendbc.car.volkswagen.interface import CarInterface
from opendbc.car.volkswagen.tiguan import apply_manual_profile
from opendbc.car.volkswagen.values import CAR, CarControllerParams, DBC, VolkswagenFlags

MODEL = CAR.VOLKSWAGEN_TIGUAN_MK3
LONG = structs.CarControl.Actuators.LongControlState


def gateway_cp(alpha_long=True):
  fp = gen_empty_fingerprint()
  fp[0].update({0x86: 8, 0x9F: 8, 0xFC: 64, 0xFD: 8, 0x102: 48, 0x10B: 48, 0x12B: 8,
                0x139: 32, 0x13D: 32, 0x14C: 32, 0x366: 8, 0x3BE: 8, 0x3DB: 8, 0x3DC: 8,
                0x520: 8, 0x583: 8})
  fp[2].update({0x14D: 32, 0x300: 48, 0xDB: 48})
  cp = CarInterface.get_params(MODEL, fp, [], alpha_long, False, False)
  apply_manual_profile(cp, 2, alpha_long)
  return cp


def make_cc(enabled=True, lat_active=True, long_active=True, long_state=LONG.pid, accel=0.5, curvature=0.0, override=False,
            resume=False, cancel=False, current_curvature=0.0):
  cc = structs.CarControl(enabled=enabled, latActive=lat_active, longActive=long_active)
  cc.actuators.accel = accel
  cc.actuators.curvature = curvature
  cc.actuators.longControlState = long_state
  cc.currentCurvature = current_curvature
  cc.cruiseControl.override = override
  cc.cruiseControl.resume = resume
  cc.cruiseControl.cancel = cancel
  return cc.as_reader()


def make_cs(v_ego=10., esp_standstill=False, esp_hold=False, stock_aeb=False, gateway_fault=False,
            acc_faulted=False, steering_torque=0., curvature_meas=0., hms_holding=None):
  out = structs.CarState()
  out.vEgo = out.vEgoRaw = v_ego
  out.steeringTorque = steering_torque
  out.steeringPressed = abs(steering_torque) > 100
  out.stockAeb = stock_aeb
  out.accFaulted = acc_faulted or gateway_fault
  out.cruiseState.available = True
  out.cruiseState.enabled = True
  out.cruiseState.standstill = esp_hold
  return SimpleNamespace(
    out=out,
    esp_standstill=esp_standstill,
    esp_hold_confirmation=esp_hold,
    hms_holding=esp_hold if hms_holding is None else hms_holding,
    gateway_acc_fault=gateway_fault,
    acc_type=2,
    travel_assist_available=False,
    curvature_meas=curvature_meas,
    ldw_stock_values={},
    eps_stock_values={},
    gra_stock_values={"COUNTER": 0},
  )


def decode(platform, data, message="ACC_18"):
  msg = DBCFile(DBC[platform][Bus.pt]).name_to_msg[message]
  raw = int.from_bytes(data, "little")
  return {name: ((raw >> sig.start_bit) & ((1 << sig.size) - 1)) * sig.factor + sig.offset
          for name, sig in msg.sigs.items()}


class TestTiguanChime(unittest.TestCase):
  def setUp(self):
    self.cp = gateway_cp()
    self.cs = make_cs(v_ego=18.)
    self.cs.out.canValid = True
    self.cc = make_cc(cancel=True).as_builder()  # cancel is set under non-PCM cruise
    self.cc.hudControl.audibleAlert = "prompt"

  def controller(self):
    return CarController({Bus.pt: DBC[MODEL][Bus.pt]}, self.cp)

  def test_only_one_hud_bit_for_one_frame(self):
    for phase in range(10):
      plain, sound = self.controller(), self.controller()
      changes = []
      for i in range(180):
        self.cc.hudControl.audibleAlert = "none"
        a, ref = plain.update(self.cc.as_reader(), self.cs, i * 10_000_000)
        if phase <= i < phase + 25 or i >= phase + 140:
          self.cc.hudControl.audibleAlert = "prompt"
        b, actual = sound.update(self.cc.as_reader(), self.cs, i * 10_000_000)
        self.assertEqual(a.to_dict(), b.to_dict())
        for want, got in zip(ref, actual, strict=True):
          if want == got:
            continue
          self.assertEqual((want[0], want[2], got[0], got[2]), (0x397, 0, 0x397, 0))
          self.assertEqual(int.from_bytes(want[1], "little") ^ int.from_bytes(got[1], "little"), 1 << 12)
          fields = decode(MODEL, got[1], "LDW_02")
          self.assertEqual((fields["LDW_Gong"], fields["LDW_Texte"]), (1, 0))
          changes.append(i)
      first = 10 if phase else 0
      self.assertEqual(changes, [first, first + 140])

  def test_a_missing_prompt_update_cannot_retrigger_the_gong(self):
    for phase in range(10):
      ctl = self.controller()
      hits = []
      for tick in range(40):
        gap = 20 if phase else 10
        self.cc.hudControl.audibleAlert = "prompt" if phase <= tick < phase + 25 and tick != gap else "none"
        _, frames = ctl.update(self.cc.as_reader(), self.cs, tick * 10_000_000)
        hits.extend(tick for addr, data, _ in frames if addr == 0x397 and decode(MODEL, data, "LDW_02")["LDW_Gong"])
      self.assertEqual(hits, [10 if phase else 0])

  def test_suppressed_request_never_plays_later(self):
    for obj, field, value in (
      (self.cc, "enabled", False), (self.cc, "longActive", False), (self.cc, "driverMonitoringEscalation", True),
      (self.cc.hudControl, "visualAlert", "fcw"), (self.cc.hudControl, "visualAlert", "steerRequired"),
      (self.cc.hudControl, "leftLaneDepart", True), (self.cc.hudControl, "rightLaneDepart", True),
      (self.cs.out, "stockAeb", True), (self.cs.out, "stockFcw", True), (self.cs.out, "canValid", False),
      (self.cs.out.cruiseState, "available", False), (self.cs.out.cruiseState, "enabled", False), (self.cs.out.cruiseState, "nonAdaptive", True),
      (self.cs.out, "accFaulted", True), (self.cs.out, "brakePressed", True), (self.cs.out, "gasPressed", True),
      (self.cs.out, "leftBlinker", True), (self.cs.out, "steeringPressed", True), (self.cs.out, "vEgo", 0.),
    ):
      with self.subTest(field=field, value=value):
        ctl = self.controller()
        original = getattr(obj, field)
        setattr(obj, field, value)
        for tick in range(31):
          if tick == 1:
            setattr(obj, field, original)
          _, frames = ctl.update(self.cc.as_reader(), self.cs, tick * 10_000_000)
          for addr, data, _ in frames:
            if addr == 0x397:
              self.assertEqual(decode(MODEL, data, "LDW_02")["LDW_Gong"], 0)
            if addr == 0x300 and tick == 0 and value == "fcw":
              self.assertEqual(decode(MODEL, data, "ACC_19")["ACC_Akustischer_Fahrerhinweis"], 3)

  def test_bend_warning_has_text_and_gong(self):
    # Also for a driver on the accelerator, when openpilot longitudinal is overridden
    self.cc.hudControl.audibleAlert, self.cc.hudControl.visualAlert = "promptRepeat", "steerRequired"
    self.cc.longActive, self.cc.cruiseControl.override, self.cs.out.gasPressed = False, True, True
    cases = {"warning": (None, None, None, 1), "without text": (self.cc.hudControl, "visualAlert", "none", 0), "not steering": (self.cc, "latActive", False, 0),
             "AEB": (self.cs.out, "stockAeb", True, 0), "FCW": (self.cs.out, "stockFcw", True, 0), "bad CAN": (self.cs.out, "canValid", False, 0)}
    for name, (obj, field, value, gong) in cases.items():
      with self.subTest(name):
        original = getattr(obj, field) if obj is not None else None
        if obj is not None:
          setattr(obj, field, value)
        ctl, seen = self.controller(), []
        for tick in range(50):
          _, frames = ctl.update(self.cc.as_reader(), self.cs, tick * 10_000_000)
          seen += [decode(MODEL, data, "LDW_02") for addr, data, _ in frames if addr == 0x397]
        self.assertEqual(len(seen), 5)
        self.assertEqual({f["LDW_Gong"] for f in seen}, {gong})
        self.assertEqual({f["LDW_Texte"] for f in seen}, {0 if name == "without text" else 8})
        if obj is not None:
          setattr(obj, field, original)

  def test_no_other_profile_or_tone(self):
    for key, value in (("openpilotLongitudinalControl", False), ("passive", True), ("dashcamOnly", True),
                       ("networkLocation", "fwdCamera"), ("carFingerprint", CAR.VOLKSWAGEN_ID4_MK2)):
      self.cp = gateway_cp()
      setattr(self.cp, key, value)
      self.assertFalse(self.controller().tiguan_chime)
    self.cp = gateway_cp()
    for tone in ("none", "engage", "disengage", "refuse", "promptRepeat", "warningImmediate"):
      self.cc.hudControl.audibleAlert = tone
      _, frames = self.controller().update(self.cc.as_reader(), self.cs, 0)
      data = next(d for a, d, _ in frames if a == 0x397)
      self.assertEqual(decode(MODEL, data, "LDW_02")["LDW_Gong"], 0)


def active_frames(packer, awv_aeb=0, awv_fcw=0):
  pt = [
    packer.make_can_msg("Motor_51", 0, {"TSK_Status": 3, "Accel_Pedal_Pressure": 0, "COUNTER": 0}),
    packer.make_can_msg("Motor_54", 0, {"Engine_On": 1, "COUNTER": 0}),
    packer.make_can_msg("ESC_51", 0, {"VL_Radgeschw": 36., "VR_Radgeschw": 36., "HL_Radgeschw": 36., "HR_Radgeschw": 36., "COUNTER": 0}),
    packer.make_can_msg("ESC_50", 0, {"Motion_State": 1, "EPB_Status": 0, "COUNTER": 0}),
    packer.make_can_msg("ESP_21", 0, {"COUNTER": 0}),
    packer.make_can_msg("VMM_02", 0, {"ESP_Hold": 0, "COUNTER": 0}),
    packer.make_can_msg("GRA_ACC_01", 0, {"COUNTER": 0}),
    packer.make_can_msg("QFK_01", 0, {"LatCon_HCA_Status": 2, "COUNTER": 0}),
    packer.make_can_msg("LH_EPS_03", 0, {"COUNTER": 0}),
    packer.make_can_msg("LWI_01", 0, {"COUNTER": 0}),
    packer.make_can_msg("Motor_14", 0, {"COUNTER": 0}),
    packer.make_can_msg("Gateway_72", 0, {}),
    packer.make_can_msg("ZV_02", 0, {}),
    packer.make_can_msg("Airbag_02", 0, {}),
    packer.make_can_msg("Blinkmodi_02", 0, {}),
    packer.make_can_msg("Gateway_73", 0, {"GE_Fahrstufe": 8}),
  ]
  ext = [
    packer.make_can_msg("ACC_18", 2, {"ACC_Status_ACC": 3, "ACC_Typ": 2, "COUNTER": 0}),
    packer.make_can_msg("ACC_19", 2, {"Lead_Distance": 20, "ACC_Wunschgeschw_02": 60}),
    packer.make_can_msg("AWV_03", 2, {"AEB_Active": awv_aeb, "FCW_Active": awv_fcw, "COUNTER": 0}),
    packer.make_can_msg("LDW_02", 2, {}),
    packer.make_can_msg("TA_01", 2, {"Travel_Assist_Available": 0, "COUNTER": 0}),
  ]
  return pt, ext


class TestTiguanLongStateMachine(unittest.TestCase):
  def setUp(self):
    self.cp = gateway_cp()
    self.state = mebcan.MebLongStateMachine(self.cp, CarControllerParams(self.cp))

  def test_normal_request_and_inhibits(self):
    cs = make_cs()
    cc = make_cc()
    accel, status, hold, braking, leaving, held = self.state.update(cs, cc, 0.6)
    self.assertEqual((accel, status, hold, braking, leaving, held), (0.6, 3, 0, False, False, False))

    for kwargs in ({"stock_aeb": True}, {"gateway_fault": True}, {"acc_faulted": True}):
      cs = make_cs(esp_standstill=True, esp_hold=True, **kwargs)
      accel, status, _, _, _, _ = self.state.update(cs, make_cc(accel=0.6), 0.6)
      self.assertFalse(self.state.acc_enabled)
      self.assertEqual(accel, self.state.CCP.ACCEL_INACTIVE)
      self.assertEqual(status, mebcan.ACC_CTRL_ERROR if kwargs.get("gateway_fault") or kwargs.get("acc_faulted") else mebcan.ACC_CTRL_ENABLED)

  def test_tiguan_stop_hold_and_launch_handoff(self):
    cs = make_cs(v_ego=0.4)
    cc = make_cc(long_state=LONG.stopping, accel=-0.5)
    accel, _, hold, braking, leaving, held = self.state.update(cs, cc, -0.5)
    self.assertEqual((accel, hold, braking, leaving, held), (-0.5, mebcan.ACC_HMS_HOLD, True, False, False))

    cs = make_cs(v_ego=0., esp_standstill=True)
    accel, _, hold, braking, leaving, held = self.state.update(cs, cc, -0.5)
    self.assertEqual((accel, hold, braking, leaving, held), (self.state.CCP.ACCEL_INACTIVE, mebcan.ACC_HMS_HOLD, False, False, True))

    # A planner restart before VMM confirms the hold must not skip HALTEN.
    cs = make_cs(v_ego=0., esp_standstill=True, esp_hold=False)
    accel, _, hold, braking, leaving, held = self.state.update(cs, make_cc(accel=0.3), 0.3)
    self.assertEqual((accel, hold, braking, leaving, held),
                     (self.state.CCP.ACCEL_INACTIVE, mebcan.ACC_HMS_HOLD, False, False, True))

    cs = make_cs(v_ego=0., esp_standstill=True, esp_hold=True)
    accel, _, hold, _, leaving, _ = self.state.update(cs, make_cc(accel=0.3), 0.3)
    self.assertEqual((accel, hold, leaving), (0.3, mebcan.ACC_HMS_RELEASE, True))

    cs = make_cs(v_ego=0., esp_standstill=True, esp_hold=False)
    _, _, hold, _, leaving, _ = self.state.update(cs, make_cc(accel=0.3), 0.3)
    self.assertEqual((hold, leaving), (mebcan.ACC_HMS_RELEASE, True))

    cs = make_cs(v_ego=0.2, esp_standstill=False)
    accel, _, hold, braking, leaving, _ = self.state.update(cs, make_cc(accel=0.3), 0.3)
    self.assertEqual((accel, hold, braking, leaving), (0.3, mebcan.ACC_HMS_RAMP_RELEASE, False, False))

  def test_initial_standstill_engagement_has_no_anfahren(self):
    cs = make_cs(v_ego=0., esp_standstill=True)
    accel, _, hold, braking, leaving, held = self.state.update(cs, make_cc(accel=0.3), 0.3)
    self.assertEqual((accel, hold, braking, leaving, held), (0.3, mebcan.ACC_HMS_NO_REQUEST, False, False, False))

  def test_release_ramp_cannot_restart_from_esp_hold_pulse(self):
    # A launch followed by motion, then a late ESP_Hold pulse with HMS already released.
    held = make_cs(v_ego=0., esp_standstill=True, esp_hold=True)
    self.state.update(held, make_cc(long_state=LONG.stopping), -0.5)
    self.assertEqual(self.state.update(held, make_cc(), 0.3)[2], mebcan.ACC_HMS_RELEASE)
    self.assertEqual(self.state.update(make_cs(v_ego=0.02), make_cc(), 0.7)[2], mebcan.ACC_HMS_RAMP_RELEASE)
    pulse = make_cs(v_ego=0.04, esp_hold=True, hms_holding=False)
    _, _, hold, _, leaving, _ = self.state.update(pulse, make_cc(), 0.83)
    self.assertEqual((hold, leaving), (mebcan.ACC_HMS_RAMP_RELEASE, False))

  def test_aborted_stop_cannot_launch_during_ramp(self):
    # The plan resumed before the car finished stopping. ESP_Hold rises after the ramp began.
    rolling = make_cs(v_ego=0.04)
    self.state.update(rolling, make_cc(long_state=LONG.stopping), -0.55)
    self.assertEqual(self.state.update(rolling, make_cc(), 0.1)[2], mebcan.ACC_HMS_RAMP_RELEASE)
    for holding in (False, True):
      cs = make_cs(v_ego=0., esp_standstill=True, esp_hold=True, hms_holding=holding)
      _, _, hold, _, leaving, _ = self.state.update(cs, make_cc(), 0.16)
      self.assertEqual((hold, leaving), (mebcan.ACC_HMS_RAMP_RELEASE, False))
    # A new stop and a confirmed hold can start normally.
    self.assertEqual(self.state.update(cs, make_cc(long_state=LONG.stopping), -0.5)[2], mebcan.ACC_HMS_HOLD)
    self.assertEqual(self.state.update(cs, make_cc(), 0.2)[2], mebcan.ACC_HMS_RELEASE)

  def test_new_launch_needs_both_hold_signals(self):
    cs = make_cs(v_ego=0., esp_standstill=True, esp_hold=True, hms_holding=False)
    self.state.update(cs, make_cc(long_state=LONG.stopping), -0.5)
    accel, _, hold, _, leaving, held = self.state.update(cs, make_cc(), 0.3)
    self.assertEqual((accel, hold, leaving, held), (self.state.CCP.ACCEL_INACTIVE, mebcan.ACC_HMS_HOLD, False, True))
    cs.hms_holding = True
    self.assertEqual(self.state.update(cs, make_cc(), 0.3)[2], mebcan.ACC_HMS_RELEASE)

  def test_stale_command_on_loss_of_cruise_availability(self):
    # ACC_18 goes to shutdown before TSK follows and before the next carControl.
    ci = CarInterface(self.cp)
    packer = CANPacker(DBC[MODEL][Bus.pt])
    pt, ext = active_frames(packer)
    stamp = 1_000_000_000
    self.assertTrue(ci.update([(stamp, pt + ext)]).cruiseState.available)
    cc = make_cc(accel=0.96)
    for frame in range(self.state.CCP.ACC_CONTROL_STEP):
      ci.apply(cc, stamp + frame * 10_000_000)

    shutdown = packer.make_can_msg("ACC_18", 2, {"ACC_Status_ACC": 5, "ACC_Typ": 2, "COUNTER": 1})
    cs = ci.update([(stamp + 20_000_000, [shutdown])])
    self.assertFalse(cs.cruiseState.available)
    self.assertFalse(cs.accFaulted)  # Status 6 has not arrived yet.
    _, sends = ci.apply(cc, stamp + 20_000_000)
    acc = decode(MODEL, next(data for addr, data, _ in sends if addr == 0x14D))
    self.assertEqual(acc["ACC_Status_ACC"], mebcan.ACC_CTRL_DISABLED)
    self.assertEqual(acc["ACC_Anforderung_HMS"], mebcan.ACC_HMS_RAMP_RELEASE)
    self.assertEqual(acc["ACC_StartStopp_Info"], 0)
    self.assertAlmostEqual(acc["ACC_Sollbeschleunigung_02"], self.state.CCP.ACCEL_INACTIVE)


class TestTiguanSteeringFault(unittest.TestCase):
  def setUp(self):
    self.packer = CANPacker(DBC[MODEL][Bus.pt])
    self.stamp = 1_000_000_000

  def tick(self, ci, *statuses):
    self.stamp += 10_000_000
    frames = [self.packer.make_can_msg("QFK_01", 0, {"LatCon_HCA_Status": status}) for status in statuses]
    cs = ci.update([(self.stamp, frames)])
    return cs.steerFaultTemporary, cs.steerFaultPermanent

  def test_loaded_release_and_driver_takeover(self):
    ci = CarInterface(gateway_cp())
    # Drive 129: ordinary brief READY periods recovered. The last one ended in FAULT.
    for status in (4, 2, 2, 4, 2, 2):
      self.assertEqual(self.tick(ci, status), (False, False))
    self.assertEqual(self.tick(ci, 6), (False, True))
    self.assertEqual(self.tick(ci), (False, True))
    self.assertEqual(self.tick(ci, 6), (False, True))
    # No automatic recovery or re-entry on a stray healthy or transient sample.
    for status in (2, 4, 1, 5, 7):
      self.assertEqual(self.tick(ci, status), (False, True))
    self.assertEqual(self.tick(CarInterface(gateway_cp()), 2), (False, False))

  def test_fault_on_first_update_and_mixed_batches(self):
    for alpha_long in (False, True):
      for status in (3, 6):
        for batch in ((status,), (status, 2), (4, status, 4)):
          with self.subTest(alpha_long=alpha_long, batch=batch):
            ci = CarInterface(gateway_cp(alpha_long))
            self.assertEqual(self.tick(ci, *batch), (False, True))
            self.assertEqual(self.tick(ci, 2), (False, True))

  def test_transient_and_rejected_frames_do_not_latch(self):
    ci = CarInterface(gateway_cp())
    self.assertEqual(self.tick(ci), (True, False))
    for status in (0, 1, 5, 7):
      self.assertEqual(self.tick(ci, status), (True, False))
      self.assertEqual(self.tick(ci, 2), (False, False))
    addr, data, _ = self.packer.make_can_msg("QFK_01", 0, {"LatCon_HCA_Status": 6})
    corrupt = bytes([data[0] ^ 1]) + data[1:]
    for frame in ((addr, data, 2), (addr, data[:-1], 0), (addr, corrupt, 0)):
      self.stamp += 10_000_000
      self.assertFalse(ci.update([(self.stamp, [frame])]).steerFaultPermanent)
    self.assertEqual(self.tick(ci, 4), (False, False))


class TestTiguanButtonEnable(unittest.TestCase):
  def test_set_and_resume_engage_on_release(self):
    state = CarInterface(gateway_cp()).CS
    button_type = structs.CarState.ButtonEvent.Type

    for kind in (button_type.setCruise, button_type.resumeCruise):
      self.assertFalse(state.update_button_enable([structs.CarState.ButtonEvent(type=kind, pressed=True)]))
      self.assertTrue(state.update_button_enable([structs.CarState.ButtonEvent(type=kind, pressed=False)]))

    for kind in (button_type.accelCruise, button_type.decelCruise):
      self.assertFalse(state.update_button_enable([structs.CarState.ButtonEvent(type=kind, pressed=False)]))

    stock_state = CarInterface(gateway_cp(alpha_long=False)).CS
    self.assertFalse(stock_state.update_button_enable([structs.CarState.ButtonEvent(type=button_type.setCruise, pressed=False)]))


class TestTiguanController(unittest.TestCase):
  def setUp(self):
    self.cp = gateway_cp()
    self.ccp = CarControllerParams(self.cp)
    self.controller = CarController({Bus.pt: DBC[MODEL][Bus.pt]}, self.cp)

  def test_acc18_constants_and_action_bits(self):
    packer = CANPacker(DBC[MODEL][Bus.pt])
    _, data, _ = mebcan.create_acc_accel_control(
      packer, 0, self.cp, self.ccp, 2, True, self.ccp.ACCEL_INACTIVE, mebcan.ACC_CTRL_ACTIVE,
      mebcan.ACC_HMS_HOLD, False, False, True, 0., False,
    )[0]
    sigs = decode(MODEL, data)
    self.assertEqual(sigs["ACC_Freilaufstrategie_TSK"], 1)
    self.assertEqual(sigs["Accel_Boost"], 62)
    self.assertEqual(sigs["SET_ME_0x2FE"], 0x2FE)
    self.assertEqual(sigs["ACC_Anfahren"], 0)
    self.assertEqual(sigs["ACC_AKTIV_regelt"], 0)
    self.assertEqual(sigs["ACC_Anforderung_HMS"], mebcan.ACC_HMS_HOLD)

    _, data, _ = mebcan.create_acc_accel_control(
      packer, 0, self.cp, self.ccp, 2, True, 0.2, mebcan.ACC_CTRL_ACTIVE,
      mebcan.ACC_HMS_RELEASE, False, True, False, 0., False,
    )[0]
    sigs = decode(MODEL, data)
    self.assertEqual(sigs["ACC_StartStopp_Info"], 2)
    self.assertEqual(sigs["ACC_Anfahren"], 0)

  def test_controller_emits_curvature_and_longitudinal_frames(self):
    cs = make_cs()
    _, sends = self.controller.update(make_cc(curvature=0.01), cs, 0)
    addresses = {addr for addr, _, _ in sends}
    self.assertIn(0x303, addresses)
    self.assertIn(0x14D, addresses)
    acc = next(data for addr, data, _ in sends if addr == 0x14D)
    self.assertEqual(decode(MODEL, acc)["ACC_Status_ACC"], mebcan.ACC_CTRL_ACTIVE)

    cs.out.stockAeb = True
    self.controller.frame = self.ccp.ACC_CONTROL_STEP
    _, sends = self.controller.update(make_cc(), cs, 10_000_000)
    acc = next(data for addr, data, _ in sends if addr == 0x14D)
    sigs = decode(MODEL, acc)
    self.assertEqual(sigs["ACC_Status_ACC"], mebcan.ACC_CTRL_ENABLED)
    self.assertAlmostEqual(sigs["ACC_Sollbeschleunigung_02"], self.ccp.ACCEL_INACTIVE, places=2)

  def test_hca_winddown_obeys_curvature_rate_limit(self):
    cs = make_cs(curvature_meas=0.02)
    cc = make_cc(curvature=0.02, current_curvature=0.02)
    now = 0
    for _ in range(20):
      self.controller.update(cc, cs, now)
      now += 10_000_000

    cs.curvature_meas = -0.02
    inactive = make_cc(lat_active=False, curvature=0.0, current_curvature=-0.02)
    _, sends = self.controller.update(inactive, cs, now)
    hca = next(data for addr, data, _ in sends if addr == 0x303)
    sigs = decode(MODEL, hca, "HCA_03")
    self.assertEqual(((hca[1] >> 4) & 0xF), 4)  # keep HCA active while power winds down
    self.assertLess(sigs["Curvature"], 0.02)
    self.assertGreater(sigs["Curvature"], 0.019)

  def test_mqb_evo_low_speed_power_cap_matches_recorded_override(self):
    # Reproduces the owner's 19 Dec fault window: 1.3 m/s, driver torque
    # climbing from 0.43 to 1.63 Nm while HCA was still near full power.
    cc = make_cc(curvature=0.001, current_curvature=0.0)
    cs = make_cs(v_ego=1.3, steering_torque=0.0, curvature_meas=0.0)
    now = 0

    def step_hca():
      nonlocal now
      sends = []
      for _ in range(self.ccp.STEER_STEP):
        _, step_sends = self.controller.update(cc, cs, now)
        sends.extend(step_sends)
        now += 10_000_000
      return next(data for addr, data, _ in sends if addr == 0x303)

    for _ in range(20):
      step_hca()

    powers = []
    for torque in (43, 60, 74, 83, 87, 90, 96, 102, 114, 134, 163):
      cs.out.steeringTorque = float(torque)
      cs.out.steeringPressed = torque > self.ccp.STEER_DRIVER_ALLOWANCE
      hca = step_hca()
      powers.append(round(decode(MODEL, hca, "HCA_03")["Power"]))

    self.assertLessEqual(max(powers), 25)
    self.assertLessEqual(powers[-1], 22)

    # A low-speed turn keeps the full 50% authority.
    cs.out.steeringTorque = 0.0
    cs.out.steeringPressed = False
    cs.out.vEgo = cs.out.vEgoRaw = 5.7
    cs.curvature_meas = 0.03
    cc = make_cc(curvature=0.03, current_curvature=0.03)
    for _ in range(20):
      step_hca()
    hca = step_hca()
    self.assertEqual(round(decode(MODEL, hca, "HCA_03")["Power"]), 50)

    # A driver override in that low-speed turn reduces the ceiling to 25%.
    cs.out.steeringTorque = 150.0
    cs.out.steeringPressed = True
    for _ in range(20):
      step_hca()
    self.assertLessEqual(round(decode(MODEL, step_hca(), "HCA_03")["Power"]), 25)

    # Above 25 km/h the low-speed ceiling does not apply.
    cs.out.steeringTorque = 0.0
    cs.out.steeringPressed = False
    cs.curvature_meas = 0.0
    cc = make_cc(curvature=0.001, current_curvature=0.0)
    cs.out.vEgo = cs.out.vEgoRaw = 10.0
    for _ in range(20):
      step_hca()
    hca = step_hca()
    self.assertEqual(round(decode(MODEL, hca, "HCA_03")["Power"]), 50)

    # Entering the low-speed region never snaps power down in one frame.
    cs.out.vEgo = cs.out.vEgoRaw = 1.3
    hca = step_hca()
    self.assertEqual(round(decode(MODEL, hca, "HCA_03")["Power"]), 48)

  def test_meb_low_speed_power_is_unchanged(self):
    cp = gateway_cp()
    cp.flags = (cp.flags & ~int(VolkswagenFlags.MQB_EVO)) | int(VolkswagenFlags.MEB)
    cp.carFingerprint = str(CAR.VOLKSWAGEN_ID4_MK2)
    ccp = CarControllerParams(cp)
    self.assertFalse(hasattr(ccp, "STEERING_POWER_LOW_SPEED"))

    controller = CarController({Bus.pt: DBC[CAR.VOLKSWAGEN_ID4_MK2][Bus.pt]}, cp)
    cc = make_cc(curvature=0.001, current_curvature=0.0)
    cs = make_cs(v_ego=1.3, steering_torque=0.0, curvature_meas=0.0)
    now = 0
    for _ in range(50):
      controller.update(cc, cs, now)
      now += 10_000_000
    _, sends = controller.update(cc, cs, now)
    hca = next(data for addr, data, _ in sends if addr == 0x303)
    self.assertEqual(round(decode(MODEL, hca, "HCA_03")["Power"]), ccp.STEERING_POWER_MAX)

  def test_gateway_fault_blocks_resume_buttons(self):
    cp = gateway_cp(alpha_long=False)
    controller = CarController({Bus.pt: DBC[MODEL][Bus.pt]}, cp)
    cs = make_cs(gateway_fault=True)
    cs.gra_stock_values = {"COUNTER": 0}
    cc = make_cc(enabled=True, long_active=False, resume=True)
    _, sends = controller.update(cc, cs, 0)
    self.assertFalse(any(addr == 0x12B for addr, _, _ in sends))
    controller.frame = 1
    cs.gra_stock_values = {"COUNTER": 1}
    _, sends = controller.update(make_cc(enabled=True, long_active=False, resume=True, cancel=True), cs, 10_000_000)
    self.assertTrue(any(addr == 0x12B for addr, _, _ in sends))

  def test_active_state_parser_and_controller(self):
    cp = gateway_cp()
    ci = CarInterface(cp)
    packer = CANPacker(DBC[MODEL][Bus.pt])
    pt, ext = active_frames(packer)
    stamp = 1_000_000_000
    ci.update([(stamp, pt + ext)])
    cs = ci.update([(stamp + 10_000_000, pt + ext)])
    self.assertFalse(cs.accFaulted)
    self.assertTrue(cs.stockAeb is False)
    self.assertFalse(ci.CS.gateway_acc_fault)
    self.assertAlmostEqual(cs.vEgo, 10., places=1)
    _, sends = ci.apply(make_cc(), stamp + 20_000_000)
    addresses = {addr for addr, _, _ in sends}
    self.assertIn(0x303, addresses)
    self.assertIn(0x14D, addresses)

  def test_stock_aeb_and_fcw_are_reported_and_inhibit_long_control(self):
    cp = gateway_cp()
    ci = CarInterface(cp)
    packer = CANPacker(DBC[MODEL][Bus.pt])
    pt, ext = active_frames(packer, awv_aeb=1, awv_fcw=1)
    stamp = 2_000_000_000
    ci.update([(stamp, pt + ext)])
    cs = ci.update([(stamp + 10_000_000, pt + ext)])
    self.assertTrue(cs.stockAeb)
    self.assertTrue(cs.stockFcw)

    _, sends = ci.apply(make_cc(accel=1.0), stamp + 20_000_000)
    acc = next(data for addr, data, _ in sends if addr == 0x14D)
    sigs = decode(MODEL, acc)
    self.assertNotIn(sigs["ACC_Status_ACC"], (mebcan.ACC_CTRL_ACTIVE, mebcan.ACC_CTRL_OVERRIDE))
    self.assertAlmostEqual(sigs["ACC_Sollbeschleunigung_02"], self.ccp.ACCEL_INACTIVE, places=2)
