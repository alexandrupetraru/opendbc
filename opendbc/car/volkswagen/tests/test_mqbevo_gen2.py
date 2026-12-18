"""MQB Evo Gen 2 (Audi RS3 2026, VW Tiguan Mk3) regression tests.

These cover the failure classes found while bringing up a camera-integrated Gen 2 car:
  * carstate touching a CAN message the car never transmits (the parser auto-subscribes every message
    it is asked for, and a message that never arrives makes canValid false -> "Unknown Vehicle Variant")
  * DBC signals defined outside their message
  * ICBM transmitting GRA_ACC_01 frames that echo back through the parser as driver input, and the
    frame content itself (only the buttons openpilot asserts may be set; panda inspects bits 13/16/19)
  * the Tiguan Mk3 platform entry and its VIN matching
"""
import unittest
from collections import defaultdict
from types import SimpleNamespace

from opendbc.can import CANPacker
from opendbc.can.dbc import DBC as DBCFile
from opendbc.car import Bus, gen_empty_fingerprint, structs
from opendbc.car.volkswagen import mebcan, mqbcan, pqcan
from opendbc.car.volkswagen.carstate import CarState
from opendbc.car.volkswagen.fingerprints import FW_VERSIONS
from opendbc.car.volkswagen.interface import CarInterface
from opendbc.car.volkswagen.mqbcan import volkswagen_mqb_meb_gen2_checksum
from opendbc.car.volkswagen.values import (CAR, DBC, FW_QUERY_CONFIG, WMI, VolkswagenFlags, NetworkLocation, CanBus,
                                           VolkswagenSafetyFlags,
                                           ICBM_OWN_BUTTON_ECHO_FRAMES)
from opendbc.sunnypilot.car.volkswagen.icbm import (IntelligentCruiseButtonManagementInterface, minimum_set_speed_kph,
                                                     ICBM_MIN_SET_SPEED_KPH_MQB_EVO_GEN2, coarse_step_lands,
                                                     down_press_may_undershoot, set_press_landing_kph, set_press_snaps)

ButtonType = structs.CarState.ButtonEvent.Type
SendButtonState = structs.IntelligentCruiseButtonManagement.SendButtonState
Ecu = structs.CarParams.Ecu

GEN2_PLATFORMS = tuple(p for p in CAR if p.config.flags & VolkswagenFlags.MQB_EVO_GEN2)

# Messages a camera-integrated MQB Evo Gen 2 car does not transmit, or that must only be read behind an
# explicit presence flag. Touching any of these unconditionally in carstate reproduces the canError.
GEN2_CAMERA_ABSENT_MESSAGES = {
  "SMLS_01",                          # stalk message, not present on Gen 2
  "EA_01", "EA_02",                   # Emergency Assist, only with STOCK_EA_PRESENT
  "VZE_04",                           # traffic sign recognition, only with STOCK_VZE_PRESENT
  "PSD_04", "PSD_05", "PSD_06",       # predictive route data, only with STOCK_PSD_PRESENT
  "KLR_01", "HCA_01", "HCA_03",       # capacitive wheel / stock HCA, only with their presence flags
  "Diagnose_01",
  "AWV_03", "ACC_18",                 # radar-side messages, not read when DISABLE_RADAR is set
  "Strukturen_01", "MEB_Distance_01", # radar objects, absent on Gen 2
}


def _gen2_car_params(platform, fingerprint=None, alpha_long=False):
  fingerprint = fingerprint if fingerprint is not None else gen_empty_fingerprint()
  CP = CarInterface.get_params(platform, fingerprint=fingerprint, car_fw=[], alpha_long=alpha_long, is_release=False, docs=False)
  CP_SP = CarInterface.get_params_sp(CP, platform, fingerprint=fingerprint, car_fw=[], alpha_long=alpha_long, is_release_sp=False, docs=False)
  CP_IC = CarInterface.get_params_ic(CP, platform, fingerprint=fingerprint, car_fw=[], alpha_long=alpha_long, is_release_sp=False, docs=False)
  return CP, CP_SP, CP_IC


class _RecordingVL(dict):
  """Mimics CANParser.vl: any message name resolves, and every access is recorded."""
  def __init__(self, seen: set, presets: dict):
    super().__init__()
    self.seen = seen
    self.presets = presets

  def __getitem__(self, msg):
    self.seen.add(msg)
    if msg not in self:
      values = defaultdict(float)
      values.update(self.presets.get(msg, {}))
      dict.__setitem__(self, msg, values)
    return dict.__getitem__(self, msg)


class _RecordingParser:
  def __init__(self, seen: set, presets: dict):
    self.vl = _RecordingVL(seen, presets)
    self.vl_all = defaultdict(lambda: defaultdict(list))


def _le_signal(dat: bytes, sig) -> int:
  assert sig.is_little_endian
  return (int.from_bytes(dat, "little") >> sig.start_bit) & ((1 << sig.size) - 1)


class TestGen2PlatformConfig(unittest.TestCase):
  def test_gen2_platforms_exist_and_use_gen2_dbc(self):
    assert CAR.AUDI_A3_MK4 in GEN2_PLATFORMS
    assert CAR.VOLKSWAGEN_TIGUAN_MK3 in GEN2_PLATFORMS
    for platform in GEN2_PLATFORMS:
      with self.subTest(platform=platform):
        assert platform.config.flags & VolkswagenFlags.MQB_EVO
        assert DBC[platform][Bus.pt] == "vw_mqbevo_2024_generated"

  def test_tiguan_mk3_vin_attributes(self):
    cfg = CAR.VOLKSWAGEN_TIGUAN_MK3.config
    assert cfg.chassis_codes == {"CT"}
    assert cfg.wmis == {WMI.VOLKSWAGEN_EUROPE_SUV}
    assert cfg.flags & VolkswagenFlags.CLUSTER_NO_TA_LANES
    assert 2.6 < cfg.specs.wheelbase < 2.75

  def test_vin_matching_selects_the_right_gen2_platform(self):
    # Fuzzy matching only needs the live radar FW to be *some* known Volkswagen radar; the VIN decides the platform.
    known_radar_fw = FW_VERSIONS[CAR.AUDI_A3_MK4][(Ecu.fwdRadar, 0x757, None)][0]
    live = {(0x757, None): [known_radar_fw]}
    assert FW_QUERY_CONFIG.match_fw_to_car_fuzzy(live, "WVGZZZCT6TW530140", FW_VERSIONS) == {str(CAR.VOLKSWAGEN_TIGUAN_MK3)}
    rs3_vin = f"{WMI.AUDI_EUROPE_MPV.value}ZZZGY6TA000001"
    assert FW_QUERY_CONFIG.match_fw_to_car_fuzzy(live, rs3_vin, FW_VERSIONS) == {str(CAR.AUDI_A3_MK4)}
    # Tiguan Mk2 chassis codes must not be captured by the Mk3 entry
    assert FW_QUERY_CONFIG.match_fw_to_car_fuzzy(live, "WVGZZZ5NZTW000001", FW_VERSIONS) == {str(CAR.VOLKSWAGEN_TIGUAN_MK2)}
    # an unknown radar never matches anything
    assert FW_QUERY_CONFIG.match_fw_to_car_fuzzy({(0x757, None): [b"\xf1\x87XXXXXXXXXX\xf1\x890000"]}, "WVGZZZCT6TW530140", FW_VERSIONS) == set()


class TestGen2Dbc(unittest.TestCase):
  def test_all_signals_fit_inside_their_message(self):
    for name in ("vw_mqbevo_2024_generated", "vw_mqbevo_generated", "vw_meb_2024_generated", "vw_meb_generated"):
      dbc = DBCFile(name)
      for msg in dbc.msgs.values():
        for sig in msg.sigs.values():
          with self.subTest(dbc=name, msg=msg.name, sig=sig.name):
            assert sig.msb < msg.size * 8, f"{name}: {msg.name}.{sig.name} msb {sig.msb} outside {msg.size}-byte message"

  def test_gen2_layout_matches_validated_capture(self):
    dbc = DBCFile("vw_mqbevo_2024_generated")
    esc50 = dbc.name_to_msg["ESC_50"].sigs
    assert esc50["Motion_State"].start_bit == 171 and esc50["Motion_State"].size == 2
    side = dbc.name_to_msg["MEB_Side_Assist_01"].sigs
    assert "Motion_State" not in side
    assert side["Standstill"].start_bit == 86 and side["Standstill"].size == 1
    # ACC_19 / GRA_ACC_01 keep the addresses the Gen 2 capture uses
    assert dbc.name_to_msg["ACC_19"].address == 768
    assert dbc.name_to_msg["GRA_ACC_01"].address == 299


class TestGen2CarStateMessageHygiene(unittest.TestCase):
  """A Gen 2 camera car must never be asked for a message it does not transmit."""

  def _run_update(self, platform, fingerprint=None):
    CP, CP_SP, CP_IC = _gen2_car_params(platform, fingerprint)
    assert CP.networkLocation == NetworkLocation.fwdCamera
    assert CP.flags & VolkswagenFlags.DISABLE_RADAR
    CS = CarState(CP, CP_SP, CP_IC)
    hca_ok = next(iter(CS.CCP.hca_status_values))
    presets = {
      "QFK_01": {"LatCon_HCA_Status": hca_ok},
      "Motor_51": {"TSK_Status": 2},
      "Motor_54": {"Engine_On": 1},
      "Airbag_02": {"AB_Gurtschloss_FA": 3},
    }
    seen = {Bus.pt: set(), Bus.cam: set(), Bus.alt: set()}
    parsers = {bus: _RecordingParser(seen[bus], presets) for bus in seen}
    for _ in range(3):
      CS.update(parsers)
    return CP, seen

  def test_no_absent_message_is_touched(self):
    gen2 = DBCFile("vw_mqbevo_2024_generated").name_to_msg
    for platform in GEN2_PLATFORMS:
      with self.subTest(platform=platform):
        _, seen = self._run_update(platform)
        touched = set().union(*seen.values())
        assert touched, "carstate read nothing"
        assert not touched & GEN2_CAMERA_ABSENT_MESSAGES, f"read absent message(s): {sorted(touched & GEN2_CAMERA_ABSENT_MESSAGES)}"
        unknown = {m for m in touched if m not in gen2}
        assert not unknown, f"read message(s) not in the Gen 2 DBC: {sorted(unknown)}"

  def test_optional_messages_are_read_only_when_present(self):
    fp = gen_empty_fingerprint()
    fp[2].update({0x1A4: 8, 0x1F0: 8, 0x12DD54A7: 32})  # EA_01, EA_02, VZE_04 on the camera bus
    fp[0][0x24C] = 16                                    # MEB_Side_Assist_01 -> HAS_BSM
    for platform in GEN2_PLATFORMS:
      with self.subTest(platform=platform):
        CP, seen = self._run_update(platform, fp)
        assert CP.flags & VolkswagenFlags.STOCK_EA_PRESENT and CP.flags & VolkswagenFlags.STOCK_VZE_PRESENT and CP.flags & VolkswagenFlags.HAS_BSM
        assert {"EA_01", "EA_02", "VZE_04"} <= seen[Bus.cam]
        assert "MEB_Side_Assist_01" in seen[Bus.pt]
        assert "SMLS_01" not in seen[Bus.pt]

  def test_parser_message_lists_omit_smls_01_on_gen2(self):
    for platform in GEN2_PLATFORMS:
      with self.subTest(platform=platform):
        CP, CP_SP, _ = _gen2_car_params(platform)
        parsers = CarState.get_can_parsers(CP, CP_SP)
        pt = parsers[Bus.pt]
        smls_addr = pt.dbc.name_to_msg["SMLS_01"].address
        assert smls_addr not in pt.addresses
        assert pt.dbc.name_to_msg["Blinkmodi_02"].address in pt.addresses
    # and it is still subscribed on Gen 1 Evo
    CP, CP_SP, _ = _gen2_car_params(CAR.VOLKSWAGEN_GOLF_MK8)
    pt = CarState.get_can_parsers(CP, CP_SP)[Bus.pt]
    assert pt.dbc.name_to_msg["SMLS_01"].address in pt.addresses


class TestGen2SpeedLimitsNeverTakeCarStateDown(unittest.TestCase):
  """The car's speed limits and map (PSD, sunnypilot's) raising leave no limit and no route ahead for that frame; the
  car interface carries on (steering, cruise) and the next frame tries again."""

  def _car_state(self):
    CP, CP_SP, CP_IC = _gen2_car_params(CAR.VOLKSWAGEN_TIGUAN_MK3)
    CS = CarState(CP, CP_SP, CP_IC)
    presets = {"QFK_01": {"LatCon_HCA_Status": next(iter(CS.CCP.hca_status_values))}, "Motor_51": {"TSK_Status": 2},
               "Motor_54": {"Engine_On": 1}, "Airbag_02": {"AB_Gurtschloss_FA": 3}}
    parsers = {bus: _RecordingParser(set(), presets) for bus in (Bus.pt, Bus.cam, Bus.alt)}
    return CS, parsers

  def test_a_raising_speed_limit_manager_is_contained(self):
    CS, parsers = self._car_state()
    ok = CS.update(parsers)
    assert not ok[1].routeAheadValid

    def boom(*args, **kwargs):
      raise ValueError("a bad PSD frame")
    for name in ("update", "get_route_ahead", "get_speed_limit_ahead"):
      with self.subTest(failing=name):
        CS, parsers = self._car_state()
        setattr(CS.speed_limit_mgr, name, boom)
        for _ in range(3):
          ret, ret_sp, ret_ic = CS.update(parsers)  # never raises
        assert CS.speed_limit_failures == 3
        assert ret_sp.speedLimit == 0. and ret_sp.speedLimitAhead == 0. and not ret_sp.routeAheadValid
        assert ret_ic.cruiseSpeedLimit == 0.
        assert ret.vEgo is not None  # the rest of the car's state is still there


class TestGen2StockLaneAssist(unittest.TestCase):
  """The car's own Lane Assist from the stock camera's LDW_02 lamps, as logged on the Tiguan Mk3: both lit while on and
  standing by (below ~60 km/h), green alone while active, yellow alone while it reacts to a line. Its request reaches
  the EPS over Ethernet on Gen 2, so openpilot can only warn about it."""

  @staticmethod
  def _flags(platform, green, yellow):
    CP, CP_SP, CP_IC = _gen2_car_params(platform)
    CS = CarState(CP, CP_SP, CP_IC)
    presets = {
      "QFK_01": {"LatCon_HCA_Status": next(iter(CS.CCP.hca_status_values))},
      "Motor_51": {"TSK_Status": 2},
      "Motor_54": {"Engine_On": 1},
      "Airbag_02": {"AB_Gurtschloss_FA": 3},
      "LDW_02": {"LDW_Status_LED_gruen": green, "LDW_Status_LED_gelb": yellow},
    }
    seen = {Bus.pt: set(), Bus.cam: set(), Bus.alt: set()}
    _, _, ret_ic = CS.update({bus: _RecordingParser(seen[bus], presets) for bus in seen})
    assert "LDW_02" in seen[Bus.cam]
    return ret_ic.stockLaneAssistActive, ret_ic.stockLaneAssistIntervening

  def test_lamps(self):
    cases = {(0, 0): (False, False), (1, 1): (False, False), (1, 0): (True, False), (0, 1): (True, True)}
    for platform in GEN2_PLATFORMS:
      for (green, yellow), expected in cases.items():
        with self.subTest(platform=platform, green=green, yellow=yellow):
          assert self._flags(platform, green, yellow) == expected

  def test_gen2_only(self):
    """Before Gen 2 the stock request goes over CAN, where the harness stops it: no warning there."""
    others = [p for p in CAR if p.config.flags & (VolkswagenFlags.MEB | VolkswagenFlags.MQB_EVO)
              and not p.config.flags & VolkswagenFlags.MQB_EVO_GEN2]
    assert others
    for platform in others[:3]:
      with self.subTest(platform=platform):
        CP, CP_SP, CP_IC = _gen2_car_params(platform)
        CS = CarState(CP, CP_SP, CP_IC)
        presets = {"LDW_02": {"LDW_Status_LED_gruen": 0, "LDW_Status_LED_gelb": 1}}
        seen = {Bus.pt: set(), Bus.cam: set(), Bus.alt: set()}
        _, _, ret_ic = CS.update({bus: _RecordingParser(seen[bus], presets) for bus in seen})
        assert not ret_ic.stockLaneAssistActive and not ret_ic.stockLaneAssistIntervening


class TestGraAccButtonFrame(unittest.TestCase):
  """Content of the GRA_ACC_01 frame openpilot transmits. Panda safety inspects bits 13, 16 and 19 only."""

  def setUp(self):
    self.dbc_name = DBC[CAR.AUDI_A3_MK4][Bus.pt]
    self.packer = CANPacker(self.dbc_name)
    self.msg = DBCFile(self.dbc_name).name_to_msg["GRA_ACC_01"]
    # a stock frame with every signal asserted, so anything we drop or clear is visible
    self.stock = {name: (1 << sig.size) - 1 for name, sig in self.msg.sigs.items()}
    self.stock["COUNTER"] = 7
    self.stock["CHECKSUM"] = 0
    self.config_signals = {s for s in self.msg.sigs if s not in ("CHECKSUM", "COUNTER", "GRA_Abbrechen", "GRA_Tip_Setzen",
                                                                  "GRA_Tip_Wiederaufnahme", "GRA_Tip_Hoch", "GRA_Tip_Runter",
                                                                  "GRA_Verstellung_Zeitluecke")}

  def _frame(self, module, **kwargs) -> bytes:
    return bytes(module.create_acc_buttons_control(self.packer, 0, self.stock, **kwargs)[1])

  def _decoded(self, dat: bytes) -> dict[str, int]:
    return {name: _le_signal(dat, sig) for name, sig in self.msg.sigs.items()}

  def test_meb_and_mqb_encoders_agree(self):
    for kwargs in ({"up": True}, {"down": True}, {"cancel": True}, {"resume": True}, {}):
      with self.subTest(kwargs=kwargs):
        assert self._frame(mebcan, **kwargs) == self._frame(mqbcan, **kwargs)

  def test_configuration_signals_pass_through_untouched(self):
    d = self._decoded(self._frame(mebcan, down=True))
    for name in self.config_signals:
      with self.subTest(signal=name):
        assert d[name] == self.stock[name], f"{name} was not carried through from the stock frame"
    assert d["COUNTER"] == (self.stock["COUNTER"] + 1) % 16

  def test_driver_input_bits_are_never_echoed(self):
    for kwargs in ({"up": True}, {"down": True}, {"cancel": True}, {}):
      with self.subTest(kwargs=kwargs):
        d = self._decoded(self._frame(mebcan, **kwargs))
        assert d["GRA_Tip_Hoch"] == 0 and d["GRA_Tip_Runter"] == 0 and d["GRA_Verstellung_Zeitluecke"] == 0

  def test_only_requested_buttons_are_asserted(self):
    cases = {
      "up":     {"GRA_Tip_Wiederaufnahme": 1, "GRA_Tip_Setzen": 0, "GRA_Abbrechen": 0},
      "down":   {"GRA_Tip_Wiederaufnahme": 0, "GRA_Tip_Setzen": 1, "GRA_Abbrechen": 0},
      "resume": {"GRA_Tip_Wiederaufnahme": 1, "GRA_Tip_Setzen": 0, "GRA_Abbrechen": 0},
      "cancel": {"GRA_Tip_Wiederaufnahme": 0, "GRA_Tip_Setzen": 0, "GRA_Abbrechen": 1},
    }
    for kw, expected in cases.items():
      with self.subTest(button=kw):
        d = self._decoded(self._frame(mebcan, **{kw: True}))
        for name, value in expected.items():
          assert d[name] == value, f"{kw}: {name}={d[name]}"
    d = self._decoded(self._frame(mebcan))
    assert d["GRA_Tip_Wiederaufnahme"] == 0 and d["GRA_Tip_Setzen"] == 0 and d["GRA_Abbrechen"] == 0

  def test_panda_safety_bits(self):
    # byte 2 & 0x9 -> Setzen (bit 16) | Wiederaufnahme (bit 19); byte 1 & 0x20 -> Abbrechen (bit 13)
    assert self._frame(mebcan, down=True)[2] & 0x9 == 0x1
    assert self._frame(mebcan, up=True)[2] & 0x9 == 0x8
    assert self._frame(mebcan)[2] & 0x9 == 0x0
    assert self._frame(mebcan, cancel=True)[1] & 0x20 == 0x20
    assert self._frame(mebcan, down=True)[1] & 0x20 == 0x0
    # bits 17/18 (Hoch/Runter) are never set, even though the stock frame had them asserted
    for kwargs in ({"up": True}, {"down": True}, {"cancel": True}):
      assert self._frame(mebcan, **kwargs)[2] & 0x6 == 0

  def test_checksum_is_valid(self):
    dat = bytearray(self._frame(mebcan, down=True))
    assert volkswagen_mqb_meb_gen2_checksum(self.msg.address, self.msg.sigs["CHECKSUM"], dat) == dat[0]


class TestIcbmInterface(unittest.TestCase):
  def test_dispatch_by_platform_flags(self):
    for flags, expected in ((VolkswagenFlags.MQB_EVO, mebcan), (VolkswagenFlags.MQB_EVO | VolkswagenFlags.MQB_EVO_GEN2, mebcan),
                            (VolkswagenFlags.MEB, mebcan), (VolkswagenFlags.PQ, pqcan), (0, mqbcan)):
      with self.subTest(flags=flags):
        icbm = IntelligentCruiseButtonManagementInterface(SimpleNamespace(flags=flags), None)
        assert icbm.CCS is expected

  def _setup(self, enabled=True):
    dbc_name = DBC[CAR.AUDI_A3_MK4][Bus.pt]
    packer = CANPacker(dbc_name)
    msg = DBCFile(dbc_name).name_to_msg["GRA_ACC_01"]
    stock = {name: 0 for name in msg.sigs}
    stock.update({"COUNTER": 3, "GRA_Hauptschalter": 1, "GRA_Typ468": 2})
    CS = SimpleNamespace(out=SimpleNamespace(cruiseState=SimpleNamespace(enabled=enabled)), gra_stock_values=stock, own_button_frames_left=0)
    icbm = IntelligentCruiseButtonManagementInterface(SimpleNamespace(flags=VolkswagenFlags.MQB_EVO | VolkswagenFlags.MQB_EVO_GEN2), None)
    return icbm, CS, packer, msg

  @staticmethod
  def _cc_sp(button):
    return SimpleNamespace(intelligentCruiseButtonManagement=SimpleNamespace(sendButton=button))

  def test_transmits_and_marks_frame_as_own(self):
    icbm, CS, packer, msg = self._setup()
    sends = icbm.update(self._cc_sp(SendButtonState.decrease), CS, packer, 100, 0)
    assert len(sends) == 1 and sends[0][0] == msg.address
    assert CS.own_button_frames_left == ICBM_OWN_BUTTON_ECHO_FRAMES
    assert _le_signal(bytes(sends[0][1]), msg.sigs["GRA_Tip_Setzen"]) == 1

  def test_rate_limited_to_one_press_per_200ms(self):
    icbm, CS, packer, _ = self._setup()
    assert len(icbm.update(self._cc_sp(SendButtonState.increase), CS, packer, 100, 0)) == 1
    assert icbm.update(self._cc_sp(SendButtonState.increase), CS, packer, 110, 0) == []
    assert len(icbm.update(self._cc_sp(SendButtonState.increase), CS, packer, 121, 0)) == 1

  def test_never_transmits_when_idle_or_cruise_off(self):
    icbm, CS, packer, _ = self._setup()
    assert icbm.update(self._cc_sp(SendButtonState.none), CS, packer, 100, 0) == []
    assert CS.own_button_frames_left == 0
    icbm, CS, packer, _ = self._setup(enabled=False)
    assert icbm.update(self._cc_sp(SendButtonState.decrease), CS, packer, 100, 0) == []
    assert CS.own_button_frames_left == 0


# What a car may do with one rocker tap openpilot sends, from set speed c: the expected behaviour first, then the ways a
# real ECU might differ, which fast steps must survive without passing the target the dangerous way (up).
def _multiple(c, up):
  return (c // 10 + 1) * 10 if up else ((c - 1) // 10) * 10


CAR_TAPS = {
  "multiple": lambda c, up: _multiple(c, up),        # what a driver's tap did on this Tiguan
  "relative": lambda c, up: c + (10 if up else -10),
  "stage1": lambda c, up: c + (1 if up else -1),       # a first-stage press
  "ignore": lambda c, up: c,                           # nothing (or a gap change)
  "double": lambda c, up: _multiple(_multiple(c, up), up),
  "jump20": lambda c, up: c + (20 if up else -20),
  "wrong": lambda c, up: c + (-10 if up else 10),
}


class FastStepCar:
  """A car's set speed answering the interface's frames: a rocker tap after `latency` frames (varied, it is the
  unknown), SET / RES (1 km/h) after FINE_LATENCY as ICBM's presses already do on this car."""
  FINE_LATENCY = 5

  def __init__(self, set_kph, tap="multiple", latency=5, min_set=20, max_set=210, second_after=None):
    """second_after: frames after the first answer a tap is answered again (a car that actions it twice, late)."""
    self.set_kph, self.tap, self.latency, self.min_set, self.max_set = set_kph, CAR_TAPS[tap], latency, min_set, max_set
    self.second_after = second_after
    self.queue = []
    self.coarse = self.fine = 0

  def receive(self, frame, dat):
    b = dat[2]
    if b & 0x2 or b & 0x4:
      self.queue.append((frame + self.latency, "coarse", bool(b & 0x2)))
      if self.second_after is not None:
        self.queue.append((frame + self.latency + self.second_after, "coarse", bool(b & 0x2)))
      self.coarse += 1
    elif b & 0x1 or b & 0x8:
      self.queue.append((frame + self.FINE_LATENCY, "fine", bool(b & 0x8)))
      self.fine += 1

  def step(self, frame):
    for item in [q for q in self.queue if q[0] <= frame]:
      self.queue.remove(item)
      _, kind, up = item
      new = self.tap(self.set_kph, up) if kind == "coarse" else self.set_kph + (1 if up else -1)
      self.set_kph = int(min(max(new, self.min_set), self.max_set))


class TestIcbmFastSteps(unittest.TestCase):
  """SCC-L fast steps, the VW interface against a car model: every start and target, and the ways a car may answer."""

  @classmethod
  def setUpClass(cls):
    dbc_name = DBC[CAR.AUDI_A3_MK4][Bus.pt]
    cls.packer = CANPacker(dbc_name)
    cls.msg = DBCFile(dbc_name).name_to_msg["GRA_ACC_01"]

  def setUp(self):
    stock = {name: 0 for name in self.msg.sigs}
    stock.update({"COUNTER": 3, "GRA_Hauptschalter": 1, "GRA_Typ468": 2})
    self.cruise = SimpleNamespace(enabled=True, speedCluster=87 / 3.6)
    self.CS = SimpleNamespace(out=SimpleNamespace(cruiseState=self.cruise), gra_stock_values=stock,
                              own_button_frames_left=0, own_coarse_frames_left=0)
    self.icbm = self._interface()

  @staticmethod
  def _interface():
    return IntelligentCruiseButtonManagementInterface(SimpleNamespace(flags=VolkswagenFlags.MQB_EVO | VolkswagenFlags.MQB_EVO_GEN2), None)

  def _send(self, button, target_kph, frame):
    cc_sp = SimpleNamespace(intelligentCruiseButtonManagement=SimpleNamespace(sendButton=button, vTarget=target_kph))
    sends = self.icbm.update(cc_sp, self.CS, self.packer, frame, 0)
    if not sends:
      return None
    d = bytes(sends[0][1])
    return {s: _le_signal(d, self.msg.sigs[s]) for s in ("GRA_Tip_Hoch", "GRA_Tip_Runter", "GRA_Tip_Setzen", "GRA_Tip_Wiederaufnahme")}

  def drive(self, start, target, tap="multiple", latency=5, coarse=True, seconds=60., min_set=20, second_after=None):
    """ICBM's requests (as it makes them: toward the target, fast steps allowed) against a car; the trace of set speeds."""
    icbm = self._interface()
    car_ = FastStepCar(start, tap, latency, min_set=min_set, second_after=second_after)
    trace = [start]
    for frame in range(100, 100 + int(seconds * 100)):
      car_.step(frame)
      self.cruise.speedCluster = car_.set_kph / 3.6
      if car_.set_kph == target:
        button = SendButtonState.none
      elif car_.set_kph < target:
        button = SendButtonState.increaseCoarse if coarse else SendButtonState.increase
      else:
        button = SendButtonState.decreaseCoarse if coarse else SendButtonState.decrease
      cc_sp = SimpleNamespace(intelligentCruiseButtonManagement=SimpleNamespace(sendButton=button, vTarget=target))
      for _, dat, _ in icbm.update(cc_sp, self.CS, self.packer, frame, 0):
        car_.receive(frame, bytes(dat))
      trace.append(car_.set_kph)
      if car_.set_kph == target and not car_.queue and icbm.coarse_pending is None and frame > 100 + 300:
        break
    return trace, car_, icbm

  def test_the_step_rule_never_passes_the_target_whatever_the_car_does(self):
    # exhaustive: every set speed and target, both directions, every way a car may answer a tap
    for min_set in (20, 30):
      for c in range(251):
        for t in range(251):
          for up in (True, False):
            if not coarse_step_lands(c, t, up, min_set):
              continue
            for name in ("multiple", "relative", "stage1", "ignore"):
              once = CAR_TAPS[name](c, up)
              if up:
                twice = CAR_TAPS[name](once, up)
                assert c < once <= t or name == "ignore", (name, c, t)
                assert twice <= t, (name, c, t)  # even applied twice
              else:
                assert t <= once < c or name == "ignore", (name, c, t)
                assert once >= min_set, (name, c, t, min_set)

  def test_every_start_and_target_lands_exactly_without_passing_it(self):
    for start in range(20, 151):
      for target in range(20, 151, 1 if start % 10 in (0, 3, 7) else 9):
        trace, car_, icbm = self.drive(start, target, seconds=40.)
        assert trace[-1] == target, (start, target, trace[-1])
        if target >= start:
          assert max(trace) <= target, (start, target)
        else:
          assert min(trace) >= target, (start, target)
        assert not icbm.coarse_disabled, (start, target)

  def test_fast_steps_are_faster_and_never_slower(self):
    for start, target in ((87, 52), (130, 80), (50, 90), (60, 50), (55, 52)):
      fast, car_fast, _ = self.drive(start, target)
      slow, car_slow, _ = self.drive(start, target, coarse=False)
      t_fast = next(i for i, v in enumerate(fast) if v == target)
      t_slow = next(i for i, v in enumerate(slow) if v == target)
      assert t_fast <= t_slow, (start, target, t_fast, t_slow)
      if abs(start - target) >= 30:
        # down is where it matters (a bend); up waits out a second answer after each step, so it gains less
        assert car_fast.coarse > 0 and t_fast < t_slow * (0.6 if target < start else 0.75), (start, target, t_fast, t_slow)

  def test_any_car_answer_never_passes_the_target_going_up(self):
    for tap in CAR_TAPS:
      for latency in (2, 5, 40, 80):
        for start, target in ((20, 130), (52, 70), (60, 80), (45, 66), (87, 99), (100, 120)):
          with self.subTest(tap=tap, latency=latency, start=start, target=target):
            trace, car_, icbm = self.drive(start, target, tap=tap, latency=latency)
            assert max(trace) <= target, (max(trace), trace[:50])
            assert trace[-1] == target

  def test_any_car_answer_lands_going_down_never_under_the_floor(self):
    for tap in CAR_TAPS:
      for latency in (2, 5, 40, 80):
        for start, target in ((130, 20), (87, 52), (70, 60), (62, 50), (99, 87), (40, 21)):
          with self.subTest(tap=tap, latency=latency, start=start, target=target):
            trace, car_, icbm = self.drive(start, target, tap=tap, latency=latency)
            assert min(trace) >= 20
            assert trace[-1] == target
            if tap in ("multiple", "relative", "stage1", "ignore") and latency * 0.01 < 0.3:
              assert min(trace) >= target  # a car answering as a tap may, in time: never under the target either
            else:
              # a late or odd answer (a car stepping 20) may land lower, on top of 1 km/h presses: slower, never faster
              assert min(trace) >= target - 15

  def test_a_wrong_answer_turns_fast_steps_off_for_the_drive(self):
    for tap in ("double", "jump20", "wrong"):
      with self.subTest(tap=tap):
        trace, car_, icbm = self.drive(87, 40, tap=tap)
        assert icbm.coarse_disabled and car_.coarse == 1
        assert trace[-1] == 40

  def test_steps_that_never_show_turn_fast_steps_off(self):
    trace, car_, icbm = self.drive(130, 40, tap="ignore", seconds=60.)
    assert icbm.coarse_disabled and car_.coarse == 2 and trace[-1] == 40

  def test_a_late_step_is_never_taken_twice(self):
    # the car shows a step only after 0.8 s: one step, no second one for a while, and it lands (lower is the safe side)
    trace, car_, icbm = self.drive(90, 50, latency=80)
    assert trace[-1] == 50 and min(trace) >= 40 and car_.coarse == 1
    # going up the same car never passes the target
    trace, car_, icbm = self.drive(50, 90, latency=80)
    assert trace[-1] == 90 and max(trace) <= 90

  def test_plain_presses_are_sent_exactly_as_before(self):
    # with no fast step requested the interface is the original one: same frames, same frames' timing
    import random
    rng = random.Random(7)

    def original(state, button, enabled, frame):
      up, down = button == SendButtonState.increase, button == SendButtonState.decrease
      if enabled and (up or down) and (frame - state["last"]) * 0.01 > 0.2:
        state["last"] = frame
        return mebcan.create_acc_buttons_control(self.packer, 0, self.CS.gra_stock_values, up=up, down=down)
      return None

    state = {"last": 0}
    button = SendButtonState.none
    for frame in range(100, 20000):
      if frame % 37 == 0:
        button = rng.choice([SendButtonState.none, SendButtonState.increase, SendButtonState.decrease])
        self.cruise.enabled = rng.random() > 0.2
        self.cruise.speedCluster = rng.uniform(5, 50)
      cc_sp = SimpleNamespace(intelligentCruiseButtonManagement=SimpleNamespace(sendButton=button, vTarget=rng.uniform(0, 200)))
      new = self.icbm.update(cc_sp, self.CS, self.packer, frame, 0)
      ref = original(state, button, self.cruise.enabled, frame)
      assert (new[0] if new else None) == ref, frame

  def test_a_tap_answered_twice_late_never_passes_the_target_going_up(self):
    # review finding: a car that actions each tap a second time 0.3-0.8 s later
    for second_after in (30, 50, 80):
      for start, target in ((50, 120), (40, 90), (60, 85), (20, 70)):
        with self.subTest(second_after=second_after, start=start, target=target):
          trace, car_, icbm = self.drive(start, target, tap="relative", second_after=second_after, seconds=60.)
          assert max(trace) <= target, (max(trace), target)
          assert icbm.coarse_disabled  # the second answer gives the car away

  def test_a_tap_landing_seconds_late_never_passes_the_target_going_up(self):
    for latency in (400, 500, 700):
      for tap in ("relative", "multiple"):
        for start, target in ((50, 70), (60, 80), (40, 61)):
          with self.subTest(latency=latency, tap=tap, start=start, target=target):
            trace, car_, icbm = self.drive(start, target, tap=tap, latency=latency, seconds=60.)
            assert max(trace) <= target, (max(trace), target)

  def test_a_car_ignoring_taps_still_lowers_as_fast_as_without_fast_steps(self):
    # review finding: an unshown down tap must not hold up the 1 km/h presses down (a bend is coming)
    for start, target in ((87, 52), (100, 60), (80, 45)):
      ignored, _, _ = self.drive(start, target, tap="ignore", seconds=30.)
      plain, _, _ = self.drive(start, target, coarse=False, seconds=30.)
      t_ignored = next(i for i, v in enumerate(ignored) if v <= target)
      t_plain = next(i for i, v in enumerate(plain) if v <= target)
      assert t_ignored <= t_plain + 35, (start, target, t_ignored, t_plain)  # the one 0.3 s wait for an answer

  def test_braking_with_a_step_pending_is_not_counted_against_the_car(self):
    icbm = self._interface()
    for brake in range(3):
      self.cruise.enabled = True
      self.cruise.speedCluster = 90 / 3.6
      cc = SimpleNamespace(intelligentCruiseButtonManagement=SimpleNamespace(sendButton=SendButtonState.decreaseCoarse, vTarget=60))
      frame = 1000 * (brake + 1)
      assert icbm.update(cc, self.CS, self.packer, frame, 0)
      self.cruise.enabled = False  # the driver brakes: the ACC cancels before the car shows the step
      for f in range(1, 200):
        icbm.update(cc, self.CS, self.packer, frame + f, 0)
    assert icbm.coarse_unshown == 0 and not icbm.coarse_disabled

  def test_no_up_step_toward_a_target_that_just_changed(self):
    icbm = self._interface()
    self.cruise.speedCluster = 50 / 3.6
    sent = []
    for frame in range(100, 140):
      target = 80 if frame < 135 else 75 + (frame % 3)  # settled, then flickering
      cc = SimpleNamespace(intelligentCruiseButtonManagement=SimpleNamespace(sendButton=SendButtonState.increaseCoarse, vTarget=target))
      for _, dat, _ in icbm.update(cc, self.CS, self.packer, frame, 0):
        sent.append((frame, bytes(dat)[2] & 0x2))
    assert sent and all(rocker == 0 for f, rocker in sent if f < 100 + 10), sent  # the first 0.1 s: 1 km/h only

  def test_presses_on_every_vw_encoder(self):
    # review finding: plain presses passed the fast-step arguments to the MQB / PQ builders (TypeError on every press,
    # SCC-L on or off). Every call must fit the builder it goes to; only MEB / MQB Evo ever get a rocker tap.
    import inspect
    for flags in (0, VolkswagenFlags.PQ, VolkswagenFlags.MQB_EVO | VolkswagenFlags.MQB_EVO_GEN2, VolkswagenFlags.MEB):
      for button in (SendButtonState.increase, SendButtonState.decrease, SendButtonState.increaseCoarse, SendButtonState.decreaseCoarse):
        with self.subTest(flags=flags, button=button):
          icbm = IntelligentCruiseButtonManagementInterface(SimpleNamespace(flags=flags), None)
          real = icbm.CCS.create_acc_buttons_control
          calls = []

          def builder(*args, real=real, calls=calls, **kwargs):
            inspect.signature(real).bind(*args, **kwargs)  # raises TypeError like the real call would
            calls.append(kwargs)
            return (0x12B, b"\x00" * 8, 0)
          icbm.CCS = SimpleNamespace(create_acc_buttons_control=builder, __name__=icbm.CCS.__name__) if icbm.CCS is not mebcan else icbm.CCS
          if icbm.CCS is mebcan:
            continue
          self.cruise.speedCluster = 87 / 3.6
          cc = SimpleNamespace(intelligentCruiseButtonManagement=SimpleNamespace(sendButton=button, vTarget=52))
          assert len(icbm.update(cc, self.CS, self.packer, 100, 0)) == 1
          assert not calls[0].get("coarse_up") and not calls[0].get("coarse_down")

  def test_our_rocker_tap_is_a_first_stage_tap(self):
    if "GRA_Tip_Stufe_2" not in self.msg.sigs:
      return
    self.CS.gra_stock_values["GRA_Tip_Stufe_2"] = 1  # the driver's hand on the second stage
    try:
      bits = bytes(mebcan.create_acc_buttons_control(self.packer, 0, self.CS.gra_stock_values, coarse_down=True)[1])
      assert _le_signal(bits, self.msg.sigs["GRA_Tip_Stufe_2"]) == 0
      plain = bytes(mebcan.create_acc_buttons_control(self.packer, 0, self.CS.gra_stock_values, down=True)[1])
      assert _le_signal(plain, self.msg.sigs["GRA_Tip_Stufe_2"]) == 1  # plain presses carry the stock frame as before
    finally:
      self.CS.gra_stock_values["GRA_Tip_Stufe_2"] = 0

  def test_rocker_bits_only_on_fast_steps(self):
    bits = self._send(SendButtonState.decreaseCoarse, 52, 100)
    assert bits == {"GRA_Tip_Hoch": 0, "GRA_Tip_Runter": 1, "GRA_Tip_Setzen": 0, "GRA_Tip_Wiederaufnahme": 0}
    assert self.CS.own_coarse_frames_left == ICBM_OWN_BUTTON_ECHO_FRAMES
    for button, frame in ((SendButtonState.decrease, 1000), (SendButtonState.increase, 2000)):
      self.icbm = self._interface()
      self.CS.own_coarse_frames_left = 0
      self.cruise.speedCluster = 87 / 3.6
      bits = self._send(button, 52, frame)
      assert bits["GRA_Tip_Hoch"] == 0 and bits["GRA_Tip_Runter"] == 0
      assert self.CS.own_coarse_frames_left == 0

  def test_no_fast_step_on_other_encoders_or_with_cruise_off(self):
    for flags in (0, VolkswagenFlags.PQ):
      icbm = IntelligentCruiseButtonManagementInterface(SimpleNamespace(flags=flags), None)
      assert icbm.CCS is not mebcan
    self.cruise.enabled = False
    assert self._send(SendButtonState.decreaseCoarse, 52, 100) is None
    assert self.CS.own_coarse_frames_left == 0


class TestIcbmSetPressSnap(unittest.TestCase):
  """Gen 2's ACC answers a down press (SET or the rocker) far over the car's speed with the car's speed, not a step.
  Fitted on the owner's logged presses; on 2026-12-06 it took the set speed 11-12 km/h under what SCC-L asked for."""

  def test_only_where_measured(self):
    assert set_press_snaps(SimpleNamespace(flags=VolkswagenFlags.MQB_EVO | VolkswagenFlags.MQB_EVO_GEN2))
    assert not set_press_snaps(SimpleNamespace(flags=VolkswagenFlags.MQB_EVO))
    assert not set_press_snaps(SimpleNamespace(flags=0)) and not set_press_snaps(None)

  def test_the_logged_landings(self):
    # (car's speed, where the set speed landed) from the owner's drives
    for v, landed in ((30.2, 32), (42.8, 45), (47.3, 50), (50.1, 52), (56.5, 59), (68.6, 72), (74.5, 78), (38.4, 40)):
      assert abs(set_press_landing_kph(v) - landed) <= 1.0, (v, landed, set_press_landing_kph(v))

  def test_waits_only_where_a_press_may_land_under_the_target(self):
    assert down_press_may_undershoot(70, 57, 43)      # 2026-12-06: it landed at 45
    assert down_press_may_undershoot(70, 43, 30)      # a bend hold's 43: it landed at 32
    assert not down_press_may_undershoot(70, 40, 50)  # a slowdown under the car's speed: the fast way down
    assert not down_press_may_undershoot(52, 51, 49)  # close to the car's speed: a step
    assert not down_press_may_undershoot(70, 57, 55)  # the car's speed has come up: it lands at 57.6

  def _interface_and_cs(self):
    dbc_name = DBC[CAR.AUDI_A3_MK4][Bus.pt]
    packer, msg = CANPacker(dbc_name), DBCFile(dbc_name).name_to_msg["GRA_ACC_01"]
    stock = {name: 0 for name in msg.sigs}
    stock.update({"COUNTER": 3, "GRA_Hauptschalter": 1, "GRA_Typ468": 2})
    cruise = SimpleNamespace(enabled=True, speedCluster=90 / 3.6)
    CS = SimpleNamespace(out=SimpleNamespace(cruiseState=cruise, vEgo=68.6 / 3.6), gra_stock_values=stock,
                         own_button_frames_left=0, own_coarse_frames_left=0)
    icbm = IntelligentCruiseButtonManagementInterface(SimpleNamespace(flags=VolkswagenFlags.MQB_EVO | VolkswagenFlags.MQB_EVO_GEN2), None)
    return icbm, CS, cruise, packer

  def _step_answered_with(self, landed_kph, with_speed=True, fine_presses_first=False):
    icbm, CS, cruise, packer = self._interface_and_cs()
    if not with_speed:
      del CS.out.vEgo
    cc_sp = SimpleNamespace(intelligentCruiseButtonManagement=SimpleNamespace(sendButton=SendButtonState.decreaseCoarse, vTarget=50))
    assert icbm.update(cc_sp, CS, packer, 100, 0) and icbm.coarse_pending is not None
    frame = 101
    if fine_presses_first:
      # no answer yet: after COARSE_DOWN_WAIT_S the 1 km/h presses down carry on (the car answers late)
      down = SimpleNamespace(intelligentCruiseButtonManagement=SimpleNamespace(sendButton=SendButtonState.decrease, vTarget=50))
      for frame in range(101, 160):
        icbm.update(down, CS, packer, frame, 0)
        if icbm.coarse_pending is not None and icbm.coarse_pending[3] == 2:
          break  # the car answers now, the step and both presses at once
      assert icbm.coarse_pending is not None and icbm.coarse_pending[3] == 2, icbm.coarse_pending
    cruise.speedCluster = landed_kph / 3.6
    idle = SimpleNamespace(intelligentCruiseButtonManagement=SimpleNamespace(sendButton=SendButtonState.none, vTarget=50))
    for f in range(frame + 1, frame + 100):
      icbm.update(idle, CS, packer, f, 0)
    return icbm

  def test_a_fast_step_answered_with_the_cars_speed_keeps_fast_steps_on(self):
    # logged on drive a9: 90 -> 72 at 68.6 km/h
    icbm = self._step_answered_with(72)
    assert icbm.coarse_pending is None and not icbm.coarse_disabled
    # a jump that is neither a step nor the car's speed still turns them off
    assert self._step_answered_with(60).coarse_disabled
    # and without the car's speed known, as before
    assert self._step_answered_with(72, with_speed=False).coarse_disabled

  def test_a_late_answer_after_our_1_km_h_presses_keeps_fast_steps_on(self):
    # review finding: those presses, also far over the car's speed, land on the car's speed too, not 1 km/h lower each
    icbm = self._step_answered_with(72, fine_presses_first=True)
    assert icbm.coarse_pending is None and not icbm.coarse_disabled


class TestGatewayHarness(unittest.TestCase):
  """The owner's harness at the gateway (VolkswagenGatewayHarness): CAN0 the gateway's end of the cut ADAS CAN, CAN2 the
  radar and camera. The fingerprint cannot tell it from the camera harness, so the setting decides."""

  @staticmethod
  def _with(setting: str, alpha_long: bool):
    from opendbc.sunnypilot.car.interfaces import setup_interfaces
    fp = gen_empty_fingerprint()
    for addr in (0x3C0, 0xFC, 0xFD, 0x13D, 0x14D, 0x300, 0x303):  # gateway side and radar/camera, all seen on 0 and 2
      fp[0][addr] = 8
      fp[2][addr] = 8
    CP, CP_SP, _ = _gen2_car_params(CAR.VOLKSWAGEN_TIGUAN_MK3, fp, alpha_long=alpha_long)
    setup_interfaces(CarInterface, CP, CP_SP, [{"VolkswagenGatewayHarness": setting}])
    return CP

  def test_off_it_stays_the_camera_harness(self):
    for alpha_long in (False, True):
      CP = self._with("0", alpha_long)
      assert CP.networkLocation == NetworkLocation.fwdCamera
      assert CanBus(CP).ext == 0
      assert bool(CP.flags & VolkswagenFlags.DISABLE_RADAR) == True  # noqa: E712  (the camera harness switches the radar off)

  def test_on_the_radar_is_on_the_car_side_and_stays_on(self):
    for alpha_long in (False, True):
      CP = self._with("1", alpha_long)
      assert CP.networkLocation == NetworkLocation.gateway
      assert (CanBus(CP).pt, CanBus(CP).ext, CanBus(CP).cam) == (0, 2, 2)
      assert not CP.flags & VolkswagenFlags.DISABLE_RADAR
      assert not CP.safetyConfigs[-1].safetyParam & VolkswagenSafetyFlags.DISABLE_RADAR.value
      assert CP.safetyConfigs[-1].safetyModel == structs.CarParams.SafetyModel.volkswagenMqbEvo
      assert CP.alphaLongitudinalAvailable and CP.radarUnavailable
      assert CP.openpilotLongitudinalControl == alpha_long
      assert bool(CP.safetyConfigs[-1].safetyParam & VolkswagenSafetyFlags.LONG_CONTROL.value) == alpha_long
      assert CP.pcmCruise == (not alpha_long)

  def test_on_the_car_state_reads_the_radar_from_can2(self):
    CP = self._with("1", True)
    parsers = CarState.get_can_parsers(CP, None)
    assert parsers[Bus.pt].bus == 0 and parsers[Bus.cam].bus == 2

  def test_on_each_message_is_read_from_the_side_it_arrives_on(self):
    # The owner's car on the gateway harness, 2026-12-11: CAN0 had the gateway's messages and the side radar
    # (MEB_Side_Assist_01, 0x24C), CAN2 only the front radar and camera. Reading the side radar from CAN2 gave canError.
    from opendbc.sunnypilot.car.interfaces import setup_interfaces
    fp = gen_empty_fingerprint()
    fp[0][0x24C] = 8
    for alpha_long in (False, True):
      with self.subTest(alpha_long=alpha_long):
        CP, CP_SP, CP_IC = _gen2_car_params(CAR.VOLKSWAGEN_TIGUAN_MK3, fp, alpha_long=alpha_long)
        setup_interfaces(CarInterface, CP, CP_SP, [{"VolkswagenGatewayHarness": "1"}])
        assert CP.flags & VolkswagenFlags.HAS_BSM and CP.networkLocation == NetworkLocation.gateway
        CS = CarState(CP, CP_SP, CP_IC)
        presets = {"QFK_01": {"LatCon_HCA_Status": next(iter(CS.CCP.hca_status_values))}, "Motor_51": {"TSK_Status": 2},
                   "Motor_54": {"Engine_On": 1}, "Airbag_02": {"AB_Gurtschloss_FA": 3}}
        seen = {Bus.pt: set(), Bus.cam: set(), Bus.alt: set()}
        for _ in range(3):
          CS.update({bus: _RecordingParser(seen[bus], presets) for bus in seen})
        on_can2 = {"ACC_18", "ACC_19", "AWV_03", "LDW_02", "TA_01", "EA_01", "EA_02", "VZE_04"}
        assert "MEB_Side_Assist_01" in seen[Bus.pt]
        assert seen[Bus.cam] <= on_can2, seen[Bus.cam] - on_can2
        assert not seen[Bus.pt] & on_can2, seen[Bus.pt] & on_can2

  def test_tiguan_uses_vmm_hold_not_esp_21(self):
    from opendbc.sunnypilot.car.interfaces import setup_interfaces
    CP, CP_SP, CP_IC = _gen2_car_params(CAR.VOLKSWAGEN_TIGUAN_MK3, alpha_long=True)
    setup_interfaces(CarInterface, CP, CP_SP, [{"VolkswagenGatewayHarness": "1"}])
    CS = CarState(CP, CP_SP, CP_IC)
    presets = {"QFK_01": {"LatCon_HCA_Status": next(iter(CS.CCP.hca_status_values))}, "Motor_51": {"TSK_Status": 2},
               "Motor_54": {"Engine_On": 1}, "Airbag_02": {"AB_Gurtschloss_FA": 3}, "ESC_50": {"Motion_State": 3},
               "VMM_02": {"ESP_Hold": 0}, "ESP_21": {"ESP_Haltebestaetigung": 1}}
    parsers = {bus: _RecordingParser(set(), presets) for bus in (Bus.pt, Bus.cam, Bus.alt)}
    CS.update(parsers)
    assert CS.esp_standstill and not CS.esp_hold_confirmation

    parsers[Bus.pt].vl["VMM_02"]["ESP_Hold"] = 1
    parsers[Bus.pt].vl["ESP_21"]["ESP_Haltebestaetigung"] = 0
    CS.update(parsers)
    assert CS.esp_hold_confirmation


class TestGen2RadarConstants(unittest.TestCase):
  """The owner's Tiguan Mk3 on the gateway harness, 2026-12-11 (route e7)."""

  @staticmethod
  def _decode(platform, dat):
    msg = DBCFile(DBC[platform][Bus.pt]).name_to_msg["ACC_18"]
    v = int.from_bytes(dat, "little")
    return {n: ((v >> s.start_bit) & ((1 << s.size) - 1)) * s.factor + s.offset for n, s in msg.sigs.items()}

  def test_acc_18_carries_what_the_radar_sends_in_every_state(self):
    # The radar sends these in every ACC state (225,000 frames over three drives). With the freewheel strategy at 0 the
    # car coasted from 16 to 4 km/h at -0.1 m/s^2 while openpilot asked for +0.2..+0.6 m/s^2.
    for platform in GEN2_PLATFORMS:
      CP = SimpleNamespace(carFingerprint=platform, flags=platform.config.flags)
      packer = CANPacker(DBC[platform][Bus.pt])
      for acc_enabled, status in ((True, mebcan.ACC_CTRL_ACTIVE), (True, mebcan.ACC_CTRL_OVERRIDE), (False, mebcan.ACC_CTRL_ENABLED)):
        with self.subTest(platform=platform, status=status):
          address, dat, _ = mebcan.create_acc_accel_control(packer, 0, CP, 2, acc_enabled, 0.7, 0.7, 0., 0., 0.4, status, 0,
                                                            False, False, False, 12.0, False)[0]
          sigs = self._decode(platform, dat)
          assert address == 0x14D
          assert (sigs["ACC_Freilaufstrategie_TSK"], sigs["Accel_Boost"], sigs["SET_ME_0x2FE"]) == (1, 62, 0x2FE)
          assert abs(sigs["ACC_Sollbeschleunigung_02"] - 0.4) < 0.01 and sigs["ACC_Status_ACC"] == status

  def test_a_radar_unavailable_flicker_is_no_cruise_fault(self):
    # AWV_Unavailable flickers for single frames in normal driving while the car's own ACC works on; with the radar on
    # (gateway harness) each flicker gave accFaulted, "Cruise Fault", and disengaged.
    from opendbc.sunnypilot.car.interfaces import setup_interfaces
    for alpha_long in (False, True):
      with self.subTest(alpha_long=alpha_long):
        CP, CP_SP, CP_IC = _gen2_car_params(CAR.VOLKSWAGEN_TIGUAN_MK3, alpha_long=alpha_long)
        setup_interfaces(CarInterface, CP, CP_SP, [{"VolkswagenGatewayHarness": "1"}])
        assert not CP.flags & VolkswagenFlags.DISABLE_RADAR
        CS = CarState(CP, CP_SP, CP_IC)
        presets = {"QFK_01": {"LatCon_HCA_Status": next(iter(CS.CCP.hca_status_values))}, "Motor_51": {"TSK_Status": 3},
                   "Motor_54": {"Engine_On": 1}, "Airbag_02": {"AB_Gurtschloss_FA": 3}, "AWV_03": {"AWV_Unavailable": 1}}
        seen = {Bus.pt: set(), Bus.cam: set(), Bus.alt: set()}
        for _ in range(5):
          ret, _, _ = CS.update({bus: _RecordingParser(seen[bus], presets) for bus in seen})
          assert not ret.accFaulted
        assert "AWV_03" in seen[Bus.cam]  # still read: stock FCW / AEB come from it

  def test_factory_radar_fault_with_healthy_drivetrain(self):
    from opendbc.sunnypilot.car.interfaces import setup_interfaces
    for alpha_long in (False, True):
      for gateway in (False, True):
        with self.subTest(alpha_long=alpha_long, gateway=gateway):
          CP, CP_SP, CP_IC = _gen2_car_params(CAR.VOLKSWAGEN_TIGUAN_MK3, alpha_long=alpha_long)
          setup_interfaces(CarInterface, CP, CP_SP, [{"VolkswagenGatewayHarness": str(int(gateway))}])
          CS = CarState(CP, CP_SP, CP_IC)
          presets = {"QFK_01": {"LatCon_HCA_Status": next(iter(CS.CCP.hca_status_values))}, "Motor_51": {"TSK_Status": 2},
                     "Motor_54": {"Engine_On": 1}, "Airbag_02": {"AB_Gurtschloss_FA": 3}}
          parsers = {bus: _RecordingParser(set(), presets) for bus in (Bus.pt, Bus.cam, Bus.alt)}
          # Never interpret a PT echo as the radar. Also cover multiple frames in one parser cycle.
          parsers[Bus.pt].vl["ACC_18"]["ACC_Status_ACC"] = 7
          for batch, fault in [([2], False), ([6], True), ([], True), ([2], False), ([6, 2], True), ([2], False),
                               ([7, 2], True), ([2], True)]:
            if batch:
              parsers[Bus.cam].vl["ACC_18"]["ACC_Status_ACC"] = batch[-1]
            parsers[Bus.cam].vl_all["ACC_18"] = {"ACC_Status_ACC": batch}
            ret, _, _ = CS.update(parsers)
            assert ret.accFaulted == (gateway and fault), batch

  def test_gateway_fault_inhibits_requests_and_buttons(self):
    from opendbc.car.volkswagen.carcontroller import CarController
    from opendbc.sunnypilot.car.interfaces import setup_interfaces
    for alpha in (True, False):
      for status in (6, 7):
        with self.subTest(alpha=alpha, status=status):
          CP, CP_SP, CP_IC = _gen2_car_params(CAR.VOLKSWAGEN_TIGUAN_MK3, alpha_long=alpha)
          setup_interfaces(CarInterface, CP, CP_SP, [{"VolkswagenGatewayHarness": "1"}])
          CS = CarState(CP, CP_SP, CP_IC)
          presets = {"QFK_01": {"LatCon_HCA_Status": next(iter(CS.CCP.hca_status_values))}, "Motor_51": {"TSK_Status": 3},
                     "Motor_54": {"Engine_On": 1}, "Airbag_02": {"AB_Gurtschloss_FA": 3}, "ACC_18": {"ACC_Status_ACC": status}}
          parsers = {bus: _RecordingParser(set(), presets) for bus in (Bus.pt, Bus.cam, Bus.alt)}
          CS.out, CS.out_sp, CS.out_ic = CS.update(parsers)
          controller = CarController(DBC[CP.carFingerprint], CP, CP_SP, CP_IC)
          CS.out.cruiseState.enabled = True
          controller.target_stable = 10
          controller.target_last = 80
          controller.up_blocked_until = 100
          buttons = DBCFile(DBC[CP.carFingerprint][Bus.pt]).name_to_msg["GRA_ACC_01"]
          for i, (resume, cancel) in enumerate(((True, False), (False, False), (True, True))):
            CC = structs.CarControl.new_message(enabled=True, longActive=True)
            CC.actuators.accel = 0.6
            CC.actuators.longControlState = "pid"
            CC.cruiseControl.resume = resume
            CC.cruiseControl.cancel = cancel
            sp = structs.CarControlSP()
            sp.intelligentCruiseButtonManagement.sendButton = "increase"
            CS.gra_stock_values["COUNTER"] = i + 1
            controller.frame = 120 + i * CS.CCP.ACC_CONTROL_STEP
            _, sends = controller.update(CC.as_reader(), sp, structs.CarControlIC(), CS, controller.frame * 10 ** 7)
            assert controller.target_stable == 0 and controller.target_last is None
            assert controller.up_blocked_until == 100
            requests = [data for addr, data, bus in sends if addr == 0x14d]
            presses = [data for addr, data, bus in sends if addr == buttons.address]
            assert len(requests) == int(alpha)
            if alpha:
              fields = self._decode(CP.carFingerprint, requests[0])
              assert fields["ACC_Status_ACC"] == 6 and abs(fields["ACC_Sollbeschleunigung_02"] - CS.CCP.ACCEL_INACTIVE) < 0.01
              assert fields["ACC_AKTIV_regelt"] == 0
              assert not any(fields[k] for k in ("ACC_Anfahren", "ACC_Anhalten", "ACC_StartStopp_Info"))
            assert len(presses) == int(not alpha and cancel)
            if presses:
              assert _le_signal(presses[0], buttons.sigs["GRA_Abbrechen"]) == 1
              assert _le_signal(presses[0], buttons.sigs["GRA_Tip_Wiederaufnahme"]) == 0

          if not alpha and status == 6:
            # Positive control. Under otherwise identical conditions the speed press is eligible.
            CS.gateway_acc_fault = False
            CS.out.accFaulted = False
            CS.gra_stock_values["COUNTER"] += 1
            CC.cruiseControl.cancel = False
            CC.cruiseControl.resume = False
            _, sends = controller.update(CC.as_reader(), sp, structs.CarControlIC(), CS, controller.frame * 10 ** 7)
            assert any(addr == buttons.address for addr, data, bus in sends)


class TestCarStateOwnButtonEcho(unittest.TestCase):
  def setUp(self):
    CP, CP_SP, CP_IC = _gen2_car_params(CAR.VOLKSWAGEN_TIGUAN_MK3)
    self.CS = CarState(CP, CP_SP, CP_IC)
    self.buttons = self.CS.CCP.BUTTONS
    self.types = {b.event_type for b in self.buttons}
    assert {ButtonType.setCruise, ButtonType.resumeCruise, ButtonType.accelCruise, ButtonType.decelCruise} <= self.types

  def _events(self, **gra):
    values = defaultdict(int)
    values.update(gra)
    parser = SimpleNamespace(vl={"GRA_ACC_01": values})
    # ButtonEvent.type is a capnp enum; compare its raw value against the ButtonType constants
    return {(e.type.raw, e.pressed) for e in self.CS.create_button_events(parser, self.buttons)}

  def test_own_frame_echo_produces_no_set_resume_events(self):
    self.CS.own_button_frames_left = ICBM_OWN_BUTTON_ECHO_FRAMES
    assert self._events(GRA_Tip_Setzen=1) == set()             # our echoed frame
    assert self._events(GRA_Tip_Setzen=0) == set()             # next stock frame
    assert self.CS.button_states[ButtonType.setCruise] is False
    self.CS.own_button_frames_left = ICBM_OWN_BUTTON_ECHO_FRAMES
    assert self._events(GRA_Tip_Wiederaufnahme=1) == set()
    assert self._events(GRA_Tip_Wiederaufnahme=0) == set()

  def test_other_buttons_are_not_suppressed(self):
    self.CS.own_button_frames_left = ICBM_OWN_BUTTON_ECHO_FRAMES
    assert (ButtonType.accelCruise, True) in self._events(GRA_Tip_Hoch=1)
    assert (ButtonType.accelCruise, False) in self._events(GRA_Tip_Hoch=0)
    self.CS.own_button_frames_left = ICBM_OWN_BUTTON_ECHO_FRAMES
    assert (ButtonType.decelCruise, True) in self._events(GRA_Tip_Runter=1)

  def test_window_expires_and_real_presses_are_seen_again(self):
    self.CS.own_button_frames_left = ICBM_OWN_BUTTON_ECHO_FRAMES
    for _ in range(ICBM_OWN_BUTTON_ECHO_FRAMES):
      assert self._events(GRA_Tip_Setzen=1) == set()
    assert self.CS.own_button_frames_left == 0
    assert (ButtonType.setCruise, True) in self._events(GRA_Tip_Setzen=1)   # press still held past the window: real
    assert (ButtonType.setCruise, False) in self._events(GRA_Tip_Setzen=0)

  def test_own_fast_step_echo_produces_no_rocker_events(self):
    # SCC-L fast steps assert the rocker; its echo must not read as a driver +/- (which would pause ICBM and make
    # openpilot adopt the car's set speed as the driver's)
    self.CS.own_button_frames_left = self.CS.own_coarse_frames_left = ICBM_OWN_BUTTON_ECHO_FRAMES
    assert self._events(GRA_Tip_Runter=1) == set()
    assert self._events(GRA_Tip_Runter=0) == set()
    self.CS.own_button_frames_left = self.CS.own_coarse_frames_left = ICBM_OWN_BUTTON_ECHO_FRAMES
    assert self._events(GRA_Tip_Hoch=1) == set()
    for _ in range(ICBM_OWN_BUTTON_ECHO_FRAMES):
      self._events(GRA_Tip_Hoch=0)
    assert (ButtonType.accelCruise, True) in self._events(GRA_Tip_Hoch=1)   # the window ends: real presses again

  def test_no_suppression_without_a_transmission(self):
    assert self.CS.own_button_frames_left == 0
    assert (ButtonType.setCruise, True) in self._events(GRA_Tip_Setzen=1)
    assert (ButtonType.resumeCruise, True) in self._events(GRA_Tip_Wiederaufnahme=1)


class TestHcaStatusWatchdog(unittest.TestCase):
  """The 'Steering Fault May Be Imminent' watchdog must ignore the Gen 2 EPS heartbeat blip but keep catching real flapping."""

  def setUp(self):
    CP, CP_SP, CP_IC = _gen2_car_params(CAR.VOLKSWAGEN_TIGUAN_MK3)
    self.CS = CarState(CP, CP_SP, CP_IC)

  def _tripped(self, pattern, seconds):
    tripped = False
    for f in range(int(seconds * 100)):
      self.CS.frame = f
      tripped |= self.CS.update_hca_status_watchdog(pattern(f))
    return tripped

  def test_logged_one_hz_heartbeat_blip_does_not_warn(self):
    # drive logs: READY for 1 frame (route 2) or 2 frames (route 1) every 100 frames while steering, for minutes
    for blip in (1, 2, 3):
      with self.subTest(blip_frames=blip):
        self.setUp()
        assert not self._tripped(lambda f, b=blip: "READY" if f % 100 < b else "ACTIVE", 60)

  def test_sustained_dropouts_warn(self):
    # 100 ms out of ACTIVE three times a second is a real interruption of steering
    assert self._tripped(lambda f: "READY" if f % 33 < 10 else "ACTIVE", 10)

  def test_rapid_alternation_warns(self):
    assert self._tripped(lambda f: "ACTIVE" if f % 2 == 0 else "READY", 5)
    self.setUp()
    assert self._tripped(lambda f: "PREEMPTED" if f % 20 == 0 else "ACTIVE", 10)   # 1-frame blips at 5 Hz

  def test_single_long_dropout_does_not_warn(self):
    assert not self._tripped(lambda f: "READY" if 300 <= f < 900 else "ACTIVE", 20)

  def test_steady_states_do_not_warn(self):
    assert not self._tripped(lambda f: "READY", 20)
    self.setUp()
    assert not self._tripped(lambda f: "ACTIVE", 20)

  def test_warning_clears_when_flapping_stops(self):
    assert self._tripped(lambda f: "ACTIVE" if f % 2 == 0 else "READY", 5)
    for f in range(500, 1200):
      self.CS.frame = f
      tripped = self.CS.update_hca_status_watchdog("ACTIVE")
    assert not tripped


class TestEpsFaultRecoverable(unittest.TestCase):
  """On the Tiguan Mk3 an EPS that reports DISABLED or FAULT mid-drive is a temporary fault: openpilot hands over and can
  engage again once the rack is ready, with no "Restart the Car" (an EPS fault is not cleared by restarting anyway)."""

  def _states(self, platform):
    CP, CP_SP, CP_IC = _gen2_car_params(platform)
    CS = CarState(CP, CP_SP, CP_IC)
    CS.frame = 1000
    out = {}
    for status in ("READY", "ACTIVE", "DISABLED", "FAULT", "REJECTED", "PREEMPTED"):
      out[status] = CS.update_hca_state(status, drive_mode=True)[:2]
    return CS, out

  def test_tiguan_faults_are_temporary(self):
    _, out = self._states(CAR.VOLKSWAGEN_TIGUAN_MK3)
    for status in ("DISABLED", "FAULT"):
      temp, perm = out[status]
      assert temp and not perm, status
    for status in ("READY", "ACTIVE"):
      assert out[status] == (False, False), status
    assert out["REJECTED"] == (True, False)

  def test_recovers_when_the_rack_is_ready(self):
    CS, _ = self._states(CAR.VOLKSWAGEN_TIGUAN_MK3)
    assert CS.update_hca_state("FAULT", drive_mode=True)[:2] == (True, False)
    assert CS.update_hca_state("READY", drive_mode=True)[:2] == (False, False)

  def test_disabled_in_park_is_not_a_fault(self):
    CP, CP_SP, CP_IC = _gen2_car_params(CAR.VOLKSWAGEN_TIGUAN_MK3)
    CS = CarState(CP, CP_SP, CP_IC)
    CS.frame = 1000
    assert CS.update_hca_state("DISABLED", drive_mode=False)[:2] == (False, False)


class TestPredictiveRouteDataBus(unittest.TestCase):
  """PSD_04/05/06 are read from whichever bus the car puts them on, and only when they are present."""
  PSD = (0x462, 0x463, 0x464)

  def _seen(self, fingerprint):
    CP, CP_SP, CP_IC = _gen2_car_params(CAR.VOLKSWAGEN_TIGUAN_MK3, fingerprint)
    CS = CarState(CP, CP_SP, CP_IC)
    hca_ok = next(iter(CS.CCP.hca_status_values))
    presets = {"QFK_01": {"LatCon_HCA_Status": hca_ok}, "Motor_51": {"TSK_Status": 2}, "Motor_54": {"Engine_On": 1}, "Airbag_02": {"AB_Gurtschloss_FA": 3}}
    seen = {Bus.pt: set(), Bus.cam: set(), Bus.alt: set()}
    CS.update({bus: _RecordingParser(seen[bus], presets) for bus in seen})
    return CP, seen

  def test_camera_harness_reads_psd_from_bus_0(self):
    fp = gen_empty_fingerprint()
    fp[0].update({a: 8 for a in self.PSD})
    CP, seen = self._seen(fp)
    assert CP.flags & VolkswagenFlags.STOCK_PSD_PRESENT and CP.flags & VolkswagenFlags.STOCK_PSD_ON_PT
    assert {"PSD_04", "PSD_05", "PSD_06"} <= seen[Bus.pt]
    assert not {"PSD_04", "PSD_05"} & seen[Bus.alt]

  def test_gateway_harness_reads_psd_from_bus_1(self):
    fp = gen_empty_fingerprint()
    fp[1].update({a: 8 for a in self.PSD})
    CP, seen = self._seen(fp)
    assert CP.flags & VolkswagenFlags.STOCK_PSD_PRESENT and not (CP.flags & VolkswagenFlags.STOCK_PSD_ON_PT)
    assert {"PSD_04", "PSD_05", "PSD_06"} <= seen[Bus.alt]
    assert not {"PSD_04", "PSD_05"} & seen[Bus.pt]

  def test_partial_psd_is_not_enough(self):
    fp = gen_empty_fingerprint()
    fp[0][0x464] = 8  # PSD_06 alone (unit detection only)
    CP, seen = self._seen(fp)
    assert not (CP.flags & VolkswagenFlags.STOCK_PSD_PRESENT) and CP.flags & VolkswagenFlags.STOCK_PSD_06_PRESENT
    assert not {"PSD_04", "PSD_05"} & (seen[Bus.pt] | seen[Bus.alt])


class TestIcbmMinimumSetSpeed(unittest.TestCase):
  def test_gen2_platforms_allow_20_kph(self):
    for platform in GEN2_PLATFORMS:
      with self.subTest(platform=platform):
        CP = SimpleNamespace(flags=platform.config.flags)
        assert minimum_set_speed_kph(CP) == ICBM_MIN_SET_SPEED_KPH_MQB_EVO_GEN2 == 20

  def test_other_platforms_keep_the_generic_floor(self):
    for platform in (CAR.VOLKSWAGEN_GOLF_MK8, CAR.VOLKSWAGEN_ID3_MK2, CAR.VOLKSWAGEN_TIGUAN_MK2):
      with self.subTest(platform=platform):
        assert minimum_set_speed_kph(SimpleNamespace(flags=platform.config.flags)) is None


class TestHcaStart(unittest.TestCase):
  """Starting HCA in a bend: the panda (inactive_curvature_is_measured) checks the first request against the measured
  curvature, so HCA_03 must start there, not ramp from the 0 it sent while off."""
  MEASURED = 0.02  # 1/m: a bend, 2 m/s^2 at 10 m/s
  V_EGO = 10.

  def setUp(self):
    CP, CP_SP, CP_IC = _gen2_car_params(CAR.VOLKSWAGEN_TIGUAN_MK3)
    self.CI = CarInterface(CP, CP_SP, CP_IC)
    self.now = 0

  def _hca_frames(self, lat_active: bool, frames: int, target: float = 0.) -> list[tuple[bool, float]]:
    CC = structs.CarControl(enabled=lat_active, latActive=lat_active, currentCurvature=self.MEASURED)
    CC.actuators.curvature = target
    CC = CC.as_reader()
    out = []
    for _ in range(frames):
      self.CI.update([])  # parses nothing: the state's stock values exist, then the bend is set
      CS = self.CI.CS
      CS.out.vEgo = CS.out.vEgoRaw = self.V_EGO
      CS.out_ic.steeringCurvature = self.MEASURED
      _, sends = self.CI.CC.update(CC, structs.CarControlSP(), structs.CarControlIC(), CS, self.now)
      self.now += int(0.01 * 1e9)
      for addr, dat, _bus in sends:
        if addr == 0x303:
          magnitude = (int.from_bytes(dat[3:5], 'little') & 0x7FFF) * 6.7e-6
          out.append((((dat[1] >> 4) & 0xF) == 4, magnitude if (dat[4] >> 7) & 1 else -magnitude))
    return out

  def test_hca_starts_at_the_measured_curvature_then_ramps(self):
    off = self._hca_frames(False, 20)
    assert off and all(not enabled and curvature == 0 for enabled, curvature in off)

    on = self._hca_frames(True, 20, target=0.)
    assert all(enabled for enabled, _ in on)
    step = self.CI.CC.CCP.CURVATURE_LIMITS.MAX_LATERAL_JERK / self.V_EGO ** 2 * (self.CI.CC.CCP.STEER_STEP * 0.01)
    # the panda takes the first two whichever reference it holds: within one CAN step of the measured curvature
    for _, curvature in on[:2]:
      assert abs(curvature - self.MEASURED) < 2 * 6.7e-6, curvature
    # then a normal ramp toward the target, from the measured curvature
    for (_, a), (_, b) in zip(on[1:], on[2:], strict=False):
      assert b <= a and a - b <= step + 2 * 6.7e-6
    assert on[-1][1] < self.MEASURED - step

  def test_running_hca_is_not_reheld(self):
    self._hca_frames(True, 20, target=0.)  # HCA already running and ramping down
    later = self._hca_frames(True, 10, target=0.)
    assert all(abs(curvature - self.MEASURED) > 2 * 6.7e-6 for _, curvature in later)


class TestGen2RackLimits(unittest.TestCase):
  """The Gen 2 rack gets openpilot's standard curvature limits, uncapped: on the owner's car it followed every request
  (up to 2.47 m/s^2) and recovered from all of its once-a-second releases, 99 of them under load. Past
  RACK_TESTED_LATERAL_ACCEL openpilot warns instead (selfdrived's steer_limit_warning)."""

  @staticmethod
  def _ccp(platform):
    from opendbc.car.volkswagen.values import CarControllerParams
    CP, _, _ = _gen2_car_params(platform)
    return CarControllerParams(CP)

  def test_gen2_has_the_standard_limits(self):
    from opendbc.car.lateral import MAX_LATERAL_ACCEL
    for platform in (*GEN2_PLATFORMS, CAR.VOLKSWAGEN_GOLF_MK8, CAR.VOLKSWAGEN_ID4_MK1):
      assert self._ccp(platform).CURVATURE_LIMITS.MAX_LATERAL_ACCEL == MAX_LATERAL_ACCEL, platform

  def test_tested_limit(self):
    from opendbc.car.lateral import MAX_LATERAL_ACCEL
    from opendbc.car.volkswagen.values import RACK_TESTED_LATERAL_ACCEL
    assert RACK_TESTED_LATERAL_ACCEL == 2.5
    assert RACK_TESTED_LATERAL_ACCEL < MAX_LATERAL_ACCEL  # a warning inside what openpilot may ask, not a limit

  def test_carcontroller_sends_the_whole_request(self):
    """End to end: a CarController for the Tiguan, engaged at 50 km/h on a request of 3.0 m/s^2, sends all of it in
    HCA_03: nothing in opendbc holds it at the tested limit, only openpilot's standard one does."""
    from opendbc.can import CANParser
    from opendbc.car.volkswagen.carcontroller import CarController
    from opendbc.car.lateral import MAX_LATERAL_ACCEL
    from opendbc.car.volkswagen.values import RACK_TESTED_LATERAL_ACCEL
    CP, CP_SP, CP_IC = _gen2_car_params(CAR.VOLKSWAGEN_TIGUAN_MK3)
    CS = CarState(CP, CP_SP, CP_IC)
    presets = {
      "QFK_01": {"LatCon_HCA_Status": next(iter(CS.CCP.hca_status_values))},
      "Motor_51": {"TSK_Status": 3},
      "Motor_54": {"Engine_On": 1},
      "Airbag_02": {"AB_Gurtschloss_FA": 3},
    }
    seen = {Bus.pt: set(), Bus.cam: set(), Bus.alt: set()}
    CS.update({bus: _RecordingParser(seen[bus], presets) for bus in seen})
    v = 50 / 3.6
    CS.out.vEgo = CS.out.vEgoRaw = v
    CS.out_ic.steeringCurvature = 0.
    controller = CarController(DBC[CP.carFingerprint], CP, CP_SP, CP_IC)
    parser = CANParser(DBC[CP.carFingerprint][Bus.pt], [("HCA_03", 0)], 0)
    sent_max = 0.
    for frame in range(1000):
      controller.frame = frame
      # the rack follows what was sent and the car turns as the rack does: no rack-vs-car correction
      CC = structs.CarControl.new_message(latActive=True, enabled=True, currentCurvature=controller.apply_curvature_last)
      CC.actuators.curvature = 3.0 / v ** 2
      CC = CC.as_reader()  # what card hands the controller
      _, sends = controller.update(CC, structs.CarControlSP(), structs.CarControlIC(), CS, frame * 10 ** 7)
      for addr, dat, bus in sends:
        if addr == parser.dbc.name_to_msg["HCA_03"].address:
          parser.update([(frame * 10 ** 7, [(addr, dat, bus)])])
          sent_max = max(sent_max, abs(parser.vl["HCA_03"]["Curvature"]))
      CS.out_ic.steeringCurvature = controller.apply_curvature_last
    # exactly the request: past the tested limit, under openpilot's standard one
    assert abs(sent_max * v ** 2 - 3.0) < 0.02, sent_max * v ** 2  # CAN resolution
    assert sent_max * v ** 2 > RACK_TESTED_LATERAL_ACCEL + 0.4 and sent_max * v ** 2 < MAX_LATERAL_ACCEL


class TestGen2GearAtBoot(unittest.TestCase):
  """Before the gear message's first frame the parser's default (0, no gear) reads as park on Gen 2; from the first
  frame on, the car's value is reported as it is (an out-of-table value is unknown, never a held gear)."""

  def _gear(self, CS, value, received):
    presets = {
      "QFK_01": {"LatCon_HCA_Status": next(iter(CS.CCP.hca_status_values))},
      "Motor_51": {"TSK_Status": 2},
      "Motor_54": {"Engine_On": 1},
      "Airbag_02": {"AB_Gurtschloss_FA": 3},
      "Gateway_73": {"GE_Fahrstufe": value},
      "Getriebe_11": {"GE_Fahrstufe": value},
    }
    seen = {Bus.pt: set(), Bus.cam: set(), Bus.alt: set()}
    parsers = {bus: _RecordingParser(seen[bus], presets) for bus in seen}
    stamp = 10 ** 9 if received else 0
    parsers[Bus.pt].ts_nanos = {"Gateway_73": {"GE_Fahrstufe": stamp}, "Getriebe_11": {"GE_Fahrstufe": stamp}}
    ret, _, _ = CS.update(parsers)
    return ret.gearShifter

  @staticmethod
  def _tiguan():
    fingerprint = gen_empty_fingerprint()
    fingerprint[0][0x3DC] = 8  # Gateway_73: the gear comes from it (ALT_GEAR), as on the owner's car
    CP, CP_SP, CP_IC = _gen2_car_params(CAR.VOLKSWAGEN_TIGUAN_MK3, fingerprint=fingerprint)
    assert CP.flags & VolkswagenFlags.ALT_GEAR
    return CarState(CP, CP_SP, CP_IC)

  def test_before_the_first_gear_frame_is_park(self):
    GearShifter = structs.CarState.GearShifter
    CS = self._tiguan()
    assert self._gear(CS, 0, received=False) == GearShifter.park
    assert self._gear(CS, 8, received=True) == GearShifter.drive

  def test_the_cars_own_values_are_never_held(self):
    GearShifter = structs.CarState.GearShifter
    CS = self._tiguan()
    assert self._gear(CS, 8, received=True) == GearShifter.drive
    for raw in (0, 1, 15):  # Zwischenstellung, Init, Fehler: sent by the car, reported as they are
      assert self._gear(CS, raw, received=True) == GearShifter.unknown, raw
    assert self._gear(CS, 6, received=True) == GearShifter.reverse

  def test_other_platforms_unchanged(self):
    GearShifter = structs.CarState.GearShifter
    CP, CP_SP, CP_IC = _gen2_car_params(CAR.VOLKSWAGEN_GOLF_MK8)
    CS = CarState(CP, CP_SP, CP_IC)
    assert self._gear(CS, 0, received=False) == GearShifter.unknown


class TestGen2ControllerAgainstThePanda(unittest.TestCase):
  """The Tiguan's CarController engaging in turns up to 3.4 m/s^2, every HCA_03 frame through the panda's own safety
  code (MQB Evo Gen 2): at most the two start frames refused (carcontroller.HCA_SYNC_FRAMES), never a run of them, also
  with the wheel already turning when lateral resumes, as fast as a driver turns in (up to 3 m/s^2 per s, held 0.3 s).

  Known limit, kept as is: with the wheel turning faster than ~4-5 m/s^3 while openpilot's reading of it is 20-40 ms
  old, the ramp can start from a value the panda refused and stay refused until the target meets the wheel (seen in a
  review sweep; on the owner's car the rack moved that fast 0.00-0.15 % of the time, and 55 engagements on the installed
  build had at most one refused frame each). The rack then simply stays READY under the driver's hands; on an older
  build up to 148 refused frames in one engagement never faulted it (route 94)."""
  DT_STEP = 0.02

  def _refused(self, v, a_meas, rate, lag, target_a, steps=50, pre_steps=0, move_steps=None):
    from opendbc.safety.tests.libsafety import libsafety_py
    from opendbc.safety.tests.test_volkswagen_meb import TestVolkswagenMqbEvoGen2StockSafety
    saf = TestVolkswagenMqbEvoGen2StockSafety()
    saf.setUp()
    saf._reset_speed_measurement(v)
    saf.safety.set_controls_allowed(True)
    CP, CP_SP, CP_IC = _gen2_car_params(CAR.VOLKSWAGEN_TIGUAN_MK3)
    CI = CarInterface(CP, CP_SP, CP_IC)
    M = a_meas / v ** 2
    hist, refused, now = [], 0, 0
    for step in range(10 + steps):
      lat = step >= 10
      k = step - 10 + pre_steps  # the wheel turns from pre_steps before lateral resumes, for move_steps (or for good)
      k = max(k, 0) if move_steps is None else min(max(k, 0), move_steps)
      m = max(M + rate * self.DT_STEP * k, 0.)
      hist.append(m)
      m_op = hist[max(0, len(hist) - 1 - lag)]  # openpilot's reading, lag samples old
      saf._rx(saf._curvature_meas_msg(m))
      CC = structs.CarControl.new_message(enabled=lat, latActive=lat, currentCurvature=m_op)
      CC.actuators.curvature = target_a / v ** 2
      CC = CC.as_reader()
      for _ in range(2):
        CI.update([])
        CS = CI.CS
        CS.out.vEgo = CS.out.vEgoRaw = v
        CS.out_ic.steeringCurvature = m_op
        _, sends = CI.CC.update(CC, structs.CarControlSP(), structs.CarControlIC(), CS, now)
        now += 10 ** 7
        for addr, dat, bus in sends:
          if addr == 0x303 and bus == 0:
            saf.safety.set_timer(int(now / 1000))
            ok = saf.safety.safety_tx_hook(libsafety_py.make_CANPacket(addr, bus, dat))
            refused += int(lat and not ok)
            saf.safety.set_controls_allowed(True)
    return refused

  def test_engaging_in_turns(self):
    try:
      self._refused(30 / 3.6, 2.0, 0., 0, 0., steps=2)
    except (ImportError, OSError) as e:  # libsafety cannot be built or loaded here (the comma's clang has no sanitizer runtime)
      raise unittest.SkipTest(f"libsafety unavailable: {e}") from e
    for v_kph in (20., 30., 50.):
      for a_meas in (2.0, 3.0, 3.4):
        for lag in (0, 2):
          for rate in (-0.05, 0., 0.05):
            for target_a in (0., a_meas):
              args = (v_kph / 3.6, a_meas, rate, lag, target_a)
              assert self._refused(*args) <= 2, args

  def test_engaging_while_the_driver_turns_in(self):
    try:
      self._refused(30 / 3.6, 2.0, 0., 0, 0., steps=2)
    except (ImportError, OSError) as e:
      raise unittest.SkipTest(f"libsafety unavailable: {e}") from e
    for v_kph in (20., 30., 50., 80.):
      v = v_kph / 3.6
      for jerk in (-3., -1.5, 1.5, 3.):  # m/s^2 per s of lateral acceleration, the driver's hands
        for lag in (0, 1, 2):
          for target_a in (0., 1.5):
            for a_meas in (0.5, 2.0):
              args = (v, a_meas, jerk / v ** 2, lag, target_a)
              n = self._refused(*args, pre_steps=5, move_steps=15)
              assert n <= 2, (v_kph, a_meas, jerk, lag, target_a, n)


if __name__ == "__main__":
  unittest.main()
