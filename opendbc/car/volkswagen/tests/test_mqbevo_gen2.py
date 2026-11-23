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
from opendbc.car.volkswagen.values import (CAR, DBC, FW_QUERY_CONFIG, WMI, VolkswagenFlags, NetworkLocation,
                                           ICBM_OWN_BUTTON_ECHO_FRAMES)
from opendbc.sunnypilot.car.volkswagen.icbm import (IntelligentCruiseButtonManagementInterface, minimum_set_speed_kph,
                                                     ICBM_MIN_SET_SPEED_KPH_MQB_EVO_GEN2)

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
    assert 1600 < cfg.specs.mass < 1900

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
    fp[0][0x24C] = 16                                    # MEB_Side_Assist_01 -> enableBsm
    for platform in GEN2_PLATFORMS:
      with self.subTest(platform=platform):
        CP, seen = self._run_update(platform, fp)
        assert CP.flags & VolkswagenFlags.STOCK_EA_PRESENT and CP.flags & VolkswagenFlags.STOCK_VZE_PRESENT and CP.enableBsm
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

if __name__ == "__main__":
  unittest.main()
