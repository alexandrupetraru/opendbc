import itertools
import unittest
from unittest.mock import patch

from opendbc.car import gen_empty_fingerprint, structs
from opendbc.car.can_definitions import CanData
from opendbc.car.car_helpers import get_car
from opendbc.car.vin import VIN_UNKNOWN
from opendbc.car.volkswagen.fingerprints import FW_VERSIONS
from opendbc.car.volkswagen.interface import CarInterface
from opendbc.car.volkswagen.lead_observer import AccLeadTracker
from opendbc.car.volkswagen.tiguan import apply_manual_profile, passive_profile, profile_supported
from opendbc.car.volkswagen.values import (
  CAR, Ecu, NetworkLocation, VolkswagenFlags, VolkswagenSafetyFlags, match_fw_to_car_fuzzy,
)

MODEL = CAR.VOLKSWAGEN_TIGUAN_MK3
PT_LAYOUT = {
  0x86: 8, 0x9F: 8, 0xFC: 64, 0xFD: 8, 0x102: 48, 0x10B: 48,
  0x12B: 8, 0x139: 32, 0x13D: 32, 0x14C: 32, 0x366: 8, 0x3BE: 8,
  0x3DB: 8, 0x3DC: 8, 0x520: 8, 0x583: 8,
}
EXT_LAYOUT = {0x14D: 32, 0x300: 48, 0xDB: 48}
RADAR_ANSWER = bytes.fromhex("027e00aaaaaaaaaa")  # to "are you there", as recorded


class Radar:
  """The car's side of the harness. Answers from the given request on, None for never."""
  def __init__(self, answers_from=1, address=0x7C1, data=RADAR_ANSWER, bus=0):
    self.answers_from = answers_from
    self.answer = CanData(address, data, bus)
    self.requests: list[tuple[int, str, int]] = []
    self.queue: list[CanData] = []

  def can_send(self, msgs):
    self.requests += [(msg.address, msg.dat.hex(), msg.src) for msg in msgs]
    if self.answers_from is not None and len(self.requests) >= self.answers_from:
      self.queue.append(self.answer)

  def can_recv(self, wait_for_one=False):
    packet, self.queue = self.queue, []
    return [[CanData(0x14D, bytes(32), 0), *packet]]


def start(fingerprint, radar=None, candidate=None, alpha=True, **kwargs):
  """Start with this CAN layout, and with a clock on which each look at the bus takes 20 ms."""
  radar = radar or Radar()
  result = (candidate, fingerprint, VIN_UNKNOWN, [], structs.CarParams.FingerprintSource.can, True)
  with patch("opendbc.car.car_helpers.fingerprint", return_value=result), \
       patch("opendbc.car.ecu_addrs.time.monotonic", side_effect=itertools.count(step=0.02)):
    return get_car(radar.can_recv, radar.can_send, None, alpha, False, **kwargs)


def layouts():
  gateway = gen_empty_fingerprint()
  gateway[0].update(PT_LAYOUT)
  gateway[2].update(EXT_LAYOUT)
  camera = gen_empty_fingerprint()
  camera[0].update(PT_LAYOUT | EXT_LAYOUT)
  return camera, gateway


class TestTiguan(unittest.TestCase):
  def test_identity(self):
    fw = next(iter(FW_VERSIONS.values()))[Ecu.fwdRadar, 0x757, None][0]
    for vin, versions, expected in [("WVG000CT000000000", {fw}, True), ("WVG000CT", {fw}, False),
                                    ("WVG000CT000000000", {fw, b"unknown"}, False), ("0" * 17, {fw}, False),
                                    ("WVG000CT000000000", {b"unknown"}, False), ("WVG000CT000000000", set(), False)]:
      self.assertEqual(MODEL in match_fw_to_car_fuzzy({(0x757, None): versions}, vin, FW_VERSIONS), expected)
    self.assertNotIn(MODEL, FW_VERSIONS)

  def test_default_is_passive_no_output(self):
    for buses in ((0,), (2,), (0, 2), ()):
      for alpha in (False, True):
        fp = gen_empty_fingerprint()
        for bus in buses:
          fp[bus].update({0x300: 48, 0xDB: 48})
        cp = CarInterface.get_params(MODEL, fp, [], alpha, False, False)
        self.assertEqual(cp.networkLocation == NetworkLocation.gateway, buses == (2,))
        self.assertTrue(cp.passive and cp.dashcamOnly and cp.pcmCruise and cp.radarUnavailable)
        self.assertFalse(cp.openpilotLongitudinalControl or cp.alphaLongitudinalAvailable)
        self.assertEqual(cp.safetyConfigs[0].safetyModel, structs.CarParams.SafetyModel.noOutput)
        ci = CarInterface(cp)
        self.assertFalse(ci.update([(1_000_000_000, [])]).canValid)
        cmd = structs.CarControl(enabled=True, latActive=True, longActive=True)
        cmd.actuators.accel = 1.
        cmd.actuators.curvature = .01
        self.assertEqual(ci.apply(cmd, 1_000_000_001)[1], [])

  def test_range_discontinuities(self):
    for time, distance in ((.7, 0), (.7, 170), (.7, 40), (.7, float("nan")), (.6, 20), (1.2, 20)):
      tr = AccLeadTracker()
      for frame in range(7):
        result = tr.update(frame * .1, 20.)
      self.assertEqual(result, (20., 0.))
      self.assertIsNone(tr.update(time, distance))

  def test_manual_profile_validation(self):
    camera, gateway = layouts()
    self.assertEqual(profile_supported(camera, 1), True)
    self.assertEqual(profile_supported(gateway, 2), True)
    self.assertFalse(profile_supported(gateway, 1))
    self.assertFalse(profile_supported(camera, 2))
    self.assertFalse(profile_supported(gateway, 0))
    self.assertFalse(profile_supported(gateway, 3))
    self.assertTrue(passive_profile(VIN_UNKNOWN, [], gateway, 2))
    self.assertTrue(passive_profile("WAU00000000000000", [object()], gateway, 2))

    gateway[0][0xFC] = 8
    self.assertFalse(profile_supported(gateway, 2))
    _, gateway = layouts()
    gateway[0].pop(0x139)
    self.assertFalse(profile_supported(gateway, 2))

  def test_manual_gateway_profile(self):
    _, gateway = layouts()
    for alpha, long_active in ((False, False), (True, True)):
      ci = start(gateway, alpha=alpha, tiguan_rx_harness=2, tiguan_platform=1)
      cp = ci.CP
      self.assertEqual(cp.carFingerprint, str(MODEL))
      self.assertEqual(cp.networkLocation, NetworkLocation.gateway)
      self.assertFalse(cp.passive or cp.dashcamOnly or cp.flags & VolkswagenFlags.NO_ANSWER)
      self.assertTrue(cp.radarUnavailable and cp.alphaLongitudinalAvailable)
      self.assertEqual(cp.openpilotLongitudinalControl, long_active)
      self.assertEqual(cp.pcmCruise, not long_active)
      self.assertEqual(cp.safetyConfigs[0].safetyModel, structs.CarParams.SafetyModel.volkswagenMqbEvo)
      self.assertTrue(cp.safetyConfigs[0].safetyParam & VolkswagenSafetyFlags.GATEWAY_HARNESS)
      self.assertTrue(cp.safetyConfigs[0].safetyParam & VolkswagenSafetyFlags.MEB_ALT_CRC)
      self.assertEqual(bool(cp.safetyConfigs[0].safetyParam & VolkswagenSafetyFlags.LONG_CONTROL), long_active)
      self.assertEqual(type(ci.CS).__name__, "TiguanState")
      self.assertEqual(type(ci.CC).__name__, "CarController")

  def test_never_takes_over_from_a_car_that_does_not_answer(self):
    _, gateway = layouts()
    for name, radar, requests, active in (("at once", Radar(), 1, True), ("after 1.5 s", Radar(answers_from=16), 16, True),
                                          ("refuses, so it hears us", Radar(data=bytes.fromhex("037f3e11aaaaaaaa")), 1, True),
                                          ("never", Radar(answers_from=None), 20, False), ("another ECU", Radar(address=0x7C0), 20, False),
                                          ("on the radar's side only", Radar(bus=2), 20, False)):
      for alpha in (False, True):
        with self.subTest(name, alpha=alpha):
          radar.requests.clear()
          ci = start(gateway, radar, alpha=alpha, tiguan_rx_harness=2, tiguan_platform=1, tiguan_radar=True)
          cp = ci.CP
          self.assertEqual(radar.requests, [(0x757, "023e000000000000", 0)] * requests)
          self.assertEqual((cp.passive, cp.dashcamOnly, bool(cp.flags & VolkswagenFlags.NO_ANSWER)), (not active,) * 3)
          self.assertEqual(cp.safetyConfigs[0].safetyModel, getattr(structs.CarParams.SafetyModel, "volkswagenMqbEvo" if active else "noOutput"))
          self.assertEqual(len(cp.safetyConfigs), 1)
          # openpilot deletes the settings of what a car does not have
          self.assertTrue(cp.alphaLongitudinalAvailable)
          self.assertEqual(cp.openpilotLongitudinalControl, alpha)
          self.assertEqual(type(ci.CC).__name__, "CarController" if active else "PassiveController")

  def test_radar_needs_the_setting_and_openpilot_longitudinal(self):
    camera, gateway = layouts()
    for fingerprint, harness, alpha, radar, used in ((gateway, 2, True, True, True), (gateway, 2, True, False, False),
                                                     (gateway, 2, False, True, False), (camera, 1, True, True, False)):
      with self.subTest(harness=harness, alpha=alpha, radar=radar):
        ci = start(fingerprint, alpha=alpha, tiguan_rx_harness=harness, tiguan_platform=1, tiguan_radar=radar)
        self.assertEqual(ci.CP.radarUnavailable, not used)
        self.assertEqual(ci.RadarInterface(ci.CP).tiguan is not None, used)
        if used:
          self.assertEqual(ci.CP.radarDelay, 0.)

  def test_manual_camera_profile_stays_passive(self):
    camera, _ = layouts()
    radar = Radar()
    ci = start(camera, radar, tiguan_rx_harness=1, tiguan_platform=1)
    self.assertEqual(ci.CP.networkLocation, NetworkLocation.fwdCamera)
    self.assertTrue(ci.CP.passive and ci.CP.dashcamOnly)
    self.assertEqual(ci.CP.safetyConfigs[0].safetyModel, structs.CarParams.SafetyModel.noOutput)
    self.assertEqual(type(ci.CC).__name__, "PassiveController")
    self.assertEqual(radar.requests, [])

  def test_invalid_manual_layout_stays_passive(self):
    _, gateway = layouts()
    gateway[0][0xFC] = 8
    # A different VW candidate detected during fingerprinting must not remain
    # active when the owner explicitly selected a Tiguan layout that fails.
    ci = start(gateway, candidate=str(CAR.VOLKSWAGEN_ID4_MK2), tiguan_rx_harness=2, tiguan_platform=1)
    self.assertEqual(ci.CP.carFingerprint, str(MODEL))
    self.assertTrue(ci.CP.passive and ci.CP.dashcamOnly)
    self.assertEqual(ci.CP.safetyConfigs[0].safetyModel, structs.CarParams.SafetyModel.noOutput)
    self.assertTrue(ci.CP.alphaLongitudinalAvailable)  # one bad start must not delete the setting
    self.assertFalse(ci.CP.openpilotLongitudinalControl)

  def test_legacy_harness_value_alone_stays_passive(self):
    _, gateway = layouts()
    radar = Radar()
    ci = start(gateway, radar, tiguan_rx_harness=2, tiguan_platform=0)
    self.assertEqual(ci.CP.carFingerprint, str(MODEL))
    self.assertTrue(ci.CP.passive and ci.CP.dashcamOnly)
    self.assertEqual(ci.CP.safetyConfigs[0].safetyModel, structs.CarParams.SafetyModel.noOutput)
    self.assertEqual(type(ci.CC).__name__, "PassiveController")

    ci = start(gateway, radar, candidate=str(CAR.VOLKSWAGEN_ID4_MK2), tiguan_rx_harness=2, tiguan_platform=0)
    self.assertEqual(ci.CP.carFingerprint, str(CAR.VOLKSWAGEN_ID4_MK2))
    self.assertEqual(radar.requests, [])

  def test_radar_interface_is_empty_at_20hz(self):
    _, gateway = layouts()
    cp = CarInterface.get_params(MODEL, gateway, [], True, False, False)
    self.assertTrue(apply_manual_profile(cp, 2, True))
    ci = CarInterface(cp)
    ri = ci.RadarInterface(cp)
    outputs = [ri.update([]) for _ in range(20)]
    self.assertEqual([i for i, out in enumerate(outputs) if out is not None], [4, 9, 14, 19])
    for out in (o for o in outputs if o is not None):
      self.assertEqual(list(out.points), [])
      self.assertFalse(out.errors.canError)
