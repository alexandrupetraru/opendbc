import unittest
from unittest.mock import patch

from opendbc.car import gen_empty_fingerprint, structs
from opendbc.car.car_helpers import get_car
from opendbc.car.vin import VIN_UNKNOWN
from opendbc.car.volkswagen.fingerprints import FW_VERSIONS
from opendbc.car.volkswagen.interface import CarInterface
from opendbc.car.volkswagen.lead_observer import AccLeadTracker
from opendbc.car.volkswagen.tiguan import apply_manual_profile, passive_profile, profile_supported
from opendbc.car.volkswagen.values import (
  CAR, Ecu, NetworkLocation, VolkswagenSafetyFlags, match_fw_to_car_fuzzy,
)

MODEL = CAR.VOLKSWAGEN_TIGUAN_MK3
PT_LAYOUT = {
  0x86: 8, 0x9F: 8, 0xFC: 64, 0xFD: 8, 0x102: 48, 0x10B: 48,
  0x12B: 8, 0x139: 32, 0x13D: 32, 0x14C: 32, 0x366: 8, 0x3BE: 8,
  0x3DB: 8, 0x3DC: 8, 0x520: 8, 0x583: 8,
}
EXT_LAYOUT = {0x14D: 32, 0x300: 48, 0xDB: 48}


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
    result = (None, gateway, VIN_UNKNOWN, [], structs.CarParams.FingerprintSource.can, True)
    with patch("opendbc.car.car_helpers.fingerprint", return_value=result):
      for alpha, long_active in ((False, False), (True, True)):
        ci = get_car(None, None, None, alpha, False, tiguan_rx_harness=2, tiguan_platform=1)
        cp = ci.CP
        self.assertEqual(cp.carFingerprint, str(MODEL))
        self.assertEqual(cp.networkLocation, NetworkLocation.gateway)
        self.assertFalse(cp.passive or cp.dashcamOnly)
        self.assertTrue(cp.radarUnavailable and cp.alphaLongitudinalAvailable)
        self.assertEqual(cp.openpilotLongitudinalControl, long_active)
        self.assertEqual(cp.pcmCruise, not long_active)
        self.assertEqual(cp.safetyConfigs[0].safetyModel, structs.CarParams.SafetyModel.volkswagenMqbEvo)
        self.assertTrue(cp.safetyConfigs[0].safetyParam & VolkswagenSafetyFlags.GATEWAY_HARNESS)
        self.assertTrue(cp.safetyConfigs[0].safetyParam & VolkswagenSafetyFlags.MEB_ALT_CRC)
        self.assertEqual(bool(cp.safetyConfigs[0].safetyParam & VolkswagenSafetyFlags.LONG_CONTROL), long_active)
        self.assertEqual(type(ci.CS).__name__, "TiguanState")
        self.assertEqual(type(ci.CC).__name__, "CarController")

  def test_radar_needs_the_setting_and_openpilot_longitudinal(self):
    camera, gateway = layouts()
    for fingerprint, harness, alpha, radar, used in ((gateway, 2, True, True, True), (gateway, 2, True, False, False),
                                                     (gateway, 2, False, True, False), (camera, 1, True, True, False)):
      with self.subTest(harness=harness, alpha=alpha, radar=radar):
        result = (None, fingerprint, VIN_UNKNOWN, [], structs.CarParams.FingerprintSource.can, True)
        with patch("opendbc.car.car_helpers.fingerprint", return_value=result):
          ci = get_car(None, None, None, alpha, False, tiguan_rx_harness=harness, tiguan_platform=1, tiguan_radar=radar)
        self.assertEqual(ci.CP.radarUnavailable, not used)
        self.assertEqual(ci.RadarInterface(ci.CP).tiguan is not None, used)
        if used:
          self.assertEqual(ci.CP.radarDelay, 0.)

  def test_manual_camera_profile_stays_passive(self):
    camera, _ = layouts()
    result = (None, camera, VIN_UNKNOWN, [], structs.CarParams.FingerprintSource.can, True)
    with patch("opendbc.car.car_helpers.fingerprint", return_value=result):
      ci = get_car(None, None, None, True, False, tiguan_rx_harness=1, tiguan_platform=1)
      self.assertEqual(ci.CP.networkLocation, NetworkLocation.fwdCamera)
      self.assertTrue(ci.CP.passive and ci.CP.dashcamOnly)
      self.assertEqual(ci.CP.safetyConfigs[0].safetyModel, structs.CarParams.SafetyModel.noOutput)
      self.assertEqual(type(ci.CC).__name__, "PassiveController")

  def test_invalid_manual_layout_stays_passive(self):
    _, gateway = layouts()
    gateway[0][0xFC] = 8
    # A different VW candidate detected during fingerprinting must not remain
    # active when the owner explicitly selected a Tiguan layout that fails.
    result = (str(CAR.VOLKSWAGEN_ID4_MK2), gateway, VIN_UNKNOWN, [], structs.CarParams.FingerprintSource.can, True)
    with patch("opendbc.car.car_helpers.fingerprint", return_value=result):
      ci = get_car(None, None, None, True, False, tiguan_rx_harness=2, tiguan_platform=1)
      self.assertEqual(ci.CP.carFingerprint, str(MODEL))
      self.assertTrue(ci.CP.passive and ci.CP.dashcamOnly)
      self.assertEqual(ci.CP.safetyConfigs[0].safetyModel, structs.CarParams.SafetyModel.noOutput)

  def test_legacy_harness_value_alone_stays_passive(self):
    _, gateway = layouts()
    result = (None, gateway, VIN_UNKNOWN, [], structs.CarParams.FingerprintSource.can, True)
    with patch("opendbc.car.car_helpers.fingerprint", return_value=result):
      ci = get_car(None, None, None, True, False, tiguan_rx_harness=2, tiguan_platform=0)
      self.assertEqual(ci.CP.carFingerprint, str(MODEL))
      self.assertTrue(ci.CP.passive and ci.CP.dashcamOnly)
      self.assertEqual(ci.CP.safetyConfigs[0].safetyModel, structs.CarParams.SafetyModel.noOutput)
      self.assertEqual(type(ci.CC).__name__, "PassiveController")

    other = (str(CAR.VOLKSWAGEN_ID4_MK2), gateway, VIN_UNKNOWN, [], structs.CarParams.FingerprintSource.can, True)
    with patch("opendbc.car.car_helpers.fingerprint", return_value=other):
      ci = get_car(None, None, None, True, False, tiguan_rx_harness=2, tiguan_platform=0)
      self.assertEqual(ci.CP.carFingerprint, str(CAR.VOLKSWAGEN_ID4_MK2))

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
