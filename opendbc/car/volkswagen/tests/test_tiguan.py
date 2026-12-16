import unittest
from opendbc.car import gen_empty_fingerprint, structs
from opendbc.car.volkswagen.fingerprints import FW_VERSIONS
from opendbc.car.volkswagen.interface import CarInterface
from opendbc.car.volkswagen.lead_observer import AccLeadTracker
from opendbc.car.volkswagen.values import CAR, Ecu, NetworkLocation, match_fw_to_car_fuzzy

MODEL = CAR.VOLKSWAGEN_TIGUAN_MK3


class TestTiguan(unittest.TestCase):
  def test_identity(self):
    fw = next(iter(FW_VERSIONS.values()))[Ecu.fwdRadar, 0x757, None][0]
    for vin, versions, expected in [('WVG000CT000000000', {fw}, True), ('WVG000CT', {fw}, False),
                                    ('WVG000CT000000000', {fw, b'unknown'}, False), ('0' * 17, {fw}, False),
                                    ('WVG000CT000000000', {b'unknown'}, False), ('WVG000CT000000000', set(), False)]:
      self.assertEqual(MODEL in match_fw_to_car_fuzzy({(0x757, None): versions}, vin, FW_VERSIONS), expected)
    self.assertNotIn(MODEL, FW_VERSIONS)

  def test_no_output(self):
    for buses in ((0,), (2,), (0, 2), ()):
      for alpha in (False, True):
        fp = gen_empty_fingerprint()
        for bus in buses:
          fp[bus].update({0x300: 48, 0xdb: 48})
        cp = CarInterface.get_params(MODEL, fp, [], alpha, False, False)
        self.assertEqual(cp.networkLocation == NetworkLocation.gateway, buses == (2,))
        self.assertTrue(cp.passive and cp.dashcamOnly and cp.pcmCruise and cp.radarUnavailable)
        self.assertFalse(cp.openpilotLongitudinalControl or cp.alphaLongitudinalAvailable)
        self.assertEqual(cp.safetyConfigs[0].safetyModel, structs.CarParams.SafetyModel.noOutput)
        ci = CarInterface(cp)
        self.assertFalse(ci.update([(1000000000, [])]).canValid)
        cmd = structs.CarControl(enabled=True, latActive=True, longActive=True)
        cmd.actuators.accel = 1.
        cmd.actuators.curvature = .01
        self.assertEqual(ci.apply(cmd, 1000000001)[1], [])

  def test_range_discontinuities(self):
    for time, distance in ((.7, 0), (.7, 170), (.7, 40), (.7, float('nan')), (.6, 20), (1.2, 20)):
      tr = AccLeadTracker()
      for frame in range(7):
        result = tr.update(frame * .1, 20.)
      self.assertEqual(result, (20., 0.))
      self.assertIsNone(tr.update(time, distance))

  def test_manual_profile(self):
    from unittest.mock import patch
    from opendbc.car.car_helpers import get_car
    from opendbc.car.vin import VIN_UNKNOWN
    from opendbc.car.volkswagen.tiguan import passive_profile
    fp = gen_empty_fingerprint()
    fp[0].update({0x86: 8, 0x9f: 8, 0xfc: 64, 0xfd: 8, 0x102: 48, 0x10b: 48, 0x12b: 8, 0x13d: 32, 0x3dc: 8, 0x520: 8})
    fp[2].update({0x300: 48, 0xdb: 48})
    fw = [structs.CarParams.CarFw(brand="volkswagen", ecu="fwdRadar", address=0x757, fwVersion=b'fixture')]
    self.assertFalse(passive_profile(VIN_UNKNOWN, fw, fp, 2))
    with patch('opendbc.car.volkswagen.values.is_shared_radar', return_value=True):
      for mode in (0, 1, 3):
        self.assertFalse(passive_profile(VIN_UNKNOWN, fw, fp, mode))
      self.assertFalse(passive_profile('WAU00000000000000', fw, fp, 2))
      self.assertFalse(passive_profile(VIN_UNKNOWN, fw * 2, fp, 2))
      result = (None, fp, VIN_UNKNOWN, fw, structs.CarParams.FingerprintSource.can, True)
      with patch('opendbc.car.car_helpers.fingerprint', return_value=result):
        ci = get_car(None, None, None, True, False, tiguan_rx_harness=2)
        self.assertTrue(ci.CP.passive and ci.CP.fuzzyFingerprint and ci.CP.dashcamOnly)
        self.assertEqual(ci.CP.networkLocation, NetworkLocation.gateway)
        self.assertEqual(ci.CP.safetyConfigs[0].safetyModel, structs.CarParams.SafetyModel.noOutput)
      fp[0][0xfc] = 8
      self.assertFalse(passive_profile(VIN_UNKNOWN, fw, fp, 2))
