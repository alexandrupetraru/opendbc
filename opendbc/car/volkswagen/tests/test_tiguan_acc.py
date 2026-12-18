import unittest

from opendbc.can import CANPacker
from opendbc.car import Bus, gen_empty_fingerprint
from opendbc.car.volkswagen.interface import CarInterface
from opendbc.car.volkswagen.values import CAR, DBC, NetworkLocation


class TestFactoryAcc(unittest.TestCase):
  def setup_bus(self, bus):
    self.bus = bus
    model = CAR.VOLKSWAGEN_TIGUAN_MK3
    cp = CarInterface.get_params(model, gen_empty_fingerprint(), [], False, False, False)
    cp.networkLocation = NetworkLocation.gateway if bus == 2 else NetworkLocation.fwdCamera
    self.ci = CarInterface(cp)
    self.msg = CANPacker(DBC[model][Bus.pt]).make_can_msg

  def tick(self, ms, *frames):
    return self.ci.update([(1_000_000_000 + ms * 1_000_000, list(frames))])

  def pair(self, radar=3, tsk=3, hold=0):
    return (self.msg('ACC_18', self.bus, {'ACC_Status_ACC': radar, 'ACC_Anforderung_HMS': hold}),
            self.msg('Motor_51', 0, {'TSK_Status': tsk}))

  def test_status_sources_and_recovery(self):
    for bus in (0, 2):
      self.setup_bus(bus)
      self.assertTrue(self.tick(0, *self.pair(7, 3)).accFaulted)
      self.assertTrue(self.tick(100).accFaulted)
      if bus == 2:
        # The gateway radar status 7 is an irreversible fault and stays latched.
        self.assertTrue(self.tick(120, *self.pair(2, 2)).accFaulted)
      else:
        self.assertFalse(self.tick(120, *self.pair(2, 2)).accFaulted)

      self.setup_bus(bus)
      self.assertTrue(self.tick(0, *self.pair(6, 3)).accFaulted)
      self.assertFalse(self.tick(20, *self.pair(2, 2)).accFaulted)

      for i, (radar, tsk) in enumerate(((3, 7), (6, 2), (2, 6))):
        t = 200 + i * 200
        other = self.msg('ACC_18', 2 - bus, {'ACC_Status_ACC': 3})
        cs = self.tick(t, *self.pair(radar, tsk), other, (333, other[1], 128))
        self.assertTrue(cs.accFaulted and self.ci.CS.factory.disagree)
        self.assertFalse(cs.cruiseState.available or cs.cruiseState.enabled)
        self.assertTrue(self.tick(t + 100).accFaulted)
        self.assertFalse(self.ci.CS.factory.complete)
        self.assertFalse(self.tick(t + 120, *self.pair(2, 2)).accFaulted)
        self.assertTrue(self.tick(t + 140, *self.pair()).cruiseState.enabled)

  def test_standby_and_shutoff_are_not_regulation(self):
    self.setup_bus(2)
    for i, (a, t, available) in enumerate(((1, 3, False), (2, 3, True), (3, 2, True), (5, 3, False), (3, 5, False))):
      cs = self.tick(i * 20, *self.pair(a, t))
      self.assertEqual(cs.cruiseState.available, available)
      self.assertFalse(cs.cruiseState.enabled or cs.accFaulted)

  def test_fault_inside_batch_preserves_warnings(self):
    self.setup_bus(2)
    warning = self.msg('AWV_03', 2, {'AEB_Active': 1, 'FCW_Active': 1, 'AWV_Unavailable': 1})
    cs = self.tick(0, *self.pair(6), *self.pair(), warning)
    self.assertTrue(cs.accFaulted and cs.stockAeb and cs.stockFcw)
    self.assertTrue(self.ci.CS.factory.awv_unavailable)
    self.assertFalse(self.tick(20, *self.pair()).accFaulted)
    self.tick(1500)
    self.assertIsNone(self.ci.CS.factory.awv_unavailable)

  def test_gateway_status_7_latches_for_instance_lifetime(self):
    self.setup_bus(2)
    self.assertTrue(self.tick(0, *self.pair(7, 3)).accFaulted)
    for t in (20, 40, 1000, 2000):
      self.assertTrue(self.tick(t, *self.pair(2, 2)).accFaulted)

  def test_rejection_and_age(self):
    for corruption in ('short', 'long', 'checksum'):
      self.setup_bus(2)
      self.assertTrue(self.tick(0, *self.pair()).cruiseState.enabled)
      (addr, data, bus), motor = self.pair()
      broken = {'short': data[:-1], 'long': data + b'0', 'checksum': bytes([data[0] ^ 1]) + data[1:]}[corruption]
      self.assertFalse(self.tick(20, (addr, broken, bus), motor).cruiseState.available)
      self.assertFalse(self.tick(30).cruiseState.available)
      self.assertTrue(self.tick(40, *self.pair()).cruiseState.enabled)
      self.assertFalse(self.tick(140).cruiseState.enabled)
      self.assertFalse(self.tick(10, *self.pair()).cruiseState.enabled)
      self.assertTrue(self.tick(160, *self.pair()).cruiseState.enabled)

  def test_stopped_hold_needs_corroboration(self):
    for bus in (0, 2):
      self.setup_bus(bus)
      for i, (req, vmm, motion, speed, expected) in enumerate(((1, 1, 3, 0, True), (1, 0, 3, 0, False), (4, 1, 3, 0, False),
                                                               (1, 1, 1, 0, False), (1, 1, 3, 10, False))):
        cs = self.tick(i * 20, *self.pair(hold=req), self.msg('VMM_02', 0, {'ESP_Hold': vmm}),
                       self.msg('ESC_50', 0, {'Motion_State': motion}), self.msg('ESC_51', 0, {'VL_Radgeschw': speed}),
                       self.msg('ESP_21', 0, {'ESP_Haltebestaetigung': 1 - vmm}))
        self.assertEqual(cs.cruiseState.standstill, expected)
      self.assertFalse(self.tick(200, *self.pair(hold=1)).cruiseState.standstill)
      self.assertFalse(self.ci.CP.autoResumeSng)

  def test_display_reacquisition(self):
    self.setup_bus(2)

    def display():
      return self.msg('ACC_19', 2, {'Lead_Distance': 20, 'ACC_Wunschgeschw_02': 60})

    for t in range(0, 601, 60):
      self.tick(t, *self.pair(), display(), self.msg('LDW_02', 2, {}), self.msg('AWV_03', 2, {}))
    self.assertIsNotNone(self.ci.CS.observation)
    self.assertEqual(self.tick(620, *self.pair(6), display()).cruiseState.speed, 0.)
    self.assertIsNone(self.ci.CS.observation)
    self.assertEqual(self.tick(630, *self.pair()).cruiseState.speed, 0.)
    self.assertGreater(self.tick(640, *self.pair(), display()).cruiseState.speed, 0.)
    self.assertIsNone(self.ci.CS.observation)
    self.assertEqual(self.tick(1140, *self.pair()).cruiseState.speed, 0.)
