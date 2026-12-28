import unittest

from opendbc.can import CANPacker
from opendbc.car import Bus, gen_empty_fingerprint
from opendbc.car.volkswagen.interface import CarInterface
from opendbc.car.volkswagen.tiguan import apply_manual_profile
from opendbc.car.volkswagen.tiguan_acc import FactoryAcc
from opendbc.car.volkswagen.values import CAR, DBC, NetworkLocation


class TestFactoryAcc(unittest.TestCase):
  def setup_bus(self, bus, alpha_long=False):
    self.bus = bus
    model = CAR.VOLKSWAGEN_TIGUAN_MK3
    cp = CarInterface.get_params(model, gen_empty_fingerprint(), [], False, False, False)
    cp.networkLocation = NetworkLocation.gateway if bus == 2 else NetworkLocation.fwdCamera
    if alpha_long:
      self.assertTrue(apply_manual_profile(cp, 2, True))
    self.ci = CarInterface(cp)
    self.msg = CANPacker(DBC[model][Bus.pt]).make_can_msg

  def tick(self, ms, *frames):
    return self.ci.update([(1_000_000_000 + ms * 1_000_000, list(frames))])

  def acc(self, radar=3, hold=0):
    return self.msg('ACC_18', self.bus, {'ACC_Status_ACC': radar, 'ACC_Anforderung_HMS': hold})

  def tsk(self, tsk=3):
    return self.msg('Motor_51', 0, {'TSK_Status': tsk})

  def pair(self, radar=3, tsk=3, hold=0):
    return (self.acc(radar, hold), self.tsk(tsk))

  def _corrupt_first_byte(self, frame):
    addr, data, bus = frame
    return addr, bytes([data[0] ^ 0x01]) + bytes(data[1:]), bus

  def tick_tsk(self, ms, tsk=7, engine_on=1, brake=0, epb=0):
    return self.tick(
      ms,
      self.msg('ACC_18', self.bus, {'ACC_Status_ACC': 3}),
      self.msg('Motor_51', 0, {'TSK_Status': tsk}),
      self.msg('Motor_54', 0, {'Engine_On': engine_on}),
      self.msg('Motor_14', 0, {'MO_Fahrer_bremst': brake}),
      self.msg('ESC_50', 0, {'EPB_Status': epb}),
    )

  def tick_condition(self, ms, condition):
    engine_on = 0 if condition == 'engine_off' else 1
    brake = 1 if condition == 'brake' else 0
    epb = 4 if condition == 'parking' else 0
    return self.tick_tsk(ms, tsk=7, engine_on=engine_on, brake=brake, epb=epb)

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

      self.setup_bus(bus)
      other = self.msg('ACC_18', 2 - bus, {'ACC_Status_ACC': 3})
      cs = self.tick(200, *self.pair(6, 2), other, (333, other[1], 128))
      self.assertTrue(cs.accFaulted and self.ci.CS.factory.disagree)
      self.assertFalse(cs.cruiseState.available or cs.cruiseState.enabled)
      self.assertTrue(self.tick(300).accFaulted)
      self.assertFalse(self.ci.CS.factory.complete)
      self.assertFalse(self.tick(320, *self.pair(2, 2)).accFaulted)
      self.assertTrue(self.tick(340, *self.pair()).cruiseState.enabled)

  def test_standby_and_shutoff_are_not_regulation(self):
    self.setup_bus(2)
    cases = ((1, 3, False, False, False), (2, 3, True, False, False), (3, 2, True, False, False),
             (5, 3, False, False, False), (3, 5, True, True, True))
    for i, (a, t, available, enabled, not_ready) in enumerate(cases):
      cs = self.tick(i * 20, *self.pair(a, t))
      self.assertEqual(cs.cruiseState.available, available)
      self.assertEqual(cs.cruiseState.enabled, enabled)
      self.assertEqual(cs.carNotReady, not_ready)
      self.assertFalse(cs.accFaulted)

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

  def test_gateway_status_7_latches_from_mixed_valid_corrupt_batch(self):
    self.setup_bus(2)
    good = self.msg('ACC_18', 2, {'ACC_Status_ACC': 7})
    motor = self.msg('Motor_51', 0, {'TSK_Status': 3})
    cs = self.tick(0, good, self._corrupt_first_byte(good), motor)
    self.assertTrue(self.ci.CS.factory.gateway_latched)
    self.assertTrue(cs.accFaulted)
    self.assertFalse(self.tick(20, *self.pair(2, 2)).cruiseState.enabled)

  def test_mixed_batch_does_not_clear_fault_without_a_new_healthy_frame(self):
    self.setup_bus(2)
    self.assertTrue(self.tick(0, *self.pair(6, 3)).accFaulted)
    self.assertTrue(self.tick(20).accFaulted)
    good = self.pair(2, 2)
    cs = self.tick(40, good[0], self._corrupt_first_byte(good[0]), good[1])
    self.assertFalse(self.ci.CS.factory.gateway_fault)
    self.assertFalse(self.ci.CS.factory.complete)
    self.assertFalse(cs.cruiseState.enabled)
    self.assertTrue(self.tick(60, *self.pair()).cruiseState.enabled)

  def test_tsk_fault_requires_recovery_window_and_clears_on_healthy_batch(self):
    self.setup_bus(2)
    cs = None
    for frame in range(FactoryAcc.TSK_RECOVERY_FRAMES):
      cs = self.tick_tsk(frame * 20, tsk=7)
      self.assertFalse(cs.accFaulted, frame)
    cs = self.tick_tsk(FactoryAcc.TSK_RECOVERY_FRAMES * 20, tsk=7)
    self.assertTrue(cs.accFaulted)
    self.assertFalse(self.tick_tsk(7000, tsk=2).accFaulted)

  def test_tsk_transient_inhibit_masks_engine_brake_and_parking_faults(self):
    for condition in ('engine_off', 'brake', 'parking'):
      with self.subTest(condition=condition):
        self.setup_bus(2)
        for frame in range(350):
          self.assertFalse(self.tick_condition(frame * 20, condition).accFaulted)
        for frame in range(FactoryAcc.TSK_RECOVERY_FRAMES - 1):
          self.assertFalse(self.tick_tsk(7000 + frame * 20, tsk=7).accFaulted)
        self.assertTrue(self.tick_tsk(7000 + (FactoryAcc.TSK_RECOVERY_FRAMES - 1) * 20, tsk=7).accFaulted)

  def test_sustained_awv_unavailable_has_hysteresis(self):
    self.setup_bus(2)
    for second in range(5):
      cs = self.tick(second * 1000, *self.pair(), self.msg('AWV_03', 2, {'AWV_Unavailable': 1}))
      self.assertFalse(cs.accFaulted)
    cs = self.tick(5000, *self.pair(), self.msg('AWV_03', 2, {'AWV_Unavailable': 1}))
    self.assertTrue(cs.accFaulted)
    self.assertTrue(self.ci.CS.factory.sustained_awv_unavailable)
    cs = self.tick(6000, *self.pair(), self.msg('AWV_03', 2, {'AWV_Unavailable': 0}))
    self.assertFalse(cs.accFaulted)

  def test_stale_acc18_inhibits_openpilot_longitudinal(self):
    self.setup_bus(2, alpha_long=True)
    self.assertTrue(self.tick(0, *self.pair()).cruiseState.enabled)
    cs = self.tick(120)
    self.assertFalse(self.ci.CS.factory.complete)
    self.assertTrue(cs.accFaulted)
    self.assertFalse(cs.cruiseState.enabled)
    self.assertTrue(cs.carNotReady)
    cs = self.tick(140, *self.pair())
    self.assertTrue(cs.cruiseState.enabled)
    cs = self.tick(160, *self.pair(radar=3, tsk=5))
    self.assertTrue(cs.cruiseState.available and cs.cruiseState.enabled and cs.carNotReady)

  def test_split_acc18_and_tsk_packets_stay_complete(self):
    self.setup_bus(2, alpha_long=True)
    acc, tsk = self.pair(radar=2, tsk=2)
    cs = self.tick(0, acc, tsk)
    self.assertTrue(cs.cruiseState.available)

    for frame in range(10):
      packet = self.acc(2) if frame % 2 == 0 else self.tsk(2)
      cs = self.tick(20 + frame * 20, packet)
      self.assertTrue(self.ci.CS.factory.complete, frame)
      self.assertEqual((self.ci.CS.factory.radar, self.ci.CS.factory.tsk), (2, 2))
      self.assertTrue(cs.cruiseState.available)
      self.assertFalse(cs.accFaulted or cs.carNotReady)

  def test_split_packets_still_fault_when_one_source_goes_stale(self):
    for stale in ('radar', 'tsk'):
      with self.subTest(stale=stale):
        self.setup_bus(2, alpha_long=True)
        acc, tsk = self.pair(radar=2, tsk=2)
        self.tick(0, acc, tsk)
        frame = self.acc(2) if stale == 'tsk' else self.tsk(2)
        self.assertFalse(self.tick(40, frame).accFaulted)
        frame = self.acc(2) if stale == 'tsk' else self.tsk(2)
        cs = self.tick(130, frame)
        self.assertFalse(self.ci.CS.factory.complete)
        self.assertTrue(cs.accFaulted and cs.carNotReady)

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

  def test_tiguan_hold_feedback(self):
    self.setup_bus(2, alpha_long=True)
    for state in range(16):
      with self.subTest(state=state):
        frame = self.msg('VMM_02', 0, {'ESP_Hold': 1, 'HMS_Status': state})
        self.assertEqual(frame[1][24] >> 4, state)
        self.tick(state * 20, *self.pair(), frame)
        self.assertTrue(self.ci.CS.esp_hold_confirmation)
        self.assertEqual(self.ci.CS.hms_holding, state == 1)

  def test_tiguan_hold_feedback_requires_fresh_accepted_frame(self):
    self.setup_bus(2, alpha_long=True)

    def held():
      return self.msg('VMM_02', 0, {'ESP_Hold': 1, 'HMS_Status': 1})

    self.tick(0, *self.pair(), held())
    self.assertTrue(self.ci.CS.hms_holding)
    self.tick(20, *self.pair(), self._corrupt_first_byte(held()))
    self.assertFalse(self.ci.CS.hms_holding)
    self.tick(40, *self.pair(), held())
    self.assertTrue(self.ci.CS.hms_holding)
    self.tick(140, *self.pair())
    self.assertFalse(self.ci.CS.hms_holding)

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
