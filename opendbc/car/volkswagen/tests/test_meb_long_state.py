from types import SimpleNamespace
import unittest

from opendbc.can import CANPacker
from opendbc.can.dbc import DBC as DBCFile
from opendbc.car import Bus, structs
from opendbc.car.volkswagen import mebcan
from opendbc.car.volkswagen.values import CAR, DBC, CarControllerParams


LongCtrlState = structs.CarControl.Actuators.LongControlState


class TestMebLongStateMachine(unittest.TestCase):
  PLATFORMS = (
    CAR.VOLKSWAGEN_ID3_MK1,
    CAR.VOLKSWAGEN_ID3_MK2,
    CAR.VOLKSWAGEN_GOLF_MK8,
    CAR.AUDI_A3_MK4,
  )

  @staticmethod
  def make_state_machine(platform):
    CP = SimpleNamespace(carFingerprint=platform, flags=platform.config.flags)
    return mebcan.SunnypilotMebLongStateMachine(CP, CarControllerParams(CP))

  def test_driver_torque_max_matches_three_nm(self):
    for platform in self.PLATFORMS:
      with self.subTest(platform=platform):
        CP = SimpleNamespace(carFingerprint=platform, flags=platform.config.flags)
        self.assertEqual(CarControllerParams(CP).STEER_DRIVER_MAX, 300)

  @staticmethod
  def make_car_state(v_ego=10.0, available=True, acc_faulted=False, stock_aeb=False,
                     gas_pressed=False, brake_pressed=False, esp_hold=False, esp_standstill=False):
    out = SimpleNamespace(
      vEgo=v_ego,
      cruiseState=SimpleNamespace(available=available),
      accFaulted=acc_faulted,
      stockAeb=stock_aeb,
      gasPressed=gas_pressed,
      brakePressed=brake_pressed,
    )
    return SimpleNamespace(out=out, gateway_acc_fault=False, esp_hold_confirmation=esp_hold, esp_standstill=esp_standstill)

  @staticmethod
  def make_car_control(enabled=True, long_active=True, override=False, long_state=LongCtrlState.pid):
    return SimpleNamespace(
      enabled=enabled,
      longActive=long_active,
      cruiseControl=SimpleNamespace(override=override),
      actuators=SimpleNamespace(longControlState=long_state),
    )

  def test_tiguan_gateway_radar_fault_inhibits_stale_long_request(self):
    state = self.make_state_machine(CAR.VOLKSWAGEN_TIGUAN_MK3)
    CS = self.make_car_state()
    CC = self.make_car_control()
    assert state.update(CS, CC, 0.6)[0] == 0.6
    CS.out.accFaulted = CS.gateway_acc_fault = True
    CS.esp_hold_confirmation = CS.esp_standstill = True
    accel, status, hold, stopping, starting, held = state.update(CS, CC, 0.6)
    assert not state.acc_enabled and accel == state.CCP.ACCEL_INACTIVE
    assert status == 6 and hold == state.acc_hold_type_vals["LOESEN_UEBER_RAMPE"]
    assert not (stopping or starting or held)

  def test_tiguan_long_stop_waits_for_confirmed_hold_before_anfahren(self):
    state = self.make_state_machine(CAR.VOLKSWAGEN_TIGUAN_MK3)
    CS = self.make_car_state(v_ego=0.4)
    CC = self.make_car_control(long_state=LongCtrlState.stopping)

    accel, _, hold, braking, starting, held = state.update(CS, CC, -0.5)
    assert accel == -0.5 and hold == mebcan.ACC_HMS_HOLD and braking and not starting and not held

    # At standstill the factory controller clears ACC_Anhalten and stops applying negative accel before
    # VMM_02.ESP_Hold confirms the hold.
    CS.out.vEgo = 0.0
    CS.esp_standstill = True
    accel, _, hold, braking, starting, held = state.update(CS, CC, -0.5)
    assert accel == state.CCP.ACCEL_INACTIVE and hold == mebcan.ACC_HMS_HOLD
    assert not braking and not starting and held

    # A planner restart before VMM confirms must keep HALTEN, not skip directly to RAMP/positive accel.
    CC.actuators.longControlState = LongCtrlState.pid
    accel, _, hold, braking, starting, held = state.update(CS, CC, 0.3)
    assert accel == state.CCP.ACCEL_INACTIVE and hold == mebcan.ACC_HMS_HOLD
    assert not braking and not starting and held

    CS.esp_hold_confirmation = True
    accel, _, hold, braking, starting, held = state.update(CS, CC, 0.3)
    assert accel == 0.3 and hold == mebcan.ACC_HMS_RELEASE and starting and not braking and not held

    # ANFAHREN persists until ESC_50 reports motion; the hold manager clears ESP_Hold as soon as it is sent.
    CS.esp_hold_confirmation = False
    _, _, hold, _, starting, _ = state.update(CS, CC, 0.3)
    assert hold == mebcan.ACC_HMS_RELEASE and starting

    CS.esp_standstill = False
    CS.out.vEgo = 0.2
    accel, _, hold, braking, starting, _ = state.update(CS, CC, 0.3)
    assert accel == 0.3 and hold == mebcan.ACC_HMS_RAMP_RELEASE
    assert not braking and not starting

  def test_tiguan_initial_standstill_engagement_keeps_existing_launch_path(self):
    state = self.make_state_machine(CAR.VOLKSWAGEN_TIGUAN_MK3)
    CS = self.make_car_state(v_ego=0.0, esp_standstill=True)
    CC = self.make_car_control(long_state=LongCtrlState.pid)

    accel, _, hold, braking, starting, held = state.update(CS, CC, 0.3)
    assert accel == 0.3 and hold == mebcan.ACC_HMS_NO_REQUEST
    assert not braking and not starting and not held

  def test_tiguan_acc_18_matches_factory_hold_and_launch_fields(self):
    CP = SimpleNamespace(carFingerprint=CAR.VOLKSWAGEN_TIGUAN_MK3, flags=CAR.VOLKSWAGEN_TIGUAN_MK3.config.flags)
    packer = CANPacker(DBC[CP.carFingerprint][Bus.pt])
    acc18 = DBCFile(DBC[CP.carFingerprint][Bus.pt]).name_to_msg["ACC_18"]

    def decode(data):
      raw = int.from_bytes(data, "little")
      return {name: ((raw >> sig.start_bit) & ((1 << sig.size) - 1)) * sig.factor + sig.offset
              for name, sig in acc18.sigs.items()}

    _, data, _ = mebcan.create_acc_accel_control(
      packer, 0, CP, 2, True, 4.0, 4.0, 0.5, 0.5, mebcan.ACCEL_INACTIVE,
      mebcan.ACC_CTRL_ACTIVE, mebcan.ACC_HMS_HOLD, False, False, True, 0.0, False,
    )[0]
    sigs = decode(data)
    assert sigs["ACC_Anforderung_HMS"] == mebcan.ACC_HMS_HOLD
    assert sigs["ACC_Anhalten"] == 0 and sigs["ACC_Anfahren"] == 0
    assert abs(sigs["ACC_Sollbeschleunigung_02"] - mebcan.ACCEL_INACTIVE) < 0.01
    assert sigs["ACC_AKTIV_regelt"] == 0
    assert all(sigs[k] == 0 for k in ("ACC_zul_Regelabw_unten", "ACC_zul_Regelabw_oben",
                                      "ACC_neg_Sollbeschl_Grad_02", "ACC_pos_Sollbeschl_Grad_02"))

    _, data, _ = mebcan.create_acc_accel_control(
      packer, 0, CP, 2, True, 4.0, 4.0, 0.5, 0.5, 0.2,
      mebcan.ACC_CTRL_ACTIVE, mebcan.ACC_HMS_RELEASE, False, True, False, 0.0, False,
    )[0]
    sigs = decode(data)
    assert sigs["ACC_Anforderung_HMS"] == mebcan.ACC_HMS_RELEASE
    assert sigs["ACC_Anfahren"] == 0 and abs(sigs["ACC_Sollbeschleunigung_02"] - 0.2) < 0.01
    assert sigs["ACC_AKTIV_regelt"] == 0

  def test_disengage_clears_actionable_bits(self):
    for platform in self.PLATFORMS:
      with self.subTest(platform=platform):
        state = self.make_state_machine(platform)
        CS = self.make_car_state(v_ego=0.3)
        CC = self.make_car_control(long_state=LongCtrlState.stopping)

        accel, status, hold_type, braking_to_stop, leaving_standstill, held = state.update(CS, CC, -1.0)
        self.assertEqual(status, mebcan.ACC_CTRL_ACTIVE)
        self.assertEqual(hold_type, mebcan.ACC_HMS_HOLD)
        self.assertTrue(braking_to_stop)
        self.assertFalse(leaving_standstill)
        self.assertFalse(held)

        # controlsd can expose the previous stopping state for one transition
        # frame. No actionable bit may survive once longActive is false.
        CC.enabled = False
        CC.longActive = False
        accel, status, hold_type, braking_to_stop, leaving_standstill, held = state.update(CS, CC, -1.0)
        self.assertEqual(accel, state.CCP.ACCEL_INACTIVE)
        self.assertEqual(status, mebcan.ACC_CTRL_ENABLED)
        self.assertEqual(hold_type, mebcan.ACC_HMS_RAMP_RELEASE)
        self.assertFalse(braking_to_stop)
        self.assertFalse(leaving_standstill)
        self.assertFalse(held)
        self.assertFalse(state.acc_enabled)

  def test_hold_release_ramps_until_five_kph(self):
    for platform in self.PLATFORMS:
      with self.subTest(platform=platform):
        state = self.make_state_machine(platform)
        CS = self.make_car_state(v_ego=0.0, esp_standstill=True)
        CC = self.make_car_control(long_state=LongCtrlState.stopping)
        state.update(CS, CC, -1.0)

        CS.esp_hold_confirmation = True
        accel, _, hold_type, _, _, held = state.update(CS, CC, -1.0)
        self.assertEqual(accel, state.CCP.ACCEL_INACTIVE)
        self.assertEqual(hold_type, mebcan.ACC_HMS_HOLD)
        self.assertTrue(held)

        CC.actuators.longControlState = LongCtrlState.pid
        accel, _, hold_type, _, leaving_standstill, held = state.update(CS, CC, 0.2)
        self.assertEqual(accel, 0.2)
        self.assertEqual(hold_type, mebcan.ACC_HMS_RELEASE)
        self.assertTrue(leaving_standstill)
        self.assertFalse(held)

        CS.esp_hold_confirmation = False
        # HMS leaves hold after ANFAHREN, while ESC still reports standstill.
        _, _, hold_type, _, leaving_standstill, _ = state.update(CS, CC, 0.2)
        self.assertEqual(hold_type, mebcan.ACC_HMS_RELEASE)
        self.assertTrue(leaving_standstill)

        # End ANFAHREN as soon as ESC reports motion, even below the old 0.5 m/s latch.
        CS.esp_standstill = False
        CS.out.vEgo = 0.2
        accel, _, hold_type, braking_to_stop, leaving_standstill, _ = state.update(CS, CC, 0.2)
        self.assertEqual(accel, 0.2)
        self.assertEqual(hold_type, mebcan.ACC_HMS_RAMP_RELEASE)
        self.assertFalse(braking_to_stop)
        self.assertFalse(leaving_standstill)

        CS.out.vEgo = 1.0  # 3.6 km/h, below upstream's ramp release speed
        _, _, hold_type, braking_to_stop, leaving_standstill, _ = state.update(CS, CC, 0.2)
        self.assertEqual(hold_type, mebcan.ACC_HMS_RAMP_RELEASE)
        self.assertFalse(braking_to_stop)
        self.assertFalse(leaving_standstill)

        CS.out.vEgo = 1.5  # 5.4 km/h
        _, _, hold_type, _, _, _ = state.update(CS, CC, 0.2)
        self.assertEqual(hold_type, mebcan.ACC_HMS_NO_REQUEST)

  def test_no_drive_off_without_hold_confirmation(self):
    for platform in self.PLATFORMS:
      with self.subTest(platform=platform):
        state = self.make_state_machine(platform)
        CS = self.make_car_state(v_ego=0.0, esp_standstill=True)
        CC = self.make_car_control(long_state=LongCtrlState.pid)

        accel, _, hold_type, _, leaving_standstill, _ = state.update(CS, CC, 0.2)
        self.assertEqual(accel, 0.2)
        self.assertEqual(hold_type, mebcan.ACC_HMS_NO_REQUEST)
        self.assertFalse(leaving_standstill)

  def test_enabled_without_long_active_preserves_acc_session(self):
    for platform in self.PLATFORMS:
      with self.subTest(platform=platform):
        state = self.make_state_machine(platform)
        CS = self.make_car_state()
        CC = self.make_car_control(enabled=True, long_active=False, override=True)
        accel, status, hold_type, braking_to_stop, leaving_standstill, _ = state.update(CS, CC, 0.0)

        self.assertEqual(accel, 0.0)
        self.assertEqual(status, mebcan.ACC_CTRL_OVERRIDE)
        self.assertEqual(hold_type, mebcan.ACC_HMS_NO_REQUEST)
        self.assertFalse(braking_to_stop)
        self.assertFalse(leaving_standstill)
        self.assertTrue(state.acc_enabled)

  def test_gas_override_release_does_not_enter_standby(self):
    for platform in self.PLATFORMS:
      with self.subTest(platform=platform):
        state = self.make_state_machine(platform)
        CS = self.make_car_state()
        CC = self.make_car_control()

        accel, status, *_ = state.update(CS, CC, 0.4)
        self.assertEqual(accel, 0.4)
        self.assertEqual(status, mebcan.ACC_CTRL_ACTIVE)

        CS.out.gasPressed = True
        CC.longActive = False
        CC.cruiseControl.override = True
        accel, status, *_ = state.update(CS, CC, 0.0)
        self.assertEqual(accel, 0.0)
        self.assertEqual(status, mebcan.ACC_CTRL_OVERRIDE)

        # controlsd can clear the override before longActive resumes. CC.enabled
        # remains the stable ACC-session signal across this transition frame.
        CS.out.gasPressed = False
        CC.cruiseControl.override = False
        accel, status, *_ = state.update(CS, CC, 0.0)
        self.assertEqual(accel, 0.0)
        self.assertEqual(status, mebcan.ACC_CTRL_ACTIVE)
        self.assertNotEqual(accel, state.CCP.ACCEL_INACTIVE)
        self.assertTrue(state.acc_enabled)

        CC.longActive = True
        accel, status, *_ = state.update(CS, CC, 0.3)
        self.assertEqual(accel, 0.3)
        self.assertEqual(status, mebcan.ACC_CTRL_ACTIVE)

  def test_gas_override_from_hold_ramps_before_no_request(self):
    for platform in self.PLATFORMS:
      with self.subTest(platform=platform):
        state = self.make_state_machine(platform)
        CS = self.make_car_state(v_ego=0.0, esp_hold=True, esp_standstill=True)
        CC = self.make_car_control(long_state=LongCtrlState.stopping)
        state.update(CS, CC, -1.0)

        CS.out.gasPressed = True
        CC.longActive = False
        CC.cruiseControl.override = True
        for _ in range(state.RAMP_FRAMES):
          accel, status, hold_type, braking_to_stop, leaving_standstill, _ = state.update(CS, CC, 0.0)
          self.assertEqual(accel, 0.0)
          self.assertEqual(status, mebcan.ACC_CTRL_OVERRIDE)
          self.assertEqual(hold_type, mebcan.ACC_HMS_RAMP_RELEASE)
          self.assertFalse(braking_to_stop)
          self.assertFalse(leaving_standstill)

        _, _, hold_type, _, _, _ = state.update(CS, CC, 0.0)
        self.assertEqual(hold_type, mebcan.ACC_HMS_NO_REQUEST)

  def test_upstream_override_and_stock_aeb(self):
    for platform in self.PLATFORMS:
      with self.subTest(platform=platform):
        state = self.make_state_machine(platform)
        CS = self.make_car_state(gas_pressed=True)
        CC = self.make_car_control(enabled=True, long_active=False, override=True)
        accel, status, _, braking_to_stop, leaving_standstill, _ = state.update(CS, CC, 0.0)
        self.assertEqual(accel, 0.0)
        self.assertEqual(status, mebcan.ACC_CTRL_OVERRIDE)
        self.assertFalse(braking_to_stop)
        self.assertFalse(leaving_standstill)
        self.assertTrue(state.acc_enabled)

        state = self.make_state_machine(platform)
        CS = self.make_car_state(stock_aeb=True)
        CC = self.make_car_control(enabled=True, long_active=True)
        accel, status, _, braking_to_stop, leaving_standstill, _ = state.update(CS, CC, 0.5)
        self.assertEqual(accel, state.CCP.ACCEL_INACTIVE)
        self.assertEqual(status, mebcan.ACC_CTRL_ENABLED)
        self.assertFalse(braking_to_stop)
        self.assertFalse(leaving_standstill)
        self.assertFalse(state.acc_enabled)

  def test_acc_fault_uses_upstream_error_state(self):
    for platform in self.PLATFORMS:
      with self.subTest(platform=platform):
        state = self.make_state_machine(platform)
        CS = self.make_car_state(acc_faulted=True)
        CC = self.make_car_control()

        _, status, hold_type, _, _, _ = state.update(CS, CC, 0.0)
        self.assertEqual(status, mebcan.ACC_CTRL_ERROR)
        self.assertEqual(hold_type, mebcan.ACC_HMS_NO_REQUEST)
        self.assertTrue(state.acc_enabled)

  def test_stock_aeb_from_hold_ramps_and_disables_long(self):
    for platform in self.PLATFORMS:
      with self.subTest(platform=platform):
        state = self.make_state_machine(platform)
        CS = self.make_car_state(v_ego=0.0, esp_hold=True, esp_standstill=True)
        CC = self.make_car_control(long_state=LongCtrlState.stopping)
        state.update(CS, CC, -1.0)

        CS.out.stockAeb = True
        accel, status, hold_type, braking_to_stop, leaving_standstill, _ = state.update(CS, CC, 0.4)
        self.assertEqual(accel, state.CCP.ACCEL_INACTIVE)
        self.assertEqual(status, mebcan.ACC_CTRL_ENABLED)
        self.assertEqual(hold_type, mebcan.ACC_HMS_RAMP_RELEASE)
        self.assertFalse(braking_to_stop)
        self.assertFalse(leaving_standstill)
        self.assertFalse(state.acc_enabled)

  def test_aeb_inactive_field_split_preserves_wire_value(self):
    for platform in self.PLATFORMS:
      with self.subTest(platform=platform):
        CP = SimpleNamespace(carFingerprint=platform, flags=platform.config.flags)
        _, data, _ = mebcan.create_aeb_control(CANPacker(DBC[platform][Bus.pt]), 0, CP)

        # AWV_Unavailable is bit 17 and remains clear in the replacement.
        self.assertEqual((int.from_bytes(data, "little") >> 17) & 1, 0)
        # The adjacent explicit SET_ME_63 field preserves the old combined
        # seven-bit inactive wire value of 126.
        self.assertEqual((int.from_bytes(data, "little") >> 17) & 0x7F, 126)

  def test_disengage_message_matches_safety_contract(self):
    for platform in self.PLATFORMS:
      with self.subTest(platform=platform):
        CP = SimpleNamespace(carFingerprint=platform, flags=platform.config.flags)
        state = mebcan.SunnypilotMebLongStateMachine(CP, CarControllerParams(CP))
        CS = self.make_car_state(v_ego=0.3)
        CC = self.make_car_control(long_state=LongCtrlState.stopping)
        state.update(CS, CC, -1.0)

        CC.enabled = False
        CC.longActive = False
        accel, status, hold_type, braking_to_stop, leaving_standstill, held = state.update(CS, CC, -1.0)
        messages = mebcan.create_acc_accel_control(
          CANPacker(DBC[platform][Bus.pt]), 0, CP, 2, state.acc_enabled,
          4.0, 4.0, 0.0, 0.0, accel, status, hold_type,
          braking_to_stop, leaving_standstill, held, CS.out.vEgo * 3.6, False,
        )

        address, data, bus = messages[0]
        self.assertEqual((address, len(data), bus), (0x14D, 32, 0))
        self.assertEqual((data[7] >> 4) & 0x7, mebcan.ACC_CTRL_ENABLED)
        self.assertEqual(data[7] & 0x3, 0)  # ACC_Anfahren / ACC_Anhalten
        self.assertEqual((data[9] >> 5) & 0x7, mebcan.ACC_HMS_RAMP_RELEASE)


if __name__ == "__main__":
  unittest.main()
