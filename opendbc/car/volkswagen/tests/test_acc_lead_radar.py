"""MQB Evo Gen 2 (Tiguan Mk3): the radar's own ACC lead (ACC_19) as the one radar point (radar_interface.py).

The radar sends no object list on CAN, only the car its ACC would follow in this lane: the radar interface tracks that
distance, derives the relative speed, corrects the 2.5 m to the car's centre, and never raises an error (a silent radar
only takes the point away). Where it is read: bus 0 with the camera harness on stock ACC, bus 2 at the gateway; never on
the camera harness with openpilot longitudinal (the radar is switched off there).
"""
import math
import unittest

from opendbc.can import CANPacker
from opendbc.car import Bus, gen_empty_fingerprint
from opendbc.car.can_definitions import CanData
from opendbc.car.volkswagen.carstate import CarState
from opendbc.car.volkswagen.interface import CarInterface
from opendbc.car.volkswagen.radar_interface import (ACC_LEAD_ADDR, ACC_LEAD_OFFSET, ACC_LEAD_SETTLE_S, ACC_LEAD_STALE_S,
                                                    AccLeadTracker, RadarInterface, acc_lead_radar)
from opendbc.car.volkswagen.values import CAR, DBC, RADAR_ACC_LEAD_STATE

DT = 0.06  # ACC_19 every ~60 ms on the owner's car


def tiguan(alpha_long=False, gateway=False):
  CP = CarInterface.get_params(CAR.VOLKSWAGEN_TIGUAN_MK3, gen_empty_fingerprint(), [], alpha_long, False, False)
  CP_SP = CarInterface.get_params_sp(CP, CAR.VOLKSWAGEN_TIGUAN_MK3, gen_empty_fingerprint(), [], alpha_long, False, False)
  if gateway:
    CarInterface.apply_gateway_harness(CP)
  return CP, CP_SP


class TestWhereTheRadarLeadIsRead(unittest.TestCase):
  def test_harness_and_longitudinal(self):
    for alpha_long, gateway, bus in ((False, False, 0), (True, False, None), (False, True, 2), (True, True, 2)):
      with self.subTest(alpha_long=alpha_long, gateway=gateway):
        CP, CP_SP = tiguan(alpha_long, gateway)
        assert acc_lead_radar(CP) == (bus is not None)
        RI = RadarInterface(CP, CP_SP)
        if bus is None:
          assert RI.rcp is None  # the radar is off: nothing to read
        else:
          assert RI.rcp is not None and RI.rcp.bus == bus and RI.trigger_msg == ACC_LEAD_ADDR

  def test_gen2_only(self):
    for platform in (CAR.VOLKSWAGEN_GOLF_MK8, CAR.VOLKSWAGEN_ID4_MK1):
      with self.subTest(platform=platform):
        CP = CarInterface.get_params(platform, gen_empty_fingerprint(), [], False, False, False)
        assert not acc_lead_radar(CP)


class TestAccLeadTracker(unittest.TestCase):
  def test_settles_then_tracks_distance_and_speed(self):
    tr = AccLeadTracker()
    outs = []
    for i in range(60):
      t = i * DT
      d = 60. - 5. * t
      d_meas = round(d / 0.17) * 0.17  # the signal's steps
      outs.append((t, d, tr.update(t, d_meas)))
    assert all(o is None for t, _, o in outs if t < ACC_LEAD_SETTLE_S - 1e-6)
    late = [(d, o) for t, d, o in outs if t > 1.5]
    assert late and all(o is not None for _, o in late)
    for d, (dd, vr) in late:
      assert abs(dd - d) < 0.3 and abs(vr + 5.) < 0.4, (d, dd, vr)

  def test_another_car_is_another_track(self):
    tr = AccLeadTracker()
    for i in range(30):
      tr.update(i * DT, 40.)
    first = tr.track_id
    assert tr.update(30 * DT, 20.) is None  # a jump: a new car, settling again
    assert tr.track_id != first
    for i in range(31, 45):
      out = tr.update(i * DT, 20.)
    assert out is not None and abs(out[0] - 20.) < 0.2

  def test_no_car_and_a_gap_reset(self):
    tr = AccLeadTracker()
    for i in range(30):
      tr.update(i * DT, 30.)
    assert tr.update(30 * DT, 0.) is None
    assert tr.update(31 * DT, 30.) is None  # starts over
    tr2 = AccLeadTracker()
    for i in range(30):
      tr2.update(i * DT, 30.)
    assert tr2.update(30 * DT + ACC_LEAD_STALE_S + 0.1, 30.) is None  # the radar was silent: starts over


class TestRadarInterfaceAccLead(unittest.TestCase):
  def setUp(self):
    self.CP, self.CP_SP = tiguan(alpha_long=True, gateway=True)
    self.RI = RadarInterface(self.CP, self.CP_SP)
    self.packer = CANPacker(DBC[self.CP.carFingerprint][Bus.pt])

  def frame(self, t, d, bus=2):
    addr, dat, b = self.packer.make_can_msg("ACC_19", bus, {"Lead_Distance": d})
    return [(int(t * 1e9), [CanData(addr, dat, b)])]

  def test_point_from_the_radar_lead(self):
    out = None
    for i in range(40):
      rr = self.RI.update(self.frame(i * DT, 30.))
      out = rr if rr is not None else out
      assert rr is None or not any(rr.errors.to_dict().values())
    assert out is not None and len(out.points) == 1
    pt = out.points[0]
    assert abs(pt.dRel - (30. - ACC_LEAD_OFFSET)) < 0.3 and abs(pt.vRel) < 0.3 and math.isnan(pt.yRel)
    assert RADAR_ACC_LEAD_STATE["available"]

  def test_no_car_no_point(self):
    rr = None
    for i in range(20):
      rr = self.RI.update(self.frame(i * DT, 0.)) or rr
    assert rr is not None and len(rr.points) == 0

  def test_other_bus_is_ignored_and_silence_is_no_error(self):
    for i in range(20):
      self.RI.update(self.frame(i * DT, 30.))
    assert RADAR_ACC_LEAD_STATE["available"]
    # the radar falls silent; other CAN keeps arriving on bus 0 (and an ACC_19 on the wrong bus)
    outs = []
    for i in range(20, 60):
      outs.append(self.RI.update(self.frame(i * DT, 30., bus=0)))
    assert not RADAR_ACC_LEAD_STATE["available"]
    sent = [o for o in outs if o is not None]
    assert sent and all(len(o.points) == 0 and not any(o.errors.to_dict().values()) for o in sent)

  def test_camera_harness_with_openpilot_longitudinal_reads_nothing(self):
    CP, CP_SP = tiguan(alpha_long=True, gateway=False)
    RI = RadarInterface(CP, CP_SP)
    assert RI.rcp is None and not RADAR_ACC_LEAD_STATE["available"]
    rr = None
    for i in range(20):
      rr = RI.update(self.frame(i * DT, 30., bus=0)) or rr
    assert rr is not None and len(rr.points) == 0


class TestCarStateWeather(unittest.TestCase):
  def test_fog_light_wipers_and_radar_lead_reach_car_state_sp(self):
    CP, CP_SP = tiguan()
    CP_IC = CarInterface.get_params_ic(CP, CAR.VOLKSWAGEN_TIGUAN_MK3, gen_empty_fingerprint(), [], False, False, False)
    from opendbc.car.volkswagen.tests.test_mqbevo_gen2 import _RecordingParser
    CS = CarState(CP, CP_SP, CP_IC)
    presets = {"QFK_01": {"LatCon_HCA_Status": next(iter(CS.CCP.hca_status_values))}, "Motor_51": {"TSK_Status": 2},
               "Motor_54": {"Engine_On": 1}, "Airbag_02": {"AB_Gurtschloss_FA": 3},
               "Licht_hinten_01": {"LH_Nebelschluss_aktiv": 1}, "Gateway_72": {"Wischer_vorne_aktiv": 1}}
    RADAR_ACC_LEAD_STATE["available"] = True
    _, ret_sp, _ = CS.update({bus: _RecordingParser(set(), presets) for bus in (Bus.pt, Bus.cam, Bus.alt)})
    assert ret_sp.rearFogLight and ret_sp.wipersActive and ret_sp.radarLeadAvailable

  def test_rear_fog_light_never_a_can_error(self):
    CP, CP_SP = tiguan()
    pt = CarState.get_can_parsers(CP, CP_SP)[Bus.pt]
    addr = pt.dbc.name_to_msg["Licht_hinten_01"].address
    assert addr in pt.addresses and pt.message_states[addr].ignore_alive


if __name__ == "__main__":
  unittest.main()
