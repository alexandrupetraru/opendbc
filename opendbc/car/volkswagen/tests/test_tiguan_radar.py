import unittest

from opendbc.can import CANPacker
from opendbc.car import Bus, gen_empty_fingerprint
from opendbc.car.common.conversions import Conversions as CV
from opendbc.car.volkswagen.interface import CarInterface
from opendbc.car.volkswagen.tests.test_tiguan_objects import frames as object_frames
from opendbc.car.volkswagen.tiguan import apply_manual_profile
from opendbc.car.volkswagen.tiguan_radar import (
  DBC_SCALE, GAP_SCALE, OBJECT_LATERAL_BIAS, RANGE_DELAY, RANGE_OFFSET, RANGE_SCALE, SETTLE, TIMEOUT, RangeTracker, lead_range,
)
from opendbc.car.volkswagen.values import CAR, DBC, CarControllerParams, NetworkLocation

MODEL = CAR.VOLKSWAGEN_TIGUAN_MK3
STEP = 0.02         # s, wheel speeds
RANGE_STEP = 3      # ranges at about 16 Hz


def raw_range(distance):
  """What the car would send, with its resolution. 0 without a target."""
  return 0. if distance is None else round((distance + RANGE_OFFSET) / RANGE_SCALE) * DBC_SCALE


class Drive:
  """This car and one target on a line. The range the car sends is RANGE_DELAY old."""

  def __init__(self, distance=60., speed=20., lead_speed=20.):
    self.t, self.x, self.v = 10., 0., speed
    self.lead_x, self.lead_v = distance, lead_speed
    self.past = []

  def step(self, accel=0., lead_accel=0.):
    self.t += STEP
    self.v = max(self.v + accel * STEP, 0.)
    self.lead_v = max(self.lead_v + lead_accel * STEP, 0.)
    self.x += self.v * STEP
    self.lead_x += self.lead_v * STEP
    self.past.append(self.distance)

  @property
  def distance(self):
    return self.lead_x - self.x

  @property
  def sent(self):
    i = len(self.past) - 1 - round(RANGE_DELAY / STEP)
    return self.past[i] if i >= 0 else None


class TestRangeTracker(unittest.TestCase):
  def run_drive(self, drive, seconds, tracker=None, visible=True, **accel):
    tracker = tracker or RangeTracker()
    out = []
    for i in range(round(seconds / STEP)):
      drive.step(**accel)
      tracker.drive(drive.t, drive.v)
      if i % RANGE_STEP == 0:
        tracker.measure(drive.t, lead_range(raw_range(drive.sent if visible else None)))
      target = tracker.target(drive.t)
      out.append((target, drive.distance, drive.lead_v))
    self.tracker = tracker
    return out

  def test_calibration(self):
    self.assertIsNone(lead_range(0.))
    self.assertIsNone(lead_range(1023 * DBC_SCALE))
    self.assertAlmostEqual(lead_range(100 * DBC_SCALE), 16.45)
    for distance in (0.5, 4., 77., 180.):
      self.assertAlmostEqual(lead_range(raw_range(distance)), distance, delta=RANGE_SCALE / 2 + 1e-6)

  def test_constant_speed_settles_before_use(self):
    out = self.run_drive(Drive(distance=80., speed=30., lead_speed=22.), 4.)
    first = next(i for i, (target, *_) in enumerate(out) if target is not None)
    self.assertGreaterEqual(first * STEP, SETTLE)
    self.assertLess(first * STEP, SETTLE + RANGE_DELAY + .15)
    self.assertAlmostEqual(out[first][0].speed, 22., delta=2.)
    for target, distance, speed in out[first + 25:]:
      self.assertAlmostEqual(target.distance, distance, delta=.4)
      self.assertAlmostEqual(target.speed, speed, delta=1.)
    self.assertEqual({target.track_id for target, *_ in out[first:]}, {out[-1][0].track_id})

  def test_braking_lead(self):
    drive = Drive(distance=50., speed=20., lead_speed=20.)
    self.run_drive(drive, 2.)
    track = self.tracker.track_id
    out = self.run_drive(drive, 2., self.tracker, lead_accel=-5.)
    self.assertEqual(self.tracker.track_id, track)
    for target, distance, speed in out[50:]:
      self.assertLess(target.speed - speed, 3.)  # about half a second late
      self.assertAlmostEqual(target.distance, distance, delta=1.2)

  def test_own_braking_does_not_move_a_stopped_target(self):
    drive = Drive(distance=70., speed=20., lead_speed=0.)
    self.run_drive(drive, 1.5)
    for target, distance, _ in self.run_drive(drive, 2.5, self.tracker, accel=-6.):
      self.assertLess(target.speed, .8)
      self.assertAlmostEqual(target.distance, distance, delta=.6)

  def test_another_target_starts_over(self):
    drive = Drive(distance=60., speed=20., lead_speed=20.)
    self.run_drive(drive, 2.)
    track = self.tracker.track_id
    drive.lead_x -= 25.
    drive.past = [distance - 25. for distance in drive.past]
    drive.lead_v = 14.
    out = self.run_drive(drive, 2., self.tracker)
    self.assertEqual(self.tracker.track_id, track + 1)
    new = [i for i, (target, *_) in enumerate(out) if target is not None and target.track_id == track + 1]
    self.assertGreaterEqual(new[0] * STEP, SETTLE)
    self.assertTrue(all(target is None for target, *_ in out[RANGE_STEP:new[0]]))
    self.assertAlmostEqual(out[-1][0].speed, 14., delta=1.)

  def test_dropout_ends_the_target(self):
    drive = Drive()
    self.run_drive(drive, 2.)
    self.assertIsNotNone(self.tracker.target(drive.t))
    self.assertIsNone(self.run_drive(drive, .1, self.tracker, visible=False)[-1][0])
    # Silence, not a report without a target
    self.run_drive(drive, 2., self.tracker)
    last = drive.t
    while drive.t < last + TIMEOUT + .1:
      drive.step()
      self.tracker.drive(drive.t, drive.v)
      if drive.t > last + TIMEOUT:
        self.assertIsNone(self.tracker.target(drive.t))
      elif drive.t < last + TIMEOUT / 2:
        self.assertAlmostEqual(self.tracker.target(drive.t).distance, drive.distance, delta=.5)

  def test_lost_wheel_speeds_end_the_target(self):
    for gap in (TIMEOUT + .01, -1.):
      drive = Drive()
      self.run_drive(drive, 2.)
      self.tracker.drive(drive.t + gap, drive.v)
      self.assertIsNone(self.tracker.target(drive.t + gap))


class TestTiguanRadar(unittest.TestCase):
  """Through the RadarInterface that card uses, with packed CAN frames."""

  def setUp(self):
    self.setup_bus(2)

  def setup_bus(self, bus, radar=True):
    self.bus = bus
    self.cp = CarInterface.get_params(MODEL, gen_empty_fingerprint(), [], True, False, False)
    apply_manual_profile(self.cp, 2, True, radar=radar)
    self.cp.networkLocation = NetworkLocation.gateway if bus == 2 else NetworkLocation.fwdCamera
    self.ri = CarInterface.RadarInterface(self.cp)
    self.pack = CANPacker(DBC[MODEL][Bus.pt]).make_can_msg
    self.drive = Drive()
    self.frame = 0
    self.gear, self.status, self.yaw_rate = "D", 3, 0.
    self.accel, self.level, self.shown_gap, self.set_speed = -1.2, 4, 40., 130.
    self.objects = None

  def wheels(self):
    speed = self.drive.v / CV.KPH_TO_MS / self.cp.wheelSpeedFactor
    return self.pack("ESC_51", 0, {f"{wheel}_Radgeschw": speed for wheel in ("VL", "VR", "HL", "HR")})

  def frames(self):
    gear = {name: raw for raw, name in CarControllerParams(self.cp).shifter_values.items()}
    result = {
      "ESC_51": self.wheels(),
      "ESC_50": self.pack("ESC_50", 0, {"Yaw_Rate": abs(self.yaw_rate), "Yaw_Rate_Sign": int(self.yaw_rate < 0.)}),
      "gear": self.pack(self.ri.tiguan.gear, 0, {"GE_Fahrstufe": gear[self.gear]}),
      "ACC_18": self.pack("ACC_18", self.bus, {"ACC_Status_ACC": self.status, "ACC_Sollbeschleunigung_02": self.accel}),
    }
    if self.frame % RANGE_STEP == 0:
      values = {"Lead_Distance": raw_range(self.drive.sent), "ACC_Gesetzte_Zeitluecke": self.level, "ACC_Wunschgeschw_02": self.set_speed}
      if 1 <= self.level <= 5:
        values[f"Zeitluecke_{self.level}"] = self.shown_gap
      result["ACC_19"] = self.pack("ACC_19", self.bus, values)
    return result

  def run_for(self, seconds, change=None, **accel):
    """The radar data of every 20 Hz step. change edits the frames before they are received."""
    out = []
    for _ in range(round(seconds / STEP)):
      self.drive.step(**accel)
      self.frame += 1
      frames = self.frames()
      if change is not None:
        change(frames)
      packet = list(frames.values())
      if self.objects is not None and self.frame % 3 == 0:
        y, bank = self.objects
        items = [vehicle(self.drive.distance, y, self.drive.lead_v, min(self.frame // 3, 126))]
        both = object_frames(self.frame // 3 % 16, **{bank: items})
        packet += [(address, data, self.bus) for address, data in both]
      stamp = round(self.drive.t * 1e9)
      # card runs at 100 Hz
      for batch in ([(stamp, packet)], []):
        rr = self.ri.update(batch)
        if rr is not None:
          out.append(rr)
    return out

  def test_one_selected_target_on_both_layouts(self):
    for bus in (2, 0):
      with self.subTest(bus=bus):
        self.setup_bus(bus)
        self.drive = Drive(distance=60., speed=20., lead_speed=12.)
        out = self.run_for(3.)
        self.assertEqual(len(out), 60)
        self.assertFalse(any(rr.errors.canError for rr in out[10:]))
        point, = out[-1].points
        self.assertTrue(point.selected)
        self.assertFalse(point.corroborated)
        self.assertEqual(point.yRel, 0.)
        self.assertAlmostEqual(point.dRel, self.drive.distance, delta=.8)
        self.assertAlmostEqual(point.vRel, -8., delta=.8)

  def test_request_of_the_factory_acc(self):
    for bus in (2, 0):
      with self.subTest(bus=bus):
        self.setup_bus(bus)
        self.drive = Drive(distance=60., speed=20., lead_speed=12.)
        acc = self.run_for(1.)[-1].factoryAcc
        self.assertTrue(acc.active)
        self.assertAlmostEqual(acc.accel, -1.2, delta=.01)
        self.assertAlmostEqual(acc.gap, 40. * GAP_SCALE, delta=.2)
        self.assertAlmostEqual(acc.distance, self.drive.sent, delta=.6)

  def test_request_is_there_before_the_speed_of_a_new_vehicle(self):
    self.drive.lead_x = 1e6
    empty = self.run_for(1., lambda f: f.update({"ACC_19": self.pack("ACC_19", self.bus, {"Lead_Distance": 0.})}) if "ACC_19" in f else None)
    self.assertFalse(empty[-1].factoryAcc.active)
    self.drive.lead_x, self.drive.lead_v = self.drive.x + 70., 0.
    self.drive.past = [70.] * 40
    out = self.run_for(.3)
    self.assertTrue(out[-1].factoryAcc.active)
    self.assertEqual(len(out[-1].points), 0)

  def test_no_request_without_a_reason(self):
    cases = {
      "standby": {"status": 2}, "overridden": {"status": 4}, "fault": {"status": 6}, "neutral": {"accel": 3.005}, "no level": {"level": 0},
      "unknown level": {"level": 7}, "no gap": {"shown_gap": 0.}, "invalid gap": {"shown_gap": 68.985}, "faster than the set speed": {"set_speed": 60.},
    }
    for name, change in cases.items():
      with self.subTest(name):
        self.setup_bus(2)
        for key, value in change.items():
          setattr(self, key, value)
        self.assertFalse(self.run_for(1.)[-1].factoryAcc.active)
    self.setup_bus(2)
    self.assertFalse(self.run_for(1., lambda f: f.pop("ACC_18"))[-1].factoryAcc.active)

  def test_no_vehicle_is_not_an_error(self):
    self.drive.lead_x = 1e6
    out = self.run_for(2., lambda f: f.update({"ACC_19": self.pack("ACC_19", self.bus, {"Lead_Distance": 0.})}) if "ACC_19" in f else None)
    self.assertFalse(any(rr.errors.canError or len(rr.points) for rr in out[10:]))

  def test_nothing_received_is_an_error_from_the_start(self):
    out = [rr for rr in (self.ri.update([]) for _ in range(20)) if rr is not None]
    self.assertEqual(len(out), 4)
    self.assertTrue(all(rr.errors.canError and not len(rr.points) for rr in out))

  def test_missing_short_or_corrupt_frames_are_an_error(self):
    def missing(name):
      return lambda f: f.pop(name, None)

    def edit(name, data):
      return lambda f: f.update({name: (f[name][0], data(bytes(f[name][1])), f[name][2])}) if name in f else None

    for name in ("ACC_18", "ACC_19", "ESC_51"):
      for kind, change in (("missing", missing(name)), ("short", edit(name, lambda d: d[:-1])),
                           ("corrupt", edit(name, lambda d: bytes([d[0] ^ 1]) + d[1:]))):
        if (name, kind) == ("ACC_19", "corrupt"):  # it has no checksum, see test_implausible_ranges
          continue
        with self.subTest(name=name, kind=kind):
          self.setup_bus(2)
          self.assertTrue(self.run_for(2.)[-1].points)
          out = self.run_for(1.5, change)
          self.assertTrue(out[-1].errors.canError)
          self.assertFalse(any(len(rr.points) for rr in out if rr.errors.canError))
          # A frozen range must not stay around until the error either
          self.assertFalse(any(len(rr.points) for rr in out[10:]))
          recovered = self.run_for(2.)[-1]
          self.assertFalse(recovered.errors.canError)
          self.assertTrue(recovered.points)

  def test_a_frozen_radar_is_an_error(self):
    self.assertTrue(self.run_for(2.)[-1].points)
    frozen = {}

    def freeze(f):
      for name in ("ACC_18", "ACC_19"):
        if name in f:
          f[name] = frozen.setdefault(name, f[name])

    out = self.run_for(1.5, freeze)
    self.assertTrue(out[-1].errors.canError)
    self.assertFalse(len(out[-1].points))

  def test_implausible_ranges_never_become_a_target(self):
    ranges = iter([20., 140., 60., 90., 5., 170., 45., 110.] * 10)
    self.assertTrue(self.run_for(2.)[-1].points)
    out = self.run_for(3., lambda f: f.update({"ACC_19": self.pack("ACC_19", self.bus, {"Lead_Distance": next(ranges)})}) if "ACC_19" in f else None)
    self.assertFalse(any(len(rr.points) for rr in out[2:]))

  def test_the_other_bus_is_ignored(self):
    out = self.run_for(2., lambda f: f.update({k: (f[k][0], f[k][1], 0) for k in ("ACC_18", "ACC_19") if k in f}))
    self.assertTrue(all(rr.errors.canError and not len(rr.points) for rr in out))

  def test_faults_and_reverse_drop_the_target(self):
    for name, value in (("status", 6), ("status", 7), ("gear", "R")):
      with self.subTest(name=name, value=value):
        self.setup_bus(2)
        self.assertTrue(self.run_for(2.)[-1].points)
        setattr(self, name, value)
        out = self.run_for(1.)
        self.assertFalse(any(len(rr.points) for rr in out[1:]))
        self.assertFalse(any(rr.errors.canError for rr in out))  # accFaulted covers the fault states
        setattr(self, name, {"status": 3, "gear": "D"}[name])
        self.assertFalse(any(len(rr.points) for rr in self.run_for(SETTLE - .1)))
        self.assertTrue(self.run_for(1.)[-1].points)

  def test_moving_vehicle_confirmed_by_the_object_lists(self):
    for bank, bias in OBJECT_LATERAL_BIAS.items():
      for y in (-3.5, 0., 3.5):
        with self.subTest(bank=bank, y=y):
          self.setup_bus(2)
          self.drive = Drive(distance=40., speed=15., lead_speed=14.)
          self.objects = (y + bias, bank.lower())
          point, = self.run_for(2.)[-1].points
          self.assertTrue(point.corroborated)
          self.assertAlmostEqual(point.yRel, y, delta=.05)
    # The list is never required, and never confirms something stopped
    self.objects = None
    point, = self.run_for(1.)[-1].points
    self.assertFalse(point.corroborated)
    self.setup_bus(2)
    self.drive = Drive(distance=60., speed=15., lead_speed=0.)
    self.objects = (0., "a")
    point, = self.run_for(2.)[-1].points
    self.assertFalse(point.corroborated)

  def test_off_is_the_empty_radar(self):
    self.setup_bus(2, radar=False)
    self.assertTrue(self.cp.radarUnavailable)
    self.assertIsNone(self.ri.tiguan)
    out = [self.ri.update([]) for _ in range(20)]
    self.assertEqual([i for i, rr in enumerate(out) if rr is not None], [4, 9, 14, 19])
    self.assertFalse(any(len(rr.points) or rr.errors.canError for rr in out if rr is not None))


def vehicle(x, y, vx, age):
  return (1 | 6 << 8 | round(6400 + x * 32) << 12 | round(4096 + y * 32) << 34 | round(2048 + vx * 16) << 55 | 2048 << 73 |
          2048 << 123 | 64 << 144 | 144 << 159 | 49 << 184 | max(age, 1) << 191)


if __name__ == "__main__":
  unittest.main()
