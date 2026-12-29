"""Factory radar target of the Tiguan Mk3, as one tracked point.

ACC_19 carries the range of the vehicle that VW's own ACC has selected, and nothing else: no speed, lateral position
or ID. Speed comes from tracking the target's position in the world, so that braking this car does not look like a
change in the target's speed. The object lists (tiguan_objects) only hold moving vehicles. They add the lateral
position and confirm a moving target, and are never required.

The constants were fitted on drives 125-129: range against the camera at standstill and while closing in, speed
against the smoothed track.
"""
import math
from bisect import bisect_right
from collections import deque
from dataclasses import dataclass

from opendbc.car import Bus, structs
from opendbc.car.common.conversions import Conversions as CV
from opendbc.car.volkswagen.tiguan_acc import TiguanParser
from opendbc.car.volkswagen.tiguan_objects import FRAMES, ObjectDecoder, Snapshot
from opendbc.car.volkswagen.values import DBC, CarControllerParams, NetworkLocation, VolkswagenFlags

DBC_SCALE = 0.17       # m per count in the DBC. Not corrected there, openpilot also sends this signal to the cluster
RANGE_SCALE = 0.20     # m per count, measured
RANGE_OFFSET = 3.55    # m, from the origin of the range to the front bumper
RANGE_DELAY = 0.2      # s, age of the range when it is received
MAX_COUNT = 1020       # highest seen is 999

ACCEL_NOISE = 2.0      # m/s^2, how hard the target is expected to brake or accelerate
RANGE_VAR = 0.12 ** 2  # m^2
SPEED_VAR = 64.        # (m/s)^2, a new target starts at this car's speed
JUMP = 2.5             # m off the prediction, or three deviations if more: another target
TIMEOUT = 0.35         # s without a range or wheel speed
SETTLE = 0.45          # s, the speed of a new target is only usable after this
MIN_DISTANCE = 0.3     # m

# While stock ACC drives and is content with the distance, it keeps 1.27 to 1.45 times the distance it shows for the
# selected level, at all speeds and for levels 2, 3 and 5
GAP_SCALE = 1.36
MAX_GAP = 68.                               # m, as shown. The signal is invalid from 69
MAX_ACCEL = 3.                              # m/s^2, neutral and error are above
SPEED_MARGIN = 1.                           # km/h above the set speed, where it brakes for that and not for a vehicle

OBJECT_LATERAL_BIAS = {"A": 1.0, "B": 0.3}  # m
OBJECT_RANGE_TOLERANCE = (3., 0.06)         # m, and as a fraction of the range
OBJECT_SPEED_TOLERANCE = 3.                 # m/s
MIN_MOVING_SPEED = 3.                       # m/s
ACC_ACTIVE = 3
ACC_FAULTS = (6, 7)
PUBLISH_STEP = 5                            # 20 Hz


def lead_range(value: float) -> float | None:
  """Distance from the front bumper for the DBC's Lead_Distance. None without a target."""
  count = value / DBC_SCALE
  return count * RANGE_SCALE - RANGE_OFFSET if 0.5 < count <= MAX_COUNT else None


@dataclass(frozen=True, slots=True)
class Target:
  track_id: int
  distance: float
  speed: float  # over ground
  age: float


class RangeTracker:
  """Constant velocity Kalman filter on the target's position in the world."""

  def __init__(self):
    self.track_id = -1
    self.odometer = 0.
    self.speed = 0.
    self.history: deque[tuple[float, float]] = deque(maxlen=40)
    self.reset()

  def reset(self) -> None:
    self.x: list[float] | None = None  # position, speed
    self.p = [0., 0., 0.]
    self.time = self.start = 0.

  def drive(self, t: float, speed: float) -> None:
    """Every wheel speed sample, before the ranges received with or after it."""
    if self.history:
      dt = t - self.history[-1][0]
      if not 0. < dt < TIMEOUT:
        self.history.clear()
        self.reset()
      else:
        self.odometer += dt * (self.speed + speed) / 2.
    self.speed = speed
    self.history.append((t, self.odometer))

  def _position(self, t: float) -> float | None:
    if not self.history or t < self.history[0][0]:
      return None
    i = bisect_right(self.history, (t, math.inf))
    t0, x0 = self.history[i - 1]
    if i == len(self.history):
      return x0 + self.speed * (t - t0) if t - t0 < TIMEOUT else None
    t1, x1 = self.history[i]
    return x0 + (x1 - x0) * (t - t0) / (t1 - t0)

  def measure(self, t: float, distance: float | None) -> None:
    car = self._position(t - RANGE_DELAY)
    if distance is None or car is None:
      self.reset()
      return
    z = car + distance
    dt = t - self.time
    if self.x is not None and not 0. < dt < TIMEOUT:
      self.reset()

    if self.x is not None:
      a, b, c = self.p
      q = ACCEL_NOISE ** 2
      a, b, c = a + 2. * dt * b + dt * dt * c + q * dt ** 4 / 4., b + dt * c + q * dt ** 3 / 2., c + q * dt * dt
      predicted = self.x[0] + self.x[1] * dt
      error = z - predicted
      if abs(error) <= max(JUMP, 3. * math.sqrt(a)):
        k0, k1 = a / (a + RANGE_VAR), b / (a + RANGE_VAR)
        self.x = [predicted + k0 * error, self.x[1] + k1 * error]
        self.p = [(1. - k0) * a, (1. - k0) * b, c - k1 * b]
        self.time = t
        return

    self.track_id += 1
    self.x, self.p = [z, self.speed], [.05, 0., SPEED_VAR]
    self.time = self.start = t

  def target(self, now: float) -> Target | None:
    if self.x is None or not 0. <= now - self.time < TIMEOUT or self.time - self.start < SETTLE:
      return None
    car = self._position(now)
    if car is None:
      return None
    speed = max(self.x[1], 0.)
    distance = self.x[0] + speed * (now - self.time + RANGE_DELAY) - car
    return Target(self.track_id, max(distance, MIN_DISTANCE), speed, self.time - self.start)


def confirm(target: Target, objects: Snapshot | None, path: float) -> float | None:
  """Lateral position of the moving vehicle the object lists have at the target. Left is positive."""
  lateral = None
  base, fraction = OBJECT_RANGE_TOLERANCE
  for track in objects.tracks if objects is not None else ():
    point = track.point
    if (point.vx > MIN_MOVING_SPEED and abs(point.vx - target.speed) < OBJECT_SPEED_TOLERANCE
        and abs(point.x - target.distance) < max(base, fraction * target.distance)):
      y = point.y - OBJECT_LATERAL_BIAS[track.bank]
      if lateral is None or abs(y - path) < abs(lateral - path):
        lateral = y
  return lateral


class TiguanRadar:
  """Receives only. Reads every CAN frame once, since card runs this at 100 Hz."""

  def __init__(self, CP):
    dbc = DBC[CP.carFingerprint][Bus.pt]
    bus = 2 if CP.networkLocation == NetworkLocation.gateway else 0
    self.wheel_speed_factor = CP.wheelSpeedFactor
    self.gear = "Gateway_73" if CP.flags & VolkswagenFlags.ALT_GEAR else "Getriebe_11"
    self.reverse = {raw for raw, name in CarControllerParams(CP).shifter_values.items() if name == "R"}
    self.pt = TiguanParser(dbc, [("ESC_51", 50), ("ESC_50", 50), (self.gear, float("nan"))], 0)
    self.acc = TiguanParser(dbc, [("ACC_18", 50), ("ACC_19", 16)], bus)
    self.wanted = {(0, addr) for addr in self.pt.addresses} | {(bus, addr) for addr in (*self.acc.addresses, *FRAMES)}
    self.objects = ObjectDecoder(bus)
    self.tracker = RangeTracker()
    self.now_ns = 0
    self.frame = 0
    self.valid = False

  def update(self, can_strings) -> structs.RadarDataT | None:
    for stamp, frames in can_strings:
      self._receive(stamp, [frame for frame in frames if (frame[2], frame[0]) in self.wanted])
    self.frame += 1
    return self._publish() if self.frame % PUBLISH_STEP == 0 else None

  def _receive(self, stamp: int, frames: list) -> None:
    self.now_ns = stamp
    self.pt.update([(stamp, frames)])
    self.acc.update([(stamp, frames)])
    pt_valid, acc_valid = self.pt.can_valid, self.acc.can_valid
    self.valid = pt_valid and acc_valid
    for address, data, src in frames:
      if address in FRAMES:
        self.objects.feed(stamp, src, address, data)

    t = stamp * 1e-9
    if self.pt.vl_all["ESC_51"]["VL_Radgeschw"]:
      wheels = self.pt.vl["ESC_51"]
      speed = sum(wheels[f"{wheel}_Radgeschw"] for wheel in ("VL", "VR", "HL", "HR")) / 4.
      self.tracker.drive(t, speed * CV.KPH_TO_MS * self.wheel_speed_factor)

    # Wheel speeds have no sign
    if self.pt.vl[self.gear]["GE_Fahrstufe"] in self.reverse or self.acc.vl["ACC_18"]["ACC_Status_ACC"] in ACC_FAULTS:
      self.tracker.reset()
    elif self.acc.vl_all["ACC_19"]["Lead_Distance"]:
      self.tracker.measure(t, lead_range(self.acc.vl["ACC_19"]["Lead_Distance"]))

  def _factory_acc(self) -> structs.RadarData.FactoryAcc:
    """VW's own ACC keeps calculating while openpilot drives, for the same vehicle and with the real relative speed."""
    ret = structs.RadarData.FactoryAcc()
    display, request = self.acc.vl["ACC_19"], self.acc.vl["ACC_18"]
    distance = lead_range(display["Lead_Distance"])
    level = int(display["ACC_Gesetzte_Zeitluecke"])
    shown = display[f"Zeitluecke_{level}"] if 1 <= level <= 5 else 0.
    if (distance is not None and request["ACC_Status_ACC"] == ACC_ACTIVE and request["ACC_Sollbeschleunigung_02"] <= MAX_ACCEL
        and 1. < shown < MAX_GAP and self.tracker.speed * CV.MS_TO_KPH < display["ACC_Wunschgeschw_02"] + SPEED_MARGIN):
      ret.active = True
      ret.accel = request["ACC_Sollbeschleunigung_02"]
      ret.distance = max(distance, MIN_DISTANCE)
      ret.gap = shown * GAP_SCALE
    return ret

  def _publish(self) -> structs.RadarDataT:
    ret = structs.RadarData()
    # No vehicle ahead is normal. VW's own fault states reach openpilot as accFaulted, see tiguan_acc.FactoryAcc
    if not self.valid:
      ret.errors.canError = True
      return ret

    ret.factoryAcc = self._factory_acc()
    target = self.tracker.target(self.now_ns * 1e-9)
    if target is not None:
      # Where this car is heading at the target, to choose between vehicles side by side
      yaw_rate = self.pt.vl["ESC_50"]["Yaw_Rate"] * (-1. if self.pt.vl["ESC_50"]["Yaw_Rate_Sign"] else 1.) * CV.DEG_TO_RAD
      path = 0.5 * yaw_rate / max(self.tracker.speed, MIN_MOVING_SPEED) * target.distance ** 2
      lateral = confirm(target, self.objects.latest(self.now_ns), path)

      point = structs.RadarData.RadarPoint()
      point.trackId = target.track_id
      point.dRel = target.distance
      point.yRel = 0. if lateral is None else lateral
      point.vRel = target.speed - self.tracker.speed
      point.selected = True
      point.corroborated = lateral is not None
      ret.points = [point]
    return ret
