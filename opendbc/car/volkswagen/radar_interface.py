import math

from opendbc.can import CANParser
from opendbc.car import Bus, structs
from opendbc.car.interfaces import RadarInterfaceBase
from opendbc.car.common.conversions import Conversions as CV
from opendbc.car.volkswagen.values import DBC, CanBus, VolkswagenFlags, RADAR_ACC_LEAD_STATE

# MQB Evo Gen 2 (Tiguan Mk3 2024+): the radar sends no object list on CAN (no Strukturen_01; it talks to the camera over
# Ethernet). What it does send is the car its own ACC would follow in this lane, for the instrument cluster: ACC_19
# Lead_Distance (0.17 m steps, ~16.7 Hz, 0 for none), filled whether its ACC is engaged or only on standby. On the owner's
# drives it matched openpilot's camera lead to within 2-4 m up to 40 m, with no lag against the car's own motion on 19
# stopped-car approaches; beyond 70 m it reads ~10 m shorter than the camera. It has no speed and no lateral position:
# the speed comes from a constant-velocity filter on the distance (within 0.33 m/s of the camera's in half the frames,
# 1.4 m/s at p90 - mostly the camera's own noise), the lateral position is left unknown (NaN), as sunnypilot does for the
# Hyundai cruise lead. Its _Left/_Right distances were 0 on every drive. Errors are never raised from here: a radar
# that falls silent only takes the point away (openpilot drives on the camera, as before); radard decides how it is used.
ACC_LEAD_ADDR = 0x300           # ACC_19
# m: stopped behind a stopped car the radar reads 2.6 m more than the camera (median over 7 drives, 14,000 frames, p10-p90
# 2.0-3.3 m), the camera giving a normal ~3.5 m stopping gap: like the Gen 1 object list (DREL_FRONT_EDGE_MARGIN) the
# radar measures to the car's centre, not its rear bumper
ACC_LEAD_OFFSET = 2.5
ACC_LEAD_MIN_DIST = 0.5         # m: under this ACC_19 says there is no car
ACC_LEAD_MAX_DIST = 170.        # m: past this the 10-bit signal is saturated
ACC_LEAD_SETTLE_S = 0.5         # s a car is tracked before it is published: its speed needs that long
ACC_LEAD_JUMP = 4.              # m off the predicted distance (or ACC_LEAD_JUMP_FRAC of it, if more): another car
ACC_LEAD_JUMP_FRAC = 0.1
ACC_LEAD_STALE_S = 0.5          # s without ACC_19: the radar is silent
ACC_LEAD_Q = 4.0                # (m/s^2)^2: the filter's process noise, the lead's acceleration
ACC_LEAD_R = 0.03               # m^2: the filter's measurement noise (0.17 m steps)


def acc_lead_radar(CP) -> bool:
  """The radar's ACC lead (ACC_19) is on the bus and read: MQB Evo Gen 2 with the radar on. The camera harness sets
  DISABLE_RADAR on every start but only switches the radar off for openpilot longitudinal; at the gateway it stays on."""
  if not (CP.flags & VolkswagenFlags.MQB_EVO_GEN2):
    return False
  return not (CP.flags & VolkswagenFlags.DISABLE_RADAR and CP.openpilotLongitudinalControl)


class AccLeadTracker:
  """One car, the radar's ACC target: distance in, distance and relative speed out (a constant-velocity Kalman filter),
  a new track id whenever the distance jumps (another car) or the car was lost."""

  def __init__(self):
    self.track_id = -1
    self._next_id = 0
    self.reset()

  def reset(self) -> None:
    self.x = None  # [distance m, relative speed m/s]
    self.P = None
    self.t = 0.
    self.t0 = 0.

  def update(self, t: float, d: float) -> tuple[float, float] | None:
    """(distance, relative speed) once the track has settled, else None. t in s, d in m (0 for no car)."""
    if not (ACC_LEAD_MIN_DIST < d < ACC_LEAD_MAX_DIST):
      self.reset()
      return None
    if self.x is not None:
      dt = t - self.t
      pred = self.x[0] + self.x[1] * max(dt, 0.)
      if not (0. < dt < ACC_LEAD_STALE_S) or abs(d - pred) > max(ACC_LEAD_JUMP, ACC_LEAD_JUMP_FRAC * d):
        self.reset()
    if self.x is None:
      self.x = [d, 0.]
      self.P = [[1., 0.], [0., 25.]]
      self.t = self.t0 = t
      self.track_id = self._next_id
      self._next_id += 1
      return None
    dt = t - self.t
    self.t = t
    # predict
    x0, x1 = self.x[0] + self.x[1] * dt, self.x[1]
    p00, p01, p11 = self.P[0][0], self.P[0][1], self.P[1][1]
    q = ACC_LEAD_Q
    p00 = p00 + 2 * dt * p01 + dt * dt * p11 + q * dt ** 4 / 4
    p01 = p01 + dt * p11 + q * dt ** 3 / 2
    p11 = p11 + q * dt * dt
    # correct
    s = p00 + ACC_LEAD_R
    k0, k1 = p00 / s, p01 / s
    y = d - x0
    self.x = [x0 + k0 * y, x1 + k1 * y]
    self.P = [[(1 - k0) * p00, (1 - k0) * p01], [(1 - k0) * p01, p11 - k1 * p01]]
    if t - self.t0 < ACC_LEAD_SETTLE_S:
      return None
    return self.x[0], self.x[1]

# radar object drel is not end of radar facing side but probably the longitudinal center of object
# dbc drel offset of -3.6m is measured for a point mass type object (person)
# drel uncertainty statically subtracts something in beetwen the first half to end of a typical car length 
DREL_FRONT_EDGE_MARGIN = 1.5 # in m

RADAR_ADDR = 0x24F
NO_OBJECT_ID = 0
DISTANCE_STATUS_VALID = 0
RADAR_UNAVAILABLE_THRESH = 5
LANE_TYPES = ("Same_Lane", "Left_Lane", "Right_Lane")
SIGNAL_SETS = tuple(
  (
    f"{prefix}_ObjectID",
    f"{prefix}_Long_Distance",
    f"{prefix}_Lat_Distance",
    f"{prefix}_Rel_Velo",
  )
  for lane in LANE_TYPES
  for idx in (1, 2)
  for prefix in (f"{lane}_0{idx}",)
)


def get_radar_can_parser(CP):
  if not (CP.flags & (VolkswagenFlags.MEB | VolkswagenFlags.MQB_EVO)):
    return None

  if CP.flags & VolkswagenFlags.DISABLE_RADAR:
    return None

  if CP.flags & VolkswagenFlags.MQB_EVO_GEN2: # generation specific
    return None

  messages = [("Strukturen_01", 25)]
  return CANParser(DBC[CP.carFingerprint][Bus.radar], messages, 2)


def get_acc_lead_can_parser(CP):
  if not acc_lead_radar(CP):
    return None
  # the radar's end of the ADAS CAN: bus 0 with the camera harness, bus 2 at the gateway. NaN frequency: never a timeout
  # (a silent radar only takes the point away, see AccLeadTracker)
  return CANParser(DBC[CP.carFingerprint][Bus.pt], [("ACC_19", float('nan'))], CanBus(CP).ext)


class RadarInterface(RadarInterfaceBase):
  def __init__(self, CP, CP_SP):
    super().__init__(CP, CP_SP)

    self.updated_messages: set[int] = set()
    self.trigger_msg: int = RADAR_ADDR
    self._track_id_counter: int = 0
    self.radar_unavailable_cnt: int = 0

    self.radar_off_can: bool = CP.radarUnavailable
    self.rcp: CANParser | None = get_radar_can_parser(CP)

    # MQB Evo Gen 2: the radar's ACC lead as the one radar point (radarUnavailable stays True: no object list)
    self.acc_lead = acc_lead_radar(CP)
    self.acc_lead_tracker = AccLeadTracker()
    self.acc_lead_last_nanos = 0
    if self.acc_lead:
      self.rcp = get_acc_lead_can_parser(CP)
      self.trigger_msg = ACC_LEAD_ADDR
      self.radar_off_can = False
    RADAR_ACC_LEAD_STATE["available"] = False

    self._pts = self.pts

  def update(self, can_strings):
    """Entrypoint called by the vehicle loop every CAN tick."""
    if self.acc_lead:
      return self._update_acc_lead(can_strings)

    if self.radar_off_can or self.rcp is None:
      # no radar points: empty radar data at 20 Hz keeps radard running (what the base class did before it began
      # parsing whenever a parser exists)
      self.frame += 1
      return structs.RadarData() if self.frame % 5 == 0 else None

    vls = self.rcp.update(can_strings)
    self.updated_messages.update(vls)

    if self.trigger_msg not in self.updated_messages:
      return None

    radar_data = self._process_radar_frame()
    self.updated_messages.clear()
    return radar_data

  def _update(self, rcp, updated_messages):
    # the radar base's per-frame entry point (called by its update and by the car interface tests)
    if self.acc_lead:
      return self._acc_lead_frame()
    return self._process_radar_frame()

  def _update_acc_lead(self, can_strings):
    updated = self.rcp.update(can_strings)
    now = max((entry[0] for entry in can_strings if isinstance(entry, (list, tuple)) and len(entry) == 2), default=0)
    if ACC_LEAD_ADDR in updated:
      self.acc_lead_last_nanos = self.rcp.ts_nanos[ACC_LEAD_ADDR]["Lead_Distance"]
      RADAR_ACC_LEAD_STATE["available"] = True
      return self._acc_lead_frame()
    if now and (self.acc_lead_last_nanos == 0 or now - self.acc_lead_last_nanos > ACC_LEAD_STALE_S * 1e9):
      # the radar is silent: no point (empty radar data at 20 Hz keeps radard running and drops the track)
      RADAR_ACC_LEAD_STATE["available"] = False
      self.acc_lead_tracker.reset()
      self.frame += 1
      return structs.RadarData() if self.frame % 5 == 0 else None
    return None

  def _acc_lead_frame(self):
    ret = structs.RadarData()
    d = self.rcp.vl["ACC_19"]["Lead_Distance"]
    out = self.acc_lead_tracker.update(self.rcp.ts_nanos[ACC_LEAD_ADDR]["Lead_Distance"] * 1e-9, d)
    if out is not None:
      pt = structs.RadarData.RadarPoint()
      pt.trackId = self.acc_lead_tracker.track_id
      pt.dRel = max(out[0] - ACC_LEAD_OFFSET, 0.1)
      pt.yRel = float('nan')  # the radar's own lane, position unknown: radard takes it from the camera when they match
      pt.vRel = out[1]
      ret.points = [pt]
    return ret

  def _process_radar_frame(self):
    ret = structs.RadarData()

    if self.rcp is None:
      return ret

    if not self.rcp.can_valid:
      ret.errors.canError = True
      return ret

    msg = self.rcp.vl["Strukturen_01"]
    get = msg.__getitem__

    # Radar reports its overall validity via Distance_Status (0 = Valid, 3 = Invalid).
    # Treat consecutive invalid reports as a temporary radar unavailability, similar to Ford MRR.
    if get("Distance_Status") != DISTANCE_STATUS_VALID:
      self.radar_unavailable_cnt += 1
    else:
      self.radar_unavailable_cnt = 0

    if self.radar_unavailable_cnt >= RADAR_UNAVAILABLE_THRESH:
      self._pts.clear()
      ret.errors.radarUnavailableTemporary = True
      return ret

    active_objects: dict[int, tuple[float, float, float]] = {}
    for obj_id_sig, long_sig, lat_sig, vel_sig in SIGNAL_SETS:
      obj_id = get(obj_id_sig)
      if obj_id == NO_OBJECT_ID:
        continue

      if obj_id in active_objects:
        ret.errors.canError = True
        return ret

      active_objects[obj_id] = (
        get(long_sig),  # dRel
        get(lat_sig),   # yRel
        get(vel_sig),   # vRel
      )

    for obj_id, (d_rel, y_rel, v_rel) in active_objects.items():
      if obj_id not in self._pts:
        pt = structs.RadarData.RadarPoint()
        pt.trackId = self._track_id_counter
        self._track_id_counter += 1
        self._pts[obj_id] = pt
      else:
        pt = self._pts[obj_id]

      pt.dRel = d_rel - DREL_FRONT_EDGE_MARGIN
      pt.yRel = y_rel
      pt.vRel = v_rel

    inactive_ids = self._pts.keys() - active_objects.keys()
    for obj_id in inactive_ids:
      self._pts.pop(obj_id, None)

    ret.points = list(self._pts.values())
    return ret
