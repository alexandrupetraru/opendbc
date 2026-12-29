"""Offline ACC_19 observer adapted from alexandrupetraru/opendbc 9c709c1c (MIT). Superseded by tiguan_radar, whose
calibration is measured. Only for replays that reproduce earlier branches.
The cluster range has no lateral coordinate and is never published as a RadarPoint.
"""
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
