"""
Copyright (c) 2021-, Haibin Wen, sunnypilot, and a number of other contributors.

This file is part of sunnypilot and is licensed under the MIT License.
See the LICENSE.md file in the root directory for more details.
"""

from opendbc.car import DT_CTRL, structs
from opendbc.car.carlog import carlog
from opendbc.car.common.conversions import Conversions as CV
from opendbc.car.can_definitions import CanData
from opendbc.car.volkswagen import pqcan, mqbcan, mebcan
from opendbc.car.volkswagen.values import VolkswagenFlags, ICBM_OWN_BUTTON_ECHO_FRAMES
from opendbc.sunnypilot.car.intelligent_cruise_button_management_interface_base import IntelligentCruiseButtonManagementInterfaceBase

SendButtonState = structs.IntelligentCruiseButtonManagement.SendButtonState

# The generic ICBM floor is 30 km/h. MQB Evo Gen 2 ACC accepts set speeds down to 20 km/h (a Tiguan Mk3 sets 20 by
# itself when engaged from standstill), which lets curve and speed-limit logic act in tight city corners.
ICBM_MIN_SET_SPEED_KPH_MQB_EVO_GEN2 = 20


def minimum_set_speed_kph(CP) -> int | None:
  """Lowest set speed ICBM may request on this platform, or None for the generic floor."""
  if CP.flags & VolkswagenFlags.MQB_EVO_GEN2:
    return ICBM_MIN_SET_SPEED_KPH_MQB_EVO_GEN2
  return None


# SCC-L fast steps: the rocker (GRA_Tip_Hoch / GRA_Tip_Runter). On this Tiguan a driver's tap moved the set speed
# to the next multiple of 10 km/h; what a tap sent by openpilot does is confirmed on the car before the owner turns
# Fast Steps on. Until then nothing here relies on it: a step is only taken where it cannot pass the target whether
# the car moves to the next multiple of 10, by 10, or by 1 (a first-stage press), and going up (the direction that
# could exceed the driver's speed) even if the car applied it twice. Every step must show in the car's set speed
# before the next press; a step that never shows, or moves the set speed the wrong way or by more than 10, turns
# fast steps off.
COARSE_STEP_KPH = 10
COARSE_UP_MARGIN_KPH = 20  # room an up step needs above the set speed: two steps still land at or under the target
COARSE_SETTLE_S = 0.6      # s for the car to show a step before it counts as not shown
COARSE_DOWN_WAIT_S = 0.3   # s a down step is waited for before 1 km/h presses down carry on (a late one lands lower)
COARSE_QUIET_S = 1.0       # after a step that did not show: no press at all for this long, in case it lands late
COARSE_RETRY_S = 10.       # ... and no fast step for this long
COARSE_MAX_UNSHOWN = 2     # this many steps that never showed in a drive turns fast steps off until the next drive
COARSE_WATCH_S = 1.0       # after an up step showed: no press, and the set speed must not move again (a second answer)
COARSE_WATCH_MIN_KPH = 5   # ... after a step of at least this; a car answering a tap by 1 km/h needs no watch
COARSE_TARGET_STABLE_FRAMES = 10  # an up step only toward a target that has held this long (never a stale one)


# A down press (SET, or the rocker) with the set speed well over the car's speed: this ACC (MQB Evo Gen 2) does not take
# 1 km/h or a step off, it takes the car's speed (as the cluster shows it, a few % over the real one). Fitted on 40 such
# answers in the owner's logs (2026-11-27 to 12-06): the set speed landed at v + 0.67 + 0.035 v km/h (p90 residual 0.5),
# from 4.5 km/h over the car's speed (mixed with -1 up to 7.5, nearly always past it). 70 -> 32 at 30 km/h when ICBM
# wanted a bend hold's 43, 70 -> 45 at 43 km/h when it wanted 57: the set speed then sat 11-12 km/h under what SCC-L
# asked for, and the car could not follow a car ahead pulling away.
SET_SNAP_GAP_KPH = 4.        # set speed this far over the car's speed: a down press may take the car's speed
SET_SNAP_LAND_KPH = 0.67     # where it lands: v + this + SET_SNAP_LAND_FRAC * v
SET_SNAP_LAND_FRAC = 0.035
SET_SNAP_LAND_TOL_KPH = 0.5  # p90 of the fit's residual


def set_press_snaps(CP) -> bool:
  """Whether this car's ACC answers a down press far over the car's speed with the car's speed (measured on Gen 2)."""
  return CP is not None and bool(getattr(CP, "flags", 0) & VolkswagenFlags.MQB_EVO_GEN2)


def set_press_landing_kph(v_kph: float) -> float:
  """Where a down press that takes the car's speed lands, most likely."""
  return v_kph + SET_SNAP_LAND_KPH + SET_SNAP_LAND_FRAC * v_kph


def down_press_may_undershoot(cluster_kph: float, target_kph: float, v_kph: float) -> bool:
  """True when a down press now may take the set speed under the target: it may take the car's speed, which is under
  the target. ICBM waits instead, until the car's speed has come up to where a press lands at or over the target, or
  the target is under it (a slowdown, where landing on the car's speed is the fastest way down)."""
  return cluster_kph - v_kph >= SET_SNAP_GAP_KPH and \
    target_kph > set_press_landing_kph(v_kph) - SET_SNAP_LAND_TOL_KPH


def coarse_step_lands(cluster_kph: int, target_kph: int, up: bool, min_kph: int) -> bool:
  """True when one rocker tap from cluster_kph cannot pass target_kph (nor go under min_kph) whatever the car makes
  of it: the next multiple of 10, a 10 km/h step or a 1 km/h step; an up tap even if applied twice."""
  if up:
    return cluster_kph + COARSE_UP_MARGIN_KPH <= target_kph
  return cluster_kph - COARSE_STEP_KPH >= max(target_kph, min_kph)


def coarse_step_shown(before_kph: int, now_kph: int, up: bool, snap_kph: float | None = None) -> bool | None:
  """Whether the car's set speed shows a step sent from before_kph: True as expected (1 to 10 km/h the right way, or
  for a down step sent far over the car's speed, the car's speed: snap_kph, set_press_landing_kph), False if it moved
  otherwise, None while unchanged."""
  if now_kph == before_kph:
    return None
  moved = now_kph - before_kph
  if up:
    return 0 < moved <= COARSE_STEP_KPH
  snapped = snap_kph is not None and moved < 0 and abs(now_kph - snap_kph) <= SET_SNAP_LAND_TOL_KPH + 1.
  return -COARSE_STEP_KPH <= moved < 0 or snapped


class IntelligentCruiseButtonManagementInterface(IntelligentCruiseButtonManagementInterfaceBase):
  def __init__(self, CP, CP_SP):
    super().__init__(CP, CP_SP)
    self.coarse_pending = None  # [set speed it was sent from, frame, up, 1 km/h presses since] until the car shows it
    self.coarse_quiet_until = 0
    self.coarse_blocked_until = 0
    self.coarse_unshown = 0
    self.coarse_disabled = False  # for this drive
    self.coarse_watch = None      # (set speed an up step landed on, until frame): it must not move again
    self.coarse_late = None       # (set speed, until frame) after an up step that did not show: it must not land late
    self.up_blocked_until = 0     # no up press at all until then (an up step may still land)
    self.target_last = None
    self.target_stable = 0
    self.min_set_speed = minimum_set_speed_kph(CP) or 30
    # MQB_EVO is a distinct flag from MEB and is never OR'd into it; without it, Evo cars fall
    # through to mqbcan. Matches the dispatch in carcontroller.py.
    if CP.flags & VolkswagenFlags.PQ:
      self.CCS = pqcan
    elif CP.flags & (VolkswagenFlags.MEB | VolkswagenFlags.MQB_EVO):
      self.CCS = mebcan
    else:
      self.CCS = mqbcan

  def _disable_coarse(self, why: str) -> None:
    if not self.coarse_disabled:
      carlog.warning(f"ICBM fast steps off for this drive: {why}")
    self.coarse_disabled = True

  def _check_coarse_pending(self, cluster: int) -> bool:
    """Follows a sent step until the car shows it. True while presses must wait."""
    before, sent, up, fine, snap = self.coarse_pending
    # our own 1 km/h presses down since the step (allowed after COARSE_DOWN_WAIT_S) are not the step's answer; the
    # last of them may still be on its way
    expected = before - fine
    snap_now = snap - fine if snap is not None else None
    shown = None if (fine and 0 <= cluster - expected <= 1) else coarse_step_shown(expected, cluster, up, snap_now)
    # our 1 km/h presses since a step sent far over the car's speed are answered with the car's speed too: the set speed
    # lands near the car's speed however many of them were sent
    if shown is False and snap is not None and coarse_step_shown(before, cluster, up, snap):
      shown = True
    if shown is not None:
      self.coarse_pending = None
      if not shown:
        self._disable_coarse(f"a step from {before} km/h moved the set speed to {cluster}")
      elif up and cluster - expected >= COARSE_WATCH_MIN_KPH:
        # a real step: a second, late answer to it could pass the target, so watch for one
        self.coarse_watch = (cluster, self.frame + int(COARSE_WATCH_S / DT_CTRL))
      return False
    if (self.frame - sent) * DT_CTRL < COARSE_SETTLE_S:
      # a down step that lands late can only land lower: 1 km/h presses down wait only COARSE_DOWN_WAIT_S for it
      return up or (self.frame - sent) * DT_CTRL < COARSE_DOWN_WAIT_S
    self.coarse_pending = None
    self.coarse_unshown += 1
    self.coarse_blocked_until = self.frame + int(COARSE_RETRY_S / DT_CTRL)
    if up:
      # it may still land: nothing up at all for a while, and if it does land, fast steps are off
      self.up_blocked_until = self.coarse_blocked_until
      self.coarse_late = (before, self.coarse_blocked_until)
      self.coarse_quiet_until = self.frame + int(COARSE_QUIET_S / DT_CTRL)
    # a down step that lands late can only land lower: 1 km/h presses down carry on
    if self.coarse_unshown >= COARSE_MAX_UNSHOWN:
      self._disable_coarse(f"{self.coarse_unshown} steps never showed in the set speed")
    return up

  def _forget_steps(self) -> None:
    self.coarse_pending = self.coarse_watch = self.coarse_late = None
    self.coarse_quiet_until = self.up_blocked_until = 0

  def update(self, CC_SP, CS, packer, frame, CAN) -> list[CanData]:
    can_sends = []
    self.CC_SP = CC_SP
    self.ICBM = CC_SP.intelligentCruiseButtonManagement
    self.frame = frame

    send = self.ICBM.sendButton
    up = send in (SendButtonState.increase, SendButtonState.increaseCoarse)
    down = send in (SendButtonState.decrease, SendButtonState.decreaseCoarse)
    coarse_allowed = send in (SendButtonState.increaseCoarse, SendButtonState.decreaseCoarse) and self.CCS is mebcan and \
      not self.coarse_disabled and self.frame >= self.coarse_blocked_until and self.coarse_pending is None

    target = round(self.ICBM.vTarget) if coarse_allowed else None
    self.target_stable = self.target_stable + 1 if (target is not None and target == self.target_last) else 0
    self.target_last = target

    # the car's set speed is read only around fast steps: plain +1 / -1 presses are sent exactly as before
    tracking = self.coarse_pending is not None or self.coarse_watch is not None or self.coarse_late is not None or \
      self.frame < max(self.coarse_quiet_until, self.up_blocked_until)
    if tracking and not CS.out.cruiseState.enabled:
      self._forget_steps()  # the ACC was cancelled (braking): a step it never got is not the car's fault
      tracking = False
    cluster = round(CS.out.cruiseState.speedCluster * CV.MS_TO_KPH) if (coarse_allowed or tracking) else 0

    if self.coarse_late is not None:
      before, until = self.coarse_late
      if cluster > before:
        self._disable_coarse(f"an up step from {before} km/h landed late, at {cluster}")
        self.coarse_late = None
      elif self.frame >= until:
        self.coarse_late = None
    if self.coarse_pending is not None and self._check_coarse_pending(cluster):
      return can_sends
    if self.coarse_watch is not None:
      landed, until = self.coarse_watch
      if cluster != landed:
        self._disable_coarse(f"the set speed moved again after an up step, {landed} -> {cluster}")
        self.coarse_watch = None
      elif self.frame < until:
        return can_sends
      else:
        self.coarse_watch = None
    if self.frame < self.coarse_quiet_until:
      return can_sends
    if up and self.frame < self.up_blocked_until:
      return can_sends

    # set and resume buttons are used to achieve +1 and -1 button presses
    # make sure cruise state is already enabled to not enable car cruise user unintended
    if CS.out.cruiseState.enabled and (up or down):
      if (self.frame - self.last_button_frame) * DT_CTRL > 0.2:
        coarse = coarse_allowed and coarse_step_lands(cluster, target, up, self.min_set_speed) and \
          (not up or self.target_stable >= COARSE_TARGET_STABLE_FRAMES)
        if coarse:
          can_sends.append(self.CCS.create_acc_buttons_control(packer, CAN, CS.gra_stock_values, coarse_up=up, coarse_down=down))
          CS.own_coarse_frames_left = ICBM_OWN_BUTTON_ECHO_FRAMES
          # a down step far over the car's speed may be answered with the car's speed: that is no wrong answer
          v_ego = getattr(CS.out, "vEgo", None)
          snap = None
          if down and v_ego is not None and set_press_snaps(self.CP) and cluster - v_ego * CV.MS_TO_KPH >= SET_SNAP_GAP_KPH:
            snap = set_press_landing_kph(v_ego * CV.MS_TO_KPH)
          self.coarse_pending = [cluster, self.frame, up, 0, snap]
        else:
          can_sends.append(self.CCS.create_acc_buttons_control(packer, CAN, CS.gra_stock_values, up=up, down=down))
          if self.coarse_pending is not None and down:
            self.coarse_pending[3] += 1
        self.last_button_frame = self.frame
        # tell carstate this frame is ours so its echo is not parsed as a driver set/resume (or +/-) press
        CS.own_button_frames_left = ICBM_OWN_BUTTON_ECHO_FRAMES

    return can_sends
