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
COARSE_QUIET_S = 1.0       # after a step that did not show: no press at all for this long, in case it lands late
COARSE_RETRY_S = 10.       # ... and no fast step for this long
COARSE_MAX_UNSHOWN = 2     # this many steps that never showed in a drive turns fast steps off until the next drive


def coarse_step_lands(cluster_kph: int, target_kph: int, up: bool, min_kph: int) -> bool:
  """True when one rocker tap from cluster_kph cannot pass target_kph (nor go under min_kph) whatever the car makes
  of it: the next multiple of 10, a 10 km/h step or a 1 km/h step; an up tap even if applied twice."""
  if up:
    return cluster_kph + COARSE_UP_MARGIN_KPH <= target_kph
  return cluster_kph - COARSE_STEP_KPH >= max(target_kph, min_kph)


def coarse_step_shown(before_kph: int, now_kph: int, up: bool) -> bool | None:
  """Whether the car's set speed shows a step sent from before_kph: True as expected (1 to 10 km/h the right way),
  False if it moved otherwise, None while unchanged."""
  if now_kph == before_kph:
    return None
  moved = now_kph - before_kph
  return 0 < moved <= COARSE_STEP_KPH if up else -COARSE_STEP_KPH <= moved < 0


class IntelligentCruiseButtonManagementInterface(IntelligentCruiseButtonManagementInterfaceBase):
  def __init__(self, CP, CP_SP):
    super().__init__(CP, CP_SP)
    self.coarse_pending = None  # (set speed it was sent from, frame, up) until the car shows the step
    self.coarse_quiet_until = 0
    self.coarse_blocked_until = 0
    self.coarse_unshown = 0
    self.coarse_disabled = False  # for this drive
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
    before, sent, up = self.coarse_pending
    shown = coarse_step_shown(before, cluster, up)
    if shown is not None:
      self.coarse_pending = None
      if not shown:
        self._disable_coarse(f"a step from {before} km/h moved the set speed to {cluster}")
      return False
    if (self.frame - sent) * DT_CTRL < COARSE_SETTLE_S:
      return True
    self.coarse_pending = None
    self.coarse_unshown += 1
    self.coarse_quiet_until = self.frame + int(COARSE_QUIET_S / DT_CTRL)
    self.coarse_blocked_until = self.frame + int(COARSE_RETRY_S / DT_CTRL)
    if self.coarse_unshown >= COARSE_MAX_UNSHOWN:
      self._disable_coarse(f"{self.coarse_unshown} steps never showed in the set speed")
    return True

  def update(self, CC_SP, CS, packer, frame, CAN) -> list[CanData]:
    can_sends = []
    self.CC_SP = CC_SP
    self.ICBM = CC_SP.intelligentCruiseButtonManagement
    self.frame = frame

    send = self.ICBM.sendButton
    up = send in (SendButtonState.increase, SendButtonState.increaseCoarse)
    down = send in (SendButtonState.decrease, SendButtonState.decreaseCoarse)
    coarse_allowed = send in (SendButtonState.increaseCoarse, SendButtonState.decreaseCoarse) and self.CCS is mebcan and \
      not self.coarse_disabled and self.frame >= self.coarse_blocked_until

    # the car's set speed is read only around fast steps: plain +1 / -1 presses are sent exactly as before
    tracking = self.coarse_pending is not None or self.frame < self.coarse_quiet_until
    cluster = round(CS.out.cruiseState.speedCluster * CV.MS_TO_KPH) if (coarse_allowed or tracking) else 0
    if self.coarse_pending is not None and self._check_coarse_pending(cluster):
      return can_sends
    if self.frame < self.coarse_quiet_until:
      return can_sends

    # set and resume buttons are used to achieve +1 and -1 button presses
    # make sure cruise state is already enabled to not enable car cruise user unintended
    if CS.out.cruiseState.enabled and (up or down):
      if (self.frame - self.last_button_frame) * DT_CTRL > 0.2:
        coarse = coarse_allowed and coarse_step_lands(cluster, round(self.ICBM.vTarget), up, self.min_set_speed)
        can_sends.append(self.CCS.create_acc_buttons_control(packer, CAN, CS.gra_stock_values, up=up and not coarse,
                                                             down=down and not coarse, coarse_up=up and coarse,
                                                             coarse_down=down and coarse))
        self.last_button_frame = self.frame
        # tell carstate this frame is ours so its echo is not parsed as a driver set/resume (or +/-) press
        CS.own_button_frames_left = ICBM_OWN_BUTTON_ECHO_FRAMES
        if coarse:
          CS.own_coarse_frames_left = ICBM_OWN_BUTTON_ECHO_FRAMES
          self.coarse_pending = (cluster, self.frame, up)

    return can_sends
