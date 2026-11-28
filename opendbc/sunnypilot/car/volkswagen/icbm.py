"""
Copyright (c) 2021-, Haibin Wen, sunnypilot, and a number of other contributors.

This file is part of sunnypilot and is licensed under the MIT License.
See the LICENSE.md file in the root directory for more details.
"""

from opendbc.car import DT_CTRL, structs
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


# SCC-L fast steps: the rocker (GRA_Tip_Hoch / GRA_Tip_Runter) moves the set speed to the next multiple of 10 km/h
COARSE_STEP_KPH = 10
COARSE_SETTLE_S = 0.6  # s to wait for the car to show a 10 km/h step before the next press


def coarse_step_lands(cluster_kph: int, target_kph: int, up: bool, min_kph: int) -> bool:
  """True when one rocker tap from cluster_kph lands at or short of target_kph (never past it, never under the floor)."""
  if up:
    nxt = (cluster_kph // COARSE_STEP_KPH + 1) * COARSE_STEP_KPH
    return nxt <= target_kph
  nxt = ((cluster_kph - 1) // COARSE_STEP_KPH) * COARSE_STEP_KPH
  return target_kph <= nxt and nxt >= min_kph


class IntelligentCruiseButtonManagementInterface(IntelligentCruiseButtonManagementInterfaceBase):
  def __init__(self, CP, CP_SP):
    super().__init__(CP, CP_SP)
    self.coarse_pending = None  # the set speed a 10 km/h step was sent from, until the car shows the step
    self.min_set_speed = minimum_set_speed_kph(CP) or 30
    # MQB_EVO is a distinct flag from MEB and is never OR'd into it; without it, Evo cars fall
    # through to mqbcan. Matches the dispatch in carcontroller.py.
    if CP.flags & VolkswagenFlags.PQ:
      self.CCS = pqcan
    elif CP.flags & (VolkswagenFlags.MEB | VolkswagenFlags.MQB_EVO):
      self.CCS = mebcan
    else:
      self.CCS = mqbcan

  def update(self, CC_SP, CS, packer, frame, CAN) -> list[CanData]:
    can_sends = []
    self.CC_SP = CC_SP
    self.ICBM = CC_SP.intelligentCruiseButtonManagement
    self.frame = frame

    send = self.ICBM.sendButton
    up = send in (SendButtonState.increase, SendButtonState.increaseCoarse)
    down = send in (SendButtonState.decrease, SendButtonState.decreaseCoarse)
    coarse_allowed = send in (SendButtonState.increaseCoarse, SendButtonState.decreaseCoarse) and self.CCS is mebcan

    # set and resume buttons are used to achieve +1 and -1 button presses
    # make sure cruise state is already enabled to not enable car cruise user unintended
    if CS.out.cruiseState.enabled and (up or down):
      # the car's set speed is read only for fast steps: plain +1 / -1 presses are sent exactly as before
      cluster = round(CS.out.cruiseState.speedCluster * CV.MS_TO_KPH) if (coarse_allowed or self.coarse_pending is not None) else 0
      if self.coarse_pending is not None:
        # after a 10 km/h step, wait for the car to show it before the next press, so one step is never taken twice
        if cluster != self.coarse_pending and (self.frame - self.last_button_frame) * DT_CTRL < COARSE_SETTLE_S:
          self.coarse_pending = None
        elif (self.frame - self.last_button_frame) * DT_CTRL < COARSE_SETTLE_S:
          return can_sends
        else:
          self.coarse_pending = None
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
          self.coarse_pending = cluster
    else:
      self.coarse_pending = None

    return can_sends
