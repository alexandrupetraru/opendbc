"""
Copyright (c) 2021-, Haibin Wen, sunnypilot, and a number of other contributors.

This file is part of sunnypilot and is licensed under the MIT License.
See the LICENSE.md file in the root directory for more details.
"""

from opendbc.car import DT_CTRL, structs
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


class IntelligentCruiseButtonManagementInterface(IntelligentCruiseButtonManagementInterfaceBase):
  def __init__(self, CP, CP_SP):
    super().__init__(CP, CP_SP)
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

    up = self.ICBM.sendButton == SendButtonState.increase
    down = self.ICBM.sendButton == SendButtonState.decrease

    # set and resume buttons are used to achieve +1 and -1 button presses
    # make sure cruise state is already enabled to not enable car cruise user unintended
    if CS.out.cruiseState.enabled and (up or down):
      if (self.frame - self.last_button_frame) * DT_CTRL > 0.2:
        can_sends.append(self.CCS.create_acc_buttons_control(packer, CAN, CS.gra_stock_values, up=up, down=down))
        self.last_button_frame = self.frame
        # tell carstate this frame is ours so its echo is not parsed as a driver set/resume press
        CS.own_button_frames_left = ICBM_OWN_BUTTON_ECHO_FRAMES

    return can_sends
