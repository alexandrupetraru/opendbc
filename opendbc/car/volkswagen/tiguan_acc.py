"""Factory ACC/AEB status and parser hygiene for the Tiguan Mk3."""
from collections import Counter

from opendbc.can import CANParser


class TiguanParser(CANParser):
  """Keep a rejected frame from leaving the previous sample looking healthy."""
  def __init__(self, dbc, messages, bus):
    super().__init__(dbc, messages, bus)
    self.rejected = set()
    self.now = 0
    self._valid = None

  @property
  def can_valid(self):
    # The base getter advances its debounce counter. The observer and the
    # interface must see the same result for a single parser update.
    if self._valid is None:
      self._valid = super().can_valid
    return self._valid

  def update(self, strings, sendcan=False):
    self._valid = None
    if strings and not isinstance(strings[0], list | tuple):
      strings = [strings]
    expected = Counter()
    packets = []
    for stamp, frames in strings:
      if stamp < self.now:
        self.rejected.update(self.addresses)
        return super().update([], sendcan)
      self.now = stamp
      accepted = []
      for addr, data, src in frames:
        if src != self.bus or addr not in self.message_states:
          continue
        expected[addr] += 1
        if len(data) == self.message_states[addr].size:
          accepted.append((addr, data, src))
      packets.append((stamp, accepted))
    updated = super().update(packets, sendcan)
    for addr, count in expected.items():
      field = self.message_states[addr].signals[0].name
      if len(self.vl_all[addr][field]) == count:
        self.rejected.discard(addr)
      else:
        self.rejected.add(addr)
    return updated

  def fresh(self, message, limit_ms=100):
    addr = self.dbc.name_to_msg[message].address
    times = self.message_states[addr].timestamps
    return bool(times) and addr not in self.rejected and 0 <= self.now - times[-1] < limit_ms * 1_000_000


class FactoryAcc:
  def __init__(self):
    self.fault = False
    self.gateway_fault = False
    self.gateway_latched = False
    self.tsk_fault = False
    self.radar = None
    self.tsk = None
    self.complete = False
    self.disagree = False
    self.hold_requested = False
    self.vmm_hold = False
    self.esp_hold = False
    self.awv_unavailable = None

  def update(self, pt: TiguanParser, ext: TiguanParser, cs, gateway=False):
    # The gateway can substitute ACC frames on bus 0 while the radar on bus 2
    # reports a fault. TSK alone can remain in standby or regulation for minutes.
    radar_fresh = ext.fresh('ACC_18')
    tsk_fresh = pt.fresh('Motor_51')
    radar_batch = ext.vl_all['ACC_18']['ACC_Status_ACC'] if radar_fresh else []
    tsk_batch = pt.vl_all['Motor_51']['TSK_Status'] if tsk_fresh else []
    self.radar = ext.vl['ACC_18']['ACC_Status_ACC'] if radar_fresh else None
    self.tsk = pt.vl['Motor_51']['TSK_Status'] if tsk_fresh else None
    self.complete = self.radar is not None and self.tsk is not None
    self.disagree = self.complete and self.radar != self.tsk

    # A gateway radar status 7 is irreversible for the lifetime of the state
    # instance. Status 6 remains a transient fault, including when a healthy
    # frame follows it in the same parser cycle.
    if radar_fresh:
      if gateway and 7 in radar_batch:
        self.gateway_latched = True
      if self.gateway_latched or self.radar in (6, 7) or any(v in (6, 7) for v in radar_batch):
        self.gateway_fault = True
      elif self.gateway_fault:
        self.gateway_fault = False
    if tsk_fresh:
      if self.tsk in (6, 7) or any(v in (6, 7) for v in tsk_batch):
        self.tsk_fault = True
      elif self.tsk_fault:
        self.tsk_fault = False
    self.fault = self.gateway_fault or self.tsk_fault
    cs.accFaulted = self.fault

    cruise = cs.cruiseState
    cruise.available = not self.fault and self.radar in (2, 3, 4) and self.tsk in (2, 3, 4)
    cruise.enabled = cruise.available and self.radar in (3, 4) and self.tsk in (3, 4)
    # A request to hold does not establish that the brakes are holding. Observe
    # only corroborated stationary factory regulation, never infer resume intent.
    self.hold_requested = ext.fresh('ACC_18') and ext.vl['ACC_18']['ACC_Anforderung_HMS'] == 1
    self.vmm_hold = pt.fresh('VMM_02') and bool(pt.vl['VMM_02']['ESP_Hold'])
    self.esp_hold = pt.fresh('ESP_21') and bool(pt.vl['ESP_21']['ESP_Haltebestaetigung'])
    stopped = pt.fresh('ESC_51') and cs.standstill and pt.fresh('ESC_50') and pt.vl['ESC_50']['Motion_State'] == 3
    cruise.standstill = cruise.enabled and self.radar == self.tsk == 3 and stopped and self.hold_requested and self.vmm_hold
    # AWV availability is a distinct, sometimes low-rate signal. It is neither a
    # decoded dashboard text nor proof of emergency braking availability.
    self.awv_unavailable = bool(ext.vl['AWV_03']['AWV_Unavailable']) if ext.fresh('AWV_03', 1500) else None
