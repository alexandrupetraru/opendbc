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
  TSK_RECOVERY_FRAMES = 300
  AWV_UNAVAILABLE_TIMEOUT_NS = 5_000_000_000

  def __init__(self):
    self.fault = False
    self.gateway_fault = False
    self.gateway_latched = False
    self.tsk_fault = False
    self.tsk_raw_fault = False
    self.radar = None
    self.tsk = None
    self.complete = False
    self.disagree = False
    self.hold_requested = False
    self.vmm_hold = False
    self.esp_hold = False
    self.awv_unavailable = None
    self.awv_unavailable_since = None
    self.sustained_awv_unavailable = False
    self.radar_batch = []
    self.tsk_batch = []
    self.frame = 0
    self.cruise_recovery_timer = 0

  def update(self, pt: TiguanParser, ext: TiguanParser, cs, gateway=False, drive_mode=True):
    # The gateway can substitute ACC frames on bus 0 while the radar on bus 2
    # reports a fault. TSK alone can remain in standby or regulation for minutes.
    radar_fresh = ext.fresh('ACC_18')
    tsk_fresh = pt.fresh('Motor_51')
    # A rejected mixed batch can still contain a valid frame. Inspect the
    # decoded values for latch/fault transitions, while freshness separately
    # determines whether controls may rely on the message.
    self.radar_batch = list(ext.vl_all['ACC_18']['ACC_Status_ACC'])
    self.tsk_batch = list(pt.vl_all['Motor_51']['TSK_Status'])
    # Panda can deliver ACC_18 and Motor_51 in alternating CAN packets. Use
    # the parser's persistent fresh value when this packet has only one.
    self.radar = self.radar_batch[-1] if self.radar_batch else (
      ext.vl['ACC_18']['ACC_Status_ACC'] if radar_fresh else None
    )
    self.tsk = self.tsk_batch[-1] if self.tsk_batch else (
      pt.vl['Motor_51']['TSK_Status'] if tsk_fresh else None
    )
    self.complete = radar_fresh and tsk_fresh and self.radar is not None and self.tsk is not None
    self.disagree = self.complete and self.radar != self.tsk

    # A gateway radar status 7 is irreversible for the lifetime of the state
    # instance. Status 6 remains a transient fault until a new healthy batch
    # arrives, even if that batch also contains a corrupt frame.
    if gateway and 7 in self.radar_batch:
      self.gateway_latched = True
    if self.radar_batch:
      if self.gateway_latched or 6 in self.radar_batch or 7 in self.radar_batch:
        self.gateway_fault = True
      else:
        self.gateway_fault = False

    # MQB Evo TSK can report a short fault while the car is off, while parked
    # with the EPB set, or shortly after a hard brake application. Require a
    # fresh healthy batch to clear the raw fault and a 300-frame recovery
    # window before it becomes a control fault.
    if self.tsk_batch:
      self.tsk_raw_fault = 6 in self.tsk_batch or 7 in self.tsk_batch
    engine_off = pt.fresh('Motor_54') and pt.vl['Motor_54']['Engine_On'] == 0
    transient_inhibit = engine_off or (cs.parkingBrake and not drive_mode) or cs.brakePressed
    if transient_inhibit:
      self.cruise_recovery_timer = self.frame
    self.tsk_fault = self.tsk_raw_fault and self.frame - self.cruise_recovery_timer >= self.TSK_RECOVERY_FRAMES

    # A single-frame AWV_Unavailable report is normal on this radar. A
    # sustained report is a real availability loss and must inhibit control.
    if ext.fresh('AWV_03', 1500):
      self.awv_unavailable = bool(ext.vl['AWV_03']['AWV_Unavailable'])
      if self.awv_unavailable:
        if self.awv_unavailable_since is None:
          self.awv_unavailable_since = ext.now
      else:
        self.awv_unavailable_since = None
    else:
      self.awv_unavailable = None
    if self.awv_unavailable_since is None:
      self.sustained_awv_unavailable = False
    elif ext.now - self.awv_unavailable_since >= self.AWV_UNAVAILABLE_TIMEOUT_NS:
      self.sustained_awv_unavailable = True

    self.fault = self.gateway_fault or self.tsk_fault or self.sustained_awv_unavailable
    cs.accFaulted = self.fault

    cruise = cs.cruiseState
    cruise.available = not self.fault and self.complete and self.radar in (2, 3, 4) and self.tsk in (2, 3, 4, 5)
    cruise.enabled = cruise.available and self.radar in (3, 4) and self.tsk in (3, 4, 5)
    # A request to hold does not establish that the brakes are holding. Observe
    # only corroborated stationary factory regulation, never infer resume intent.
    self.hold_requested = ext.fresh('ACC_18') and ext.vl['ACC_18']['ACC_Anforderung_HMS'] == 1
    self.vmm_hold = pt.fresh('VMM_02') and bool(pt.vl['VMM_02']['ESP_Hold'])
    self.esp_hold = pt.fresh('ESP_21') and bool(pt.vl['ESP_21']['ESP_Haltebestaetigung'])
    stopped = pt.fresh('ESC_51') and cs.standstill and pt.fresh('ESC_50') and pt.vl['ESC_50']['Motion_State'] == 3
    cruise.standstill = cruise.enabled and self.radar == self.tsk == 3 and stopped and self.hold_requested and self.vmm_hold
    self.frame += 1
