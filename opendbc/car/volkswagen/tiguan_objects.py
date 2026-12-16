"""Experimental, receive-only Tiguan Mk3 object lists. Never use as a RadarInterface.

Field meanings are inferred from recordings. No verified checksum, sensor health,
target selection or completeness information is available.
"""
import math
from dataclasses import dataclass

# The two lists have independent ID spaces, even when reporting the same vehicle.
FRAMES = {base + index: (name, index) for name, base in (("A", 0xAF95400), ("B", 0xAF95409)) for index in range(5)}
# Forward and left offsets from the center, in half-lengths and half-widths.
REFERENCE = ((0, 0), (1, 1), (1, 0), (1, -1), (0, -1), (-1, -1), (-1, 0), (-1, 1), (0, 1), (0, 0))
MS = 1_000_000

# Empty slots have zero physical values encoded in offset binary. A zero ID on
# an otherwise occupied slot, or a zero-filled payload, must not signal "empty".
_EMPTY_FIELDS = ((8, 4, 0), (12, 14, 6400), (34, 13, 4096), (55, 12, 2048), (73, 12, 2048),
                 (123, 12, 2048), (144, 8, 0), (159, 10, 0), (184, 7, 0), (191, 7, 0))
_EMPTY_MASK = sum(((1 << bits) - 1) << pos for pos, bits, _ in _EMPTY_FIELDS)
_EMPTY_VALUE = sum(value << pos for pos, _, value in _EMPTY_FIELDS)


@dataclass(frozen=True, slots=True)
class Object:
  local_id: int
  slot: int
  reference: int
  x: float
  y: float
  vx: float
  vy: float
  heading: float
  width: float
  length: float
  score_raw: int
  age: int

  @property
  def center(self) -> tuple[float, float]:
    # Code 9 is provisionally center-like. Keep the original point in all cases.
    u, v = REFERENCE[self.reference]
    dx, dy = u * self.length / 2, v * self.width / 2
    c, s = math.cos(self.heading), math.sin(self.heading)
    return self.x - dx * c + dy * s, self.y - dx * s - dy * c


@dataclass(frozen=True, slots=True)
class Track:
  bank: str
  generation: int  # Unique within this stream. A run of reports, not a physical vehicle ID.
  point: Object


@dataclass(frozen=True, slots=True)
class Snapshot:
  time_ns: int
  counter: int
  tracks: tuple[Track, ...]


def _decode(frames: dict[int, bytes]) -> list[Object] | None:
  records = []
  ids = set()
  for index in range(5):
    word = int.from_bytes(frames[index], "little")
    for offset in range(2):
      slot = index * 2 + offset
      p = word >> (16 + 217 * offset)
      local_id = p & 255
      if not local_id:
        if p & _EMPTY_MASK != _EMPTY_VALUE:
          return None
        continue
      ref, age = (p >> 8) & 15, (p >> 191) & 127
      if slot != len(records) or local_id in ids or not 1 <= ref <= 9 or not 1 <= age <= 126:
        return None
      ids.add(local_id)
      records.append(Object(local_id, slot, ref, (((p >> 12) & 16383) - 6400) / 32, (((p >> 34) & 8191) - 4096) / 32,
                            (((p >> 55) & 4095) - 2048) / 16, (((p >> 73) & 4095) - 2048) / 16,
                            (((p >> 123) & 4095) - 2048) / 512, ((p >> 144) & 255) / 32, ((p >> 159) & 1023) / 32,
                            (p >> 184) & 127, age))
  return records


class ObjectDecoder:
  """Consume received frames in timestamp order. Call once per frame, reset at segment boundaries."""

  def __init__(self, bus: int):
    if bus not in (0, 2):
      raise ValueError("Expected camera bus 0 or gateway bus 2")
    self.bus = bus
    self.rejected = 0
    self._generation = 0
    self._last_ns = -1
    self._partial: dict[str, tuple[int, int, dict[int, bytes]]] = {}
    self._complete: dict[str, tuple[int, int, list[Object]]] = {}
    self._previous: dict[tuple[str, int], Track] = {}
    self._times: dict[str, int] = {}
    self._pair: Snapshot | None = None

  def invalidate(self) -> None:
    self.rejected += 1
    self._partial.clear()
    self._complete.clear()
    self._previous.clear()
    self._pair = None

  def latest(self, now_ns: int) -> Snapshot | None:
    # None means unavailable. An empty tuple means ten coherent frames with zero IDs.
    if self._pair is not None and 0 <= now_ns - self._pair.time_ns < 150 * MS:
      return self._pair
    return None

  def feed(self, time_ns: int, bus: int, address: int, data: bytes) -> Snapshot | None:
    if bus != self.bus or address not in FRAMES:
      return None
    if time_ns < self._last_ns or len(data) != 64:
      self.invalidate()
      return None
    self._last_ns = time_ns
    bank, index = FRAMES[address]
    counter = data[1] & 15
    start, seq, frames = self._partial.get(bank, (time_ns, counter, {}))
    if counter != seq or time_ns - start >= 40 * MS:
      self.rejected += 1
      self._pair = None
      self._complete.pop(bank, None)
      start, frames = time_ns, {}
    if index in frames or (self._pair is not None and self._pair.counter == counter and time_ns - self._pair.time_ns < 85 * MS):
      self.invalidate()
      return None
    frames[index] = data
    self._partial[bank] = start, counter, frames
    if len(frames) < 5:
      return None
    del self._partial[bank]
    records = _decode(frames)
    if records is None:
      self.invalidate()
      return None
    if bank in self._complete:
      stamp, old_counter, _ = self._complete[bank]
      if old_counter == counter and time_ns - stamp < 85 * MS:
        self.invalidate()
        return None
      self.rejected += 1
      self._pair = None
    self._complete[bank] = time_ns, counter, records
    if len(self._complete) != 2:
      return None
    other = "B" if bank == "A" else "A"
    other_time, other_seq, _ = self._complete[other]
    if other_seq != counter or time_ns - other_time >= 25 * MS:
      del self._complete[other]
      self.rejected += 1
      self._pair = None
      return None

    consecutive = self._pair is not None and (self._pair.counter + 1) % 16 == counter
    current = {}
    for name in ("A", "B"):
      stamp, _, objects = self._complete[name]
      continuous = consecutive and 15 * MS <= stamp - self._times[name] <= 85 * MS
      for obj in objects:
        key = name, obj.local_id
        old = self._previous.get(key)
        if continuous and old is not None and obj.age == min(126, old.point.age + 1):
          generation = old.generation
        else:
          self._generation += 1
          generation = self._generation
        current[key] = Track(name, generation, obj)
      self._times[name] = stamp
    self._complete.clear()
    self._previous = current
    self._pair = Snapshot(time_ns, counter, tuple(current.values()))
    return self._pair
