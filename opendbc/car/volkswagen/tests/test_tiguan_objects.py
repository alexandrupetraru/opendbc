import math
import unittest

from opendbc.car.volkswagen.tiguan_objects import MS, ObjectDecoder


def record(local_id=1, ref=6, age=1, angle=0):
  return (local_id | ref << 8 | (6400 + 328) << 12 | (4096 - 24) << 34 | (2048 + 164) << 55 | (2048 - 8) << 73 |
          (2048 + angle) << 123 | 64 << 144 | 144 << 159 | 49 << 184 | age << 191)


EMPTY = 6400 << 12 | 4096 << 34 | 2048 << 55 | 2048 << 73 | 2048 << 123


def frames(counter, a=(), b=()):
  for addr, items in ((0xAF95400, a), (0xAF95409, b)):
    slots = [*items, *([EMPTY] * (10 - len(items)))]
    for i in range(5):
      data = (counter | 0xD0) << 8 | slots[2 * i] << 16 | slots[2 * i + 1] << 233
      yield addr + i, data.to_bytes(64, "little")


def feed(decoder, ms, packets, bus=2):
  result = []
  for address, data in packets:
    pair = decoder.feed(ms * MS, bus, address, data)
    if pair is not None:
      result.append(pair)
  return result


class TestTiguanObjects(unittest.TestCase):
  def test_slots_and_reference(self):
    decoder = ObjectDecoder(2)
    a = [record(i, i) for i in range(1, 10)] + [record(10, 1, angle=804)]
    pair, = feed(decoder, 0, reversed(list(frames(5, a, a))))
    self.assertEqual(len(pair.tracks), 20)
    self.assertEqual(len({t.generation for t in pair.tracks}), 20)
    self.assertEqual([t.bank for t in pair.tracks], ["A"] * 10 + ["B"] * 10)
    dx = (-2.25, -2.25, -2.25, 0, 2.25, 2.25, 2.25, 0, 0)
    dy = (-1, 0, 1, 1, 1, 0, -1, -1, 0)
    for i, t in enumerate(pair.tracks[:9]):
      p = t.point
      self.assertEqual((p.local_id, p.slot, p.reference, p.age, p.score_raw), (i + 1, i, i + 1, 1, 49))
      self.assertEqual((p.x, p.y, p.vx, p.vy, p.width, p.length), (10.25, -.75, 10.25, -.5, 2, 4.5))
      self.assertEqual(p.center, (10.25 + dx[i], -.75 + dy[i]))
    rotated = pair.tracks[-1].point
    self.assertAlmostEqual(rotated.heading, math.pi / 2, places=3)
    self.assertAlmostEqual(rotated.center[0], 11.25, places=2)
    self.assertAlmostEqual(rotated.center[1], -3, places=2)

  def test_identity_across_slots_wrap_saturation_and_reuse(self):
    decoder = ObjectDecoder(2)
    p, = feed(decoder, 0, frames(15, [record(1), record(2, age=125)], [record(2, age=125)]))
    q, = feed(decoder, 50, frames(0, [record(2, age=126)], [record(2, age=126)]))
    self.assertEqual([t.generation for t in p.tracks[1:]], [t.generation for t in q.tracks])
    r, = feed(decoder, 100, frames(1, [record(2, age=126)], [record(2)]))
    self.assertEqual(r.tracks[0].generation, q.tracks[0].generation)
    self.assertNotEqual(r.tracks[1].generation, q.tracks[1].generation)
    for time, seq in [(150, 3), (250, 4), (251, 5)]:
      last = r
      r, = feed(decoder, time, frames(seq, [record(2, age=126)]))
      self.assertNotEqual(r.tracks[0].generation, last.tracks[0].generation)
    feed(decoder, 301, frames(6))
    after, = feed(decoder, 351, frames(7, [record(2, age=126)]))
    self.assertNotEqual(r.tracks[0].generation, after.tracks[0].generation)

  def test_bus_and_freshness(self):
    with self.assertRaises(ValueError):
      ObjectDecoder(1)
    for bus in (0, 2):
      decoder = ObjectDecoder(bus)
      for wrong in (2 - bus, 1, bus + 128):
        self.assertFalse(feed(decoder, 1, frames(1), wrong))
      self.assertIsNone(decoder.latest(MS))
      pair, = feed(decoder, 50, frames(2), bus)
      self.assertEqual(pair.tracks, ())
      self.assertEqual(decoder.latest(199 * MS), pair)
      self.assertIsNone(decoder.latest(200 * MS))
      self.assertIsNone(decoder.latest(49 * MS))
      self.assertFalse(feed(decoder, 49, frames(3), bus))
      self.assertIsNone(decoder.latest(51 * MS))

  def test_malformed_pairs(self):
    f = list(frames(1))
    g = list(frames(2))
    bad = [f[:-1], f[:5] + g[5:], f[:2] + g[2:3] + f[3:], f[:1] + f, f[:5] + f,
           [(f[0][0], bytes(n)) for n in (63, 64, 65)] + f[1:], [(f[0][0], bytes(64))] + f[1:]]
    for items in ([record(), record()], [EMPTY, record()], [record(0)], [record(ref=0)], [record(ref=10)],
                  [record(age=0)], [record(age=127)]):
      bad.append(list(frames(1, items)))
    for packets in bad:
      decoder = ObjectDecoder(2)
      self.assertFalse(feed(decoder, 0, packets))
      self.assertIsNone(decoder.latest(1))
      self.assertTrue(feed(decoder, 50, g))
    for split, delay in ((4, 40), (5, 25)):
      decoder = ObjectDecoder(2)
      self.assertFalse(feed(decoder, 0, f[:split]))
      self.assertFalse(feed(decoder, delay, f[split:]))
      self.assertIsNone(decoder.latest(delay * MS))
    decoder = ObjectDecoder(2)
    self.assertTrue(feed(decoder, 0, f))
    self.assertFalse(feed(decoder, 1, f))
    self.assertIsNone(decoder.latest(MS))
