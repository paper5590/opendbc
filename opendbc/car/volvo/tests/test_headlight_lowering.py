import struct
import unittest

from opendbc.car import flexray_box as fb
from opendbc.car.volvo import headlight_lowering as hl

# frame 59 from VCU1 on a drive, first 8 bytes: counters 0 to 5
GENUINE = [bytes.fromhex(h) for h in ("000047d707a90000", "0000474a17a90000", "000047f027a90000",
                                      "0000476d37a90000", "000047d547a80000", "0000470457a90000")]


def with_checksum(frame) -> bytes:
  frame = bytearray(frame)
  frame[3] = hl.crc8_1d((frame[5], frame[4])) ^ hl.CRC_XOR[frame[4] >> 4]
  return bytes(frame)


def genuine(cycle, frame=GENUINE[0], source=fb.SRC_ECU):
  return (source, cycle, frame + bytes(24))


class TestFrame(unittest.TestCase):
  def test_checksum_of_genuine_frames(self):
    for frame in GENUINE:
      self.assertTrue(hl.checksum_ok(frame))

  def test_checksum_catches_a_changed_tilt(self):
    frame = bytearray(GENUINE[0])
    frame[5] ^= 1
    self.assertFalse(hl.checksum_ok(bytes(frame)))

  def test_payload(self):
    out = hl.build_payload(GENUINE[0], 250)
    self.assertEqual(len(out), 8)
    self.assertEqual(hl.tilt(out), 0x7A9 + 250)
    self.assertEqual(hl.counter(out), 2)
    self.assertTrue(hl.checksum_ok(out))
    self.assertEqual((out[:3], out[6:]), (GENUINE[0][:3], GENUINE[0][6:]))

  def test_counter_wraps_at_15(self):
    self.assertEqual(hl.counter(hl.build_payload(with_checksum(bytes.fromhex("000047ffe7a90000")), 0)), 1)

  def test_tilt_stays_in_range(self):
    high = with_checksum(bytes.fromhex("0000470007ff0000"))  # 0x7FF, then 0xFF0
    self.assertEqual(hl.tilt(hl.build_payload(with_checksum(bytes.fromhex("000047000ff00000")), 250)), 0xFFF)
    self.assertEqual(hl.tilt(hl.build_payload(high, 250)), 0x7FF + 250)


class TestBoxSetup(unittest.TestCase):
  def test_channels(self):
    for phase in range(hl.PHASES):
      args = hl.channel_configure_args(phase)
      self.assertEqual(args[:2], bytes([0x30, 14]))
      self.assertEqual(struct.unpack("<HHBBBBBBBBH", args[2:]), (59, 58, 0x08, 1, 3, phase, 0, 0, 0, 0, 0x700 + phase))

  def test_setup_commands(self):
    cmds = [c for c, _ in hl.SETUP_COMMANDS]
    self.assertEqual(cmds, [fb.CMD_CHANNEL_CONFIGURE] * 4 + [fb.CMD_INJECTOR_ENABLE])
    self.assertEqual(hl.SETUP_COMMANDS[-1][1], b"\x01")

  def test_route_is_every_cycle(self):
    self.assertEqual((hl.ROUTE.frame_id, hl.ROUTE.cycle_mask, hl.ROUTE.cycle_base), (59, 0, 0))


class TestPayloads(unittest.TestCase):
  def test_one_payload_per_phase_from_the_latest_frame(self):
    sends = hl.payloads([genuine(5, GENUINE[0]), genuine(6, GENUINE[1]), genuine(9, GENUINE[2])], bus=1, offset=150)
    self.assertEqual(sorted(a for a, _, _ in sends), [0x701, 0x702])
    by_id = {a: d for a, d, _ in sends}
    self.assertEqual(hl.counter(by_id[0x701]), 4)  # from cycle 9, counter 2, not cycle 5
    self.assertEqual(hl.tilt(by_id[0x701]), 0x7A9 + 150)
    self.assertTrue(all(b == 1 and len(d) == 8 for _, d, b in sends))

  def test_only_frames_from_vcu1(self):
    self.assertEqual(hl.payloads([genuine(4, source=fb.SRC_VEHICLE), genuine(4, source=fb.SRC_BYPASS)], bus=1, offset=100), [])

  def test_bad_checksum_skipped(self):
    frame = bytearray(GENUINE[0])
    frame[3] ^= 0xFF
    self.assertEqual(hl.payloads([genuine(4, bytes(frame))], bus=1, offset=100), [])

  def test_offsets_are_within_the_panda_limit(self):
    self.assertTrue(all(0 < offset <= hl.MAX_OFFSET for offset in hl.LEVELS))


class TestTiltHold(unittest.TestCase):
  """VCU1's tilt flickers by a count all the time; passed on lowered, the levelling keeps correcting (a motor noise
  every few seconds). The hold passes on real changes only"""
  def test_flicker_is_held(self):
    hold = hl.TiltHold()
    out = {hold.update(t) for t in [1965, 1964, 1965, 1965, 1964] * 100}
    self.assertEqual(out, {1965})

  def test_a_bigger_change_goes_through_at_once(self):
    hold = hl.TiltHold()
    hold.update(1965)
    self.assertEqual(hold.update(1965 + hl.HOLD_STEP), 1965 + hl.HOLD_STEP)
    self.assertEqual(hold.update(1965), 1965)

  def test_a_steady_one_count_change_goes_through_after_a_while(self):
    hold = hl.TiltHold()
    hold.update(1965)
    out = [hold.update(1966) for _ in range(hl.HOLD_FRAMES)]
    self.assertEqual(out[:-1], [1965] * (hl.HOLD_FRAMES - 1))
    self.assertEqual(out[-1], 1966)

  def test_flicker_restarts_the_wait(self):
    hold = hl.TiltHold()
    hold.update(1965)
    for _ in range(3):
      for _ in range(hl.HOLD_FRAMES - 1):
        hold.update(1966)
      self.assertEqual(hold.update(1965), 1965)
    self.assertEqual(hold.update(1966), 1965)

  def test_payloads_use_the_held_tilt(self):
    hold = hl.TiltHold()
    flicker = [GENUINE[0], with_checksum(bytes.fromhex("000047d707a80000")), GENUINE[1]]  # tilt 0x7A9, 0x7A8, 0x7A9
    tilts = set()
    for i, frame in enumerate(flicker * 4):
      sends = hl.payloads([genuine(i, frame)], bus=1, offset=100, hold=hold)
      tilts |= {hl.tilt(d) for _, d, _ in sends}
      self.assertTrue(all(hl.checksum_ok(d) for _, d, _ in sends))
    self.assertEqual(tilts, {0x7A9 + 100})

  def test_payload_with_a_given_tilt(self):
    out = hl.build_payload(GENUINE[0], 100, base=0x7A8)
    self.assertEqual(hl.tilt(out), 0x7A8 + 100)
    self.assertTrue(hl.checksum_ok(out))


class TestLevels(unittest.TestCase):
  def test_levels(self):
    # the setting: off, +50, +75, +100, +125. +125 is about 2.3% down in all on an XC40, inside the 2.5% the rules allow
    self.assertEqual(hl.LEVELS, (50, 75, 100, 125))

  def test_level_travels_in_alternative_experience(self):
    self.assertEqual(hl.alt_exp(0), 0)
    self.assertEqual(hl.alt_exp(1), hl.ALT_EXP)
    for level, offset in enumerate(hl.LEVELS, 1):
      self.assertTrue(hl.alt_exp(level) & hl.ALT_EXP)
      self.assertEqual(hl.offset(hl.alt_exp(level) | 64 | 256), offset)
    self.assertEqual(hl.offset(0), 0)
    self.assertEqual(hl.offset(hl.alt_exp(3) & ~hl.ALT_EXP), 0)  # the level bits alone don't lower anything

  def test_unknown_level_is_off(self):
    self.assertEqual(hl.alt_exp(5), 0)
    self.assertEqual(hl.alt_exp(-1), 0)


if __name__ == "__main__":
  unittest.main()
