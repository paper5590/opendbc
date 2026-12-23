import unittest

from opendbc.car import flexray_box as fb

BUS = 1
CONFIG = fb.FlexRayBoxConfig(BUS, (fb.FlexRayRoute(14, 3, 0), fb.FlexRayRoute(28, 3, 0)))
MS = 1_000_000


class TestProtocol(unittest.TestCase):
  def test_crc8_check_value(self):
    self.assertEqual(fb.crc8_j1850(b"123456789"), 0x4B)

  def test_heartbeat(self):
    good = fb.build_heartbeat(5, forward_all=True)
    hb = fb.parse_heartbeat(good)
    assert hb is not None
    self.assertEqual((hb.counter, hb.forward_all), (5, True))
    for bad in (good[:7], good + b"\x00", good[:7] + bytes([good[7] ^ 1]), fb.build_heartbeat(proto_major=2)):
      self.assertIsNone(fb.parse_heartbeat(bad))

  def test_forward_id(self):
    address = fb.forward_id(fb.SRC_ECU, 28, 4)
    self.assertEqual(address, 0x80000 | 1 << 17 | 28 << 6 | 4)
    self.assertEqual(fb.decode_forward_id(address), (fb.FWD_TAG_SINGLE, fb.SRC_ECU, 28, 4))
    for other in (0x340, fb.CANID_HEARTBEAT, fb.CANID_CMD_ACK):
      self.assertIsNone(fb.decode_forward_id(other))

  def test_subscribe_args(self):
    self.assertEqual(CONFIG.subscribe_args(), bytes([2, 2, 14, 0, 3, 0, 28, 0, 3, 0]))

  def test_too_many_routes(self):
    with self.assertRaises(ValueError):
      fb.FlexRayBoxConfig(BUS, tuple(fb.FlexRayRoute(i) for i in range(fb.SUB_MAX_ENTRIES + 1)))

  def test_route_forwarded(self):
    def frame(source=fb.SRC_ECU, frame_id=14, cycle=4, tag=fb.FWD_TAG_SINGLE, bus=BUS):
      return (fb.forward_id(source, frame_id, cycle, tag), b"x", bus)
    other_bus, control = frame(bus=0), (fb.CANID_HEARTBEAT, b"", BUS)
    dropped = [frame(source=fb.SRC_INJECTED), frame(cycle=5), frame(frame_id=15), frame(tag=fb.FWD_TAG_SEGMENTED)]
    out = fb.route_forwarded([(1, [frame(), other_bus, control, *dropped]), (2, [])], CONFIG)
    self.assertEqual(out, [(1, [(14, b"x", BUS), other_bus, control]), (2, [])])


class Box:
  """The box's side of the link, as far as the session depends on it"""
  def __init__(self):
    self.monitor, self.session = fb.FlexRayBoxMonitor(BUS), fb.FlexRayBoxSession(CONFIG)
    self.frame, self.counter = 0, 0
    self.alive, self.forwarding, self.forward_all = True, True, False
    self.ack_status: int | None = fb.ACK_OK
    self.replies = []

  def step(self, n=1):
    """n control frames; returns [(frame, command)], and checks the host heartbeat"""
    cmds = []
    for _ in range(n):
      rx, self.replies = self.replies, []
      if self.alive and self.frame % 10 == 0:
        rx.append((fb.CANID_HEARTBEAT, fb.build_heartbeat(self.counter, forward_all=self.forward_all), BUS))
        self.counter += 1
      if self.alive and self.forwarding:
        rx.append((fb.forward_id(fb.SRC_ECU, 14, 0), bytes(32), BUS))
      self.monitor.update([(self.frame * 10 * MS + 1, rx)])
      sends = self.session.update(self.frame, self.monitor)
      heartbeats = [s for s in sends if s[0] == fb.CANID_HOST_HEARTBEAT]
      assert len(heartbeats) == (self.frame % 10 == 0) and all(len(s[1]) == 12 and s[2] == BUS for s in heartbeats)
      for address, dat, bus in sends:
        if address == fb.CANID_CMD:
          assert bus == BUS and len(dat) == 64
          cmds.append((self.frame, dat[1]))
          self.last_cmd = dat
          if self.alive and self.ack_status is not None:
            self.replies.append((fb.CANID_CMD_ACK, bytes([dat[1], dat[2], self.ack_status]), BUS))
      self.frame += 1
    return cmds


class TestSession(unittest.TestCase):
  def test_subscribes_once(self):
    box = Box()
    self.assertEqual(box.step(1000), [(0, fb.CMD_SUBSCRIBE)])
    self.assertEqual(box.last_cmd, fb.build_cmd(fb.CMD_SUBSCRIBE, 1, CONFIG.subscribe_args()))

  def test_no_commands_without_box(self):
    box = Box()
    box.alive = False
    self.assertEqual(box.step(500), [])
    self.assertFalse(box.monitor.present)

  def test_retry_without_ack(self):
    box = Box()
    box.ack_status = None
    self.assertEqual([f for f, _ in box.step(250)], [0, 120, 240])

  def test_retry_when_refused(self):
    box = Box()
    box.ack_status = 1
    self.assertEqual([f for f, _ in box.step(110)], [0, 101])

  def test_mismatched_ack_ignored(self):
    box = Box()
    box.ack_status = None
    box.step()
    box.replies = [(fb.CANID_CMD_ACK, bytes([fb.CMD_SUBSCRIBE, 99, fb.ACK_OK]), BUS), (fb.CANID_CMD_ACK, b"", BUS)]
    box.step()
    self.assertFalse(box.session.subscribed)

  def test_resubscribes_after_reset(self):
    box = Box()
    box.step(100)
    box.counter = 7  # reboot: the counter jumps
    self.assertEqual(box.step(100), [(100, fb.CMD_SUBSCRIBE)])

  def test_resubscribes_when_forwarding_all(self):
    box = Box()
    box.step(100)
    box.forward_all = True
    self.assertEqual(box.step(5), [(100, fb.CMD_SUBSCRIBE)])

  def test_resubscribes_when_frames_stop(self):
    # e.g. the box dropped the subscription because it didn't hear the comma for a while
    box = Box()
    box.step(100)
    box.forwarding = False
    cmds = box.step(350)
    self.assertEqual(cmds[0], (200, fb.CMD_SUBSCRIBE))
    self.assertEqual(len(cmds), 3)  # about once per second, the FlexRay bus may just be asleep

  def test_resubscribes_after_disappearing(self):
    box = Box()
    box.step(100)
    box.alive = False
    self.assertEqual(box.step(150), [(200, fb.CMD_SUBSCRIBE)])
    box.step(150)
    self.assertFalse(box.monitor.present)
    box.alive = True
    self.assertEqual(len(box.step(50)), 1)


class TestProbe(unittest.TestCase):
  def _probe(self, frames):
    calls = []

    def can_recv(wait_for_one=False):
      return [[f for f in frames if calls[-1]]]
    found = fb.probe_flexray_box(can_recv, calls.append, BUS, timeout=0.02)
    return found, calls

  def test_found_on_obd_pins(self):
    self.assertEqual(self._probe([(fb.CANID_HEARTBEAT, fb.build_heartbeat(), BUS)]), (True, [True, False]))

  def test_not_found(self):
    good = fb.build_heartbeat()
    for frames in ([], [(fb.CANID_HEARTBEAT, good, 0)], [(fb.CANID_HEARTBEAT, good[:7] + b"\x00", BUS)], [(0x340, good, BUS)]):
      self.assertEqual(self._probe(frames), (False, [True, False]))
