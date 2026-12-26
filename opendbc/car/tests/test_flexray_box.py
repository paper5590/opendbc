import unittest

from opendbc.car import flexray_box as fb

BUS = 1
CONFIG = fb.FlexRayBoxConfig(BUS, (fb.FlexRayRoute(14, 3, 0), fb.FlexRayRoute(28, 3, 0)))
MS = 1_000_000


class TestProtocol(unittest.TestCase):
  def test_crc8_check_value(self):
    self.assertEqual(fb.crc8_j1850(b"123456789"), 0x4B)

  def test_heartbeat_data_rate(self):
    hb = fb.parse_heartbeat(fb.build_heartbeat(3, data_rate=fb.DATA_RATE_5M))
    assert hb is not None
    self.assertEqual((hb.counter, hb.data_rate), (3, fb.DATA_RATE_5M))
    self.assertEqual(fb.parse_heartbeat(fb.build_heartbeat()).data_rate, fb.DATA_RATE_2M)

  def test_forward_time_faster_at_5m(self):
    self.assertLess(fb.forward_time_us(32, fb.DATA_RATE_5M), fb.forward_time_us(32))
    self.assertEqual(fb.forward_time_us(32), fb.forward_time_us(32, fb.DATA_RATE_2M))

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
  def __init__(self, setup=(), config=CONFIG):
    self.monitor, self.session = fb.FlexRayBoxMonitor(BUS), fb.FlexRayBoxSession(config, setup=setup)
    self.frame, self.counter = 0, 0
    self.rate, self.switches = fb.DATA_RATE_2M, True  # the box switches its link rate when asked
    self.alive, self.forwarding, self.forward_all = True, True, False
    self.ack_status: int | None = fb.ACK_OK
    self.replies = []

  def step(self, n=1):
    """n control frames; returns [(frame, command)], and checks the host heartbeat"""
    cmds = []
    for _ in range(n):
      rx, self.replies = self.replies, []
      if self.alive and self.frame % 10 == 0:
        rx.append((fb.CANID_HEARTBEAT, fb.build_heartbeat(self.counter, forward_all=self.forward_all, data_rate=self.rate), BUS))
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
            if dat[1] == fb.CMD_SET_DATA_RATE and self.ack_status == fb.ACK_OK and self.switches:
              self.rate = dat[4]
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


ALL_CYCLES = (1 << 64) - 1


SETUP = ((fb.CMD_CHANNEL_CONFIGURE, b"chan"), (fb.CMD_INJECTOR_ENABLE, b"\x01"))


class TestSetup(unittest.TestCase):
  def test_setup_after_subscribe(self):
    box = Box(SETUP)
    self.assertFalse(box.session.ready)
    self.assertEqual([c for _, c in box.step(500)], [fb.CMD_SUBSCRIBE, fb.CMD_CHANNEL_CONFIGURE, fb.CMD_INJECTOR_ENABLE])
    self.assertEqual(box.last_cmd, fb.build_cmd(fb.CMD_INJECTOR_ENABLE, 3, b"\x01"))
    self.assertTrue(box.session.ready)

  def test_no_setup_by_default(self):
    box = Box()
    box.step(500)
    self.assertTrue(box.session.ready)

  def test_setup_again_after_reset(self):
    box = Box(SETUP)
    box.step(100)
    box.counter = 7
    self.assertEqual([c for _, c in box.step(100)], [fb.CMD_SUBSCRIBE, fb.CMD_CHANNEL_CONFIGURE, fb.CMD_INJECTOR_ENABLE])
    self.assertTrue(box.session.ready)

  def test_not_ready_while_setting_up_again(self):
    box = Box(SETUP)
    box.step(100)
    box.counter = 7
    box.step(1)  # sees the reset, sends SUBSCRIBE
    self.assertFalse(box.session.ready)

  def test_refused_setup_starts_over(self):
    box = Box(SETUP)
    box.step(1)  # SUBSCRIBE, acked
    box.ack_status = 5
    box.step(3)
    self.assertFalse(box.session.ready)
    box.ack_status = fb.ACK_OK
    box.step(300)
    self.assertTrue(box.session.ready)


CONFIG_5M = fb.FlexRayBoxConfig(BUS, CONFIG.routes, data_rate=fb.DATA_RATE_5M)


class TestDataRate(unittest.TestCase):
  def test_stays_at_2m_by_default(self):
    self.assertNotIn(fb.CMD_SET_DATA_RATE, [c for _, c in Box().step(1000)])

  def test_asks_for_5m_once_set_up(self):
    box = Box(SETUP, config=CONFIG_5M)
    cmds = box.step(1000)
    self.assertEqual([c for _, c in cmds], [fb.CMD_SUBSCRIBE, fb.CMD_CHANNEL_CONFIGURE, fb.CMD_INJECTOR_ENABLE, fb.CMD_SET_DATA_RATE])
    self.assertEqual(box.last_cmd[4], fb.DATA_RATE_5M)
    self.assertEqual(box.rate, fb.DATA_RATE_5M)

  def test_no_command_while_the_panda_follows(self):
    box = Box(config=CONFIG_5M)
    cmds = box.step(10)
    rate_frame = next(f for f, c in cmds if c == fb.CMD_SET_DATA_RATE)
    box.forwarding = False  # makes the session want to subscribe again
    later = box.step(300)
    self.assertGreaterEqual(later[0][0] - rate_frame, fb.RATE_SETTLE)

  def test_retries_when_the_box_falls_back_at_most_3_times(self):
    box = Box(config=CONFIG_5M)
    box.switches = False  # it acks, but stays at 2M (e.g. no BRS frame from the panda)
    frames = [f for f, c in box.step(15000) if c == fb.CMD_SET_DATA_RATE]
    self.assertEqual(len(frames), fb.RATE_MAX_ATTEMPTS)
    self.assertTrue(all(b - a >= fb.RATE_RETRY_BACKOFF for a, b in zip(frames, frames[1:], strict=False)))

  def test_asks_again_after_a_box_reboot(self):
    box = Box(config=CONFIG_5M)
    box.step(500)
    self.assertEqual(box.rate, fb.DATA_RATE_5M)
    box.counter, box.rate = 9, fb.DATA_RATE_2M  # reboot: back at 2M
    self.assertIn(fb.CMD_SET_DATA_RATE, [c for _, c in box.step(500)])
    self.assertEqual(box.rate, fb.DATA_RATE_5M)


class TestWatch(unittest.TestCase):
  def test_watched_frames_since_the_last_update(self):
    monitor = fb.FlexRayBoxMonitor(BUS, watch={59})
    frames = [(fb.forward_id(fb.SRC_ECU, 59, 5), b"a", BUS), (fb.forward_id(fb.SRC_INJECTED, 59, 6), b"b", BUS),
              (fb.forward_id(fb.SRC_ECU, 14, 5), b"c", BUS), (fb.forward_id(fb.SRC_ECU, 59, 7), b"d", 0)]
    monitor.update([(1, frames)])
    self.assertEqual(monitor.watched, [(fb.SRC_ECU, 5, b"a"), (fb.SRC_INJECTED, 6, b"b")])
    monitor.update([(2, [])])
    self.assertEqual(monitor.watched, [])

  def test_nothing_watched_by_default(self):
    monitor = fb.FlexRayBoxMonitor(BUS)
    monitor.update([(1, [(fb.forward_id(fb.SRC_ECU, 59, 5), b"a", BUS)])])
    self.assertEqual(monitor.watched, [])


class RecordingBox:
  """The firmware's side of recording: inventory pages, the subscription list, forwarding and the STATUS counters"""
  def __init__(self, frames, record=True, proto_minor=3):
    self.frames = frames  # frame ID -> (payload length, data cycles)
    self.proto_minor = proto_minor  # 4: SUBSCRIBE strides
    self.subscribes = 0
    self.monitor, self.session = fb.FlexRayBoxMonitor(BUS), fb.FlexRayBoxSession(CONFIG, record=record)
    self.frame = self.cycle = self.counter = 0
    self.alive, self.supported, self.link_loss, self.box_loss = True, True, 0, 0
    self.subs, self.sent, self.dropped, self.replies = [], 0, 0, []
    self.commands, self.rx_log, self.max_cycle_us = set(), [], 0.

  def _command(self, dat):
    cmd, seq, args = dat[1], dat[2], dat[4:4 + dat[3]]
    self.commands.add(cmd)
    status, reply = 0, b""
    if cmd == fb.CMD_SUBSCRIBE:
      assert args[0] in (2, 3) and args[1] <= 14 and len(args) == 2 + 4 * args[1]
      self.subscribes += 1
      entries = [[args[2 + 4 * i] | args[3 + 4 * i] << 8, args[4 + 4 * i], args[5 + 4 * i], 0] for i in range(args[1])]
      self.subs = (self.subs if args[0] == 3 else []) + entries
      for n, e in enumerate(self.subs[len(self.subs) - len(entries):], len(self.subs) - len(entries)):
        if e[1] & fb.SUB_STRIDE_FLAG:
          assert self.proto_minor >= 4 and e[2] > 0
          e[3] = n % e[2]  # staggered start
      assert len(self.subs) <= 64
    elif not self.supported:
      status = 3
    elif cmd == fb.CMD_GET_INVENTORY:
      ids = sorted(i for i in self.frames if i >= (args[1] | args[2] << 8)) if args[0] == fb.SRC_ECU else []
      for n in range(0, max(1, min(len(ids), 24)), 3):
        page = [(i, self.frames[i][0] // 2, 0, self.frames[i][1], 0) for i in ids[:24][n:n + 3]]
        self.replies.append((fb.CANID_INVENTORY, fb.build_inventory(args[0], page), BUS))
      reply = (ids[24] if len(ids) > 24 else 0).to_bytes(2, "little") + bytes(2)
    elif cmd == fb.CMD_GET_STATUS:
      self.replies.append((fb.CANID_STATUS, fb.build_status(self.sent, self.dropped), BUS))
    else:
      raise AssertionError(cmd)
    self.replies.append((fb.CANID_CMD_ACK, bytes([cmd, seq, status]) + reply, BUS))

  def step(self, n=1):
    for _ in range(n):
      rx, self.replies = self.replies, []
      if self.alive and self.frame % 10 == 0:
        rx.append((fb.CANID_HEARTBEAT, fb.build_heartbeat(self.counter, proto_minor=self.proto_minor), BUS))
        self.counter += 1
      for _ in range(2 if self.alive else 0):  # 5 ms FlexRay cycles
        cycle_us = 0.
        for i, (length, data_cycles) in self.frames.items():
          if not (data_cycles >> self.cycle) & 1 or not self._subscribed(i):
            continue
          if self.box_loss and (self.sent + self.dropped) % self.box_loss == 0:
            self.dropped += 1
            continue
          self.sent += 1
          cycle_us += fb.forward_time_us(length)
          if self.link_loss and self.sent % self.link_loss == 0:
            continue
          self.rx_log.append((self.frame, i, self.cycle))
          segments = 1 if length <= 64 else (length + 62) // 63
          for seg in range(segments):
            tag = fb.FWD_TAG_SINGLE if segments == 1 else fb.FWD_TAG_SEGMENTED
            rx.append((fb.forward_id(fb.SRC_ECU, i, self.cycle, tag), bytes([seg << 4 | segments]) + bytes(31), BUS))
        self.max_cycle_us = max(self.max_cycle_us, cycle_us)
        self.cycle = (self.cycle + 1) % 64
      self.monitor.update([(self.frame * 10 * MS + 1, rx)])
      for address, dat, bus in self.session.update(self.frame, self.monitor):
        assert bus == BUS
        if address == fb.CANID_CMD and self.alive:
          self._command(dat)
      self.frame += 1
    return self.session.recording

  def _subscribed(self, frame_id):
    hit = False
    for s in self.subs:
      if s[0] != frame_id:
        continue
      if s[1] & fb.SUB_STRIDE_FLAG:
        s[3] += 1
        if s[3] >= s[2]:
          s[3], hit = 0, True
      else:
        hit |= self.cycle & s[1] == s[2]
    return hit


class TestRecording(unittest.TestCase):
  FEW = {14: (32, ALL_CYCLES), 28: (32, ALL_CYCLES)} | {i: (32, ALL_CYCLES) for i in range(100, 130)}
  MANY = FEW | {i: (64, ALL_CYCLES) for i in range(200, 270)}

  def test_off_by_default(self):
    box = RecordingBox(self.FEW, record=False)
    self.assertEqual(box.step(1500), fb.RecordingStatus())
    self.assertEqual({i for _, i, _ in box.rx_log}, {14, 28})
    self.assertEqual(box.commands, {fb.CMD_SUBSCRIBE})

  def test_rate(self):
    box = RecordingBox(self.FEW)
    status = box.step(2000)
    self.assertEqual((status.state, status.frames_found, status.frames_recorded), ("ok", 32, 32))
    self.assertAlmostEqual(status.rate, 12.5, delta=0.7)
    self.assertLess(status.lost, 0.02)
    for i in self.FEW:
      times = [f for f, j, _ in box.rx_log if j == i and f > 100]
      self.assertLess(max(b - a for a, b in zip(times, times[1:], strict=False)), 40, i)  # also while it changes cycles

  def test_every_part_of_every_frame(self):
    # more frames than the box can follow, a frame that only has data in some cycles, a rare one and a long one
    sparse, rare = fb.cycle_set(3, 1), 1 << 37
    frames = self.MANY | {300: (32, sparse), 301: (32, rare), 302: (200, ALL_CYCLES), 303: (32, 0)}
    box = RecordingBox(frames)
    box.step(13000)
    seen = {}
    for _, i, cycle in box.rx_log:
      seen[i] = seen.get(i, 0) | 1 << cycle
    for i, (_, data_cycles) in frames.items():
      self.assertEqual(seen.get(i, 0), data_cycles, i)
    status = box.session.recording
    self.assertEqual((status.state, status.frames_found), ("ok", 105))
    self.assertLess(status.frames_recorded, 65)
    self.assertLess(box.max_cycle_us, 3500)  # of a 5 ms cycle, or frames would pile up in the box

  def test_control_frames_never_stop(self):
    box = RecordingBox(self.MANY)
    box.step(4000)
    for i in (14, 28):
      times = [f for f, j, cycle in box.rx_log if j == i and cycle % 4 == 0]
      self.assertLessEqual(max(b - a for a, b in zip(times, times[1:], strict=False)), 2)

  def test_read_only_commands(self):
    box = RecordingBox(self.MANY)
    box.step(2000)
    self.assertEqual(box.commands, {fb.CMD_SUBSCRIBE, fb.CMD_GET_INVENTORY, fb.CMD_GET_STATUS})

  def test_lost_frames_are_reported(self):
    for loss in ("box_loss", "link_loss"):
      with self.subTest(loss):
        box = RecordingBox(self.FEW)
        self.assertEqual(box.step(1000).state, "ok")
        setattr(box, loss, 5)
        status = box.step(1000)
        self.assertEqual(status.state, "degraded")
        self.assertAlmostEqual(status.lost, 0.2, delta=0.04)
        setattr(box, loss, 0)
        self.assertEqual(box.step(1000).state, "ok")

  def test_failures_are_reported(self):
    def no_box(box):
      box.alive = False

    def old_program(box):
      box.supported = False

    def no_flexray(box):
      box.frames = {}

    for fail in (no_box, old_program, no_flexray):
      with self.subTest(fail.__name__):
        box = RecordingBox(self.FEW)
        fail(box)
        self.assertEqual(box.step(900).state, "starting")
        self.assertEqual(box.step(200).state, "failed")

        box = RecordingBox(self.FEW)
        self.assertEqual(box.step(1500).state, "ok")
        fail(box)
        status = box.step(1500)
        self.assertEqual((status.state, status.frames_recorded), ("failed", 0))

  def test_control_frames_without_recording_support(self):
    box = RecordingBox(self.FEW)
    box.supported = False
    box.step(3000)
    times = [f for f, i, _ in box.rx_log if i == 14]
    self.assertLessEqual(max(b - a for a, b in zip(times, times[1:], strict=False)), 2)

  def test_box_reboot(self):
    box = RecordingBox(self.FEW)
    box.step(1000)
    box.subs, box.sent, box.dropped, box.counter = [], 0, 0, box.counter + 5
    self.assertEqual(box.step(1000).state, "ok")
    self.assertEqual(len({i for f, i, _ in box.rx_log if f > 1900}), 32)


class TestStrideRecording(unittest.TestCase):
  """With a box that has SUBSCRIBE strides (protocol minor 4) and room for every frame: each frame every Nth time"""
  FRAMES = TestRecording.FEW | {300: (32, fb.cycle_set(3, 1)), 301: (32, (1 << 17) - 1), 302: (200, fb.cycle_set(15, 3))}

  def seen(self, box, after=0):
    seen = {}
    for f, i, cycle in box.rx_log:
      if f >= after:
        seen[i] = seen.get(i, 0) | 1 << cycle
    return seen

  def test_every_cycle_of_every_frame_in_seconds(self):
    box = RecordingBox(self.FRAMES, proto_minor=4)
    box.step(1000)
    seen = self.seen(box, after=200)  # within 8 s of subscribing, including a frame in 17 cycles
    for i, (_, data_cycles) in self.FRAMES.items():
      self.assertEqual(seen.get(i, 0), data_cycles, i)
    self.assertTrue(all(e[1] == fb.SUB_STRIDE_FLAG for e in box.subs[len(CONFIG.routes):]))
    self.assertEqual(len(box.subs), len(CONFIG.routes) + len(self.FRAMES))

  def test_strides_dont_line_up_with_a_frame(self):
    self.assertEqual(fb.record_stride(64), fb.RECORD_STRIDE)
    self.assertEqual(fb.record_stride(17), 18)
    self.assertEqual(fb.record_stride(34), 19)
    self.assertEqual(fb.record_stride(0), fb.RECORD_STRIDE)

  def test_subscribes_once(self):
    box = RecordingBox(self.FRAMES, proto_minor=4)
    box.step(500)
    before = box.subscribes
    box.step(2000)  # restarting the counts every round would keep them in the same cycles
    self.assertEqual(box.subscribes, before)
    self.assertEqual(box.session.recording.state, "ok")

  def test_rate_and_load(self):
    box = RecordingBox(self.FRAMES, proto_minor=4)
    status = box.step(2000)
    self.assertEqual((status.state, status.frames_found, status.frames_recorded), ("ok", 35, 35))
    self.assertAlmostEqual(status.rate, 200 / fb.RECORD_STRIDE, delta=1.)
    self.assertLess(box.max_cycle_us, 2500)

  def test_control_frames_never_stop(self):
    box = RecordingBox(self.FRAMES, proto_minor=4)
    box.step(2000)
    for i in (14, 28):
      times = [f for f, j, cycle in box.rx_log if j == i and cycle % 4 == 0]
      self.assertLessEqual(max(b - a for a, b in zip(times, times[1:], strict=False)), 2)

  def test_takes_turns_when_too_many(self):
    frames = TestRecording.MANY | {300: (32, fb.cycle_set(3, 1))}
    box = RecordingBox(frames, proto_minor=4)
    box.step(13000)
    seen = self.seen(box)
    for i, (_, data_cycles) in frames.items():
      self.assertEqual(seen.get(i, 0), data_cycles, i)
    self.assertLess(len(box.subs), 65)

  def test_old_box_takes_turns(self):
    box = RecordingBox(self.FRAMES, proto_minor=3)
    box.step(2000)
    self.assertFalse(any(e[1] & fb.SUB_STRIDE_FLAG for e in box.subs))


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
