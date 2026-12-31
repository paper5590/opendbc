"""FlexRay box <-> comma CAN-FD link, read only.

The FlexRay box sits on a FlexRay bus and forwards the frames the comma subscribes to over a private CAN-FD link on
one panda bus. Ported from thomasfifer/StarPilot (flexray-harness-box) without the parts that inject into FlexRay.

  - FlexRayBoxMonitor: the box's heartbeat, reboots and command ACKs
  - route_forwarded(): rewrites forwarded frames to address = FlexRay frame ID, for a CANParser on the FlexRay DBC
  - FlexRayBoxSession: comma -> box traffic, the host heartbeat and SUBSCRIBE. Optionally records all FlexRay frames
  - probe_flexray_box(): looks for a box on the OBD pins while fingerprinting

The panda side is opendbc/safety/modes/flexray_box.h.
"""
import math
import statistics
import struct
import time
from collections import Counter
from collections.abc import Generator
from dataclasses import dataclass

from opendbc.car.carlog import carlog

PROTO_MAJOR = 1
PROTO_MINOR = 3

CANID_HEARTBEAT = 0x1FFFF000
CANID_STATUS = 0x1FFFF001
CANID_INVENTORY = 0x1FFFF003
CANID_CMD = 0x1FFFF010
CANID_CMD_ACK = 0x1FFFF011
CANID_HOST_HEARTBEAT = 0x1FFFF012

HEARTBEAT_LEN = 8
HOST_HEARTBEAT_LEN = 12
CMD_LEN = 64

CMD_GET_STATUS = 0x01
CMD_INJECTOR_ENABLE = 0x02
CMD_CHANNEL_CONFIGURE = 0x03
CMD_SUBSCRIBE = 0x05
CMD_SET_DATA_RATE = 0x08
CMD_GET_INVENTORY = 0x0B
DATA_RATE_2M = 0  # the box's boot rate and the panda default
DATA_RATE_5M = 1
ACK_OK = 0
SUB_MODE_REPLACE = 2
SUB_MODE_APPEND = 3
SUB_MAX_ENTRIES = 14         # per command
BOX_MAX_SUBSCRIPTIONS = 64   # in total
SUB_STRIDE_FLAG = 0x80       # in an entry's cycle_mask: every Nth received occurrence, N = cycle_base
STRIDE_PROTO_MINOR = 4       # boxes with strides

# Forwarded FlexRay frames: ID = tag << 19 | source << 17 | frame_id << 6 | cycle
FWD_TAG_SINGLE = 1
FWD_TAG_SEGMENTED = 2
SRC_VEHICLE = 0
SRC_ECU = 1
SRC_INJECTED = 2
SRC_BYPASS = 3
GENUINE_SOURCES = (SRC_VEHICLE, SRC_ECU, SRC_BYPASS)

HEARTBEAT_TIMEOUT_NS = 2_500_000_000  # the box beats at 1 Hz once it hears the comma; allow two misses
FORWARD_TIMEOUT_NS = 1_000_000_000    # subscribed, but no forwarded frame for this long: subscribe again
PROBE_TIMEOUT = 0.3                   # s, the box beats at 10 Hz until it hears the comma

# FlexRayBoxSession timing, in 100 Hz frames
HOST_HEARTBEAT_STEP = 10
CMD_ACK_TIMEOUT = 20
CMD_RETRY_BACKOFF = 100
RATE_SETTLE = 50           # no command for 0.5 s after a SET_DATA_RATE ACK while pandad switches the panda
RATE_RETRY_BACKOFF = 3000  # 30 s before asking again after the box fell back
RATE_MAX_ATTEMPTS = 3      # per box session (until it reboots)
RECORD_ROUND = 300     # how long to stay with a selection of frames
RECORD_STRIDE = 17     # with strides, each frame every 17th time it's received (about 12 Hz for one in every cycle)
RECORD_TIMEOUT = 1000  # nothing recorded for this long is a failure

RECORD_MAX_LOST = 0.05
# Frames to forward per 5 ms FlexRay cycle. They arrive faster than the 2 Mbit/s link sends them, and the box only queues 15
MAX_CYCLE_LOAD_US = 2500.


def crc8_j1850(data: bytes) -> int:
  """CRC-8/SAE-J1850: poly 0x1D, init 0xFF, xorout 0xFF, not reflected"""
  crc = 0xFF
  for b in data:
    crc ^= b
    for _ in range(8):
      crc = ((crc << 1) ^ 0x1D) & 0xFF if crc & 0x80 else (crc << 1) & 0xFF
  return crc ^ 0xFF


@dataclass(frozen=True)
class Heartbeat:
  counter: int
  forward_all: bool
  data_rate: int = DATA_RATE_2M
  proto_minor: int = PROTO_MINOR  # the link's data phase: DATA_RATE_2M or DATA_RATE_5M


def parse_heartbeat(data: bytes) -> Heartbeat | None:
  """None unless it is from a box that speaks this protocol: exact length, valid CRC, same major version"""
  if len(data) != HEARTBEAT_LEN or crc8_j1850(data[:7]) != data[7] or (data[0] >> 4) != PROTO_MAJOR:
    return None
  return Heartbeat(counter=data[6] & 0xF, forward_all=bool(data[5] & 0x40), data_rate=data[6] >> 4,
                   proto_minor=data[0] & 0xF)


def build_heartbeat(counter: int = 0, *, forward_all: bool = False, proto_major: int = PROTO_MAJOR, data_rate: int = DATA_RATE_2M,
                    proto_minor: int = PROTO_MINOR) -> bytes:
  """The box's encoder, for tests"""
  dat = bytes([(proto_major << 4) | proto_minor, 0, 1, 0, 1, 0x8D | (forward_all << 6), (counter & 0xF) | (data_rate << 4)])
  return dat + bytes([crc8_j1850(dat)])


def build_cmd(cmd: int, seq: int, args: bytes = b"") -> bytes:
  dat = bytes([(PROTO_MAJOR << 4) | PROTO_MINOR, cmd, seq, len(args)]) + args
  return dat.ljust(CMD_LEN, b"\x00")


def forward_id(source: int, frame_id: int, cycle: int, tag: int = FWD_TAG_SINGLE) -> int:
  return (tag << 19) | (source << 17) | (frame_id << 6) | cycle


def decode_forward_id(address: int) -> tuple[int, int, int, int] | None:
  """(tag, source, frame_id, cycle) of a forwarded frame's CAN ID, else None"""
  tag = address >> 19
  if tag not in (FWD_TAG_SINGLE, FWD_TAG_SEGMENTED):
    return None
  return tag, (address >> 17) & 0x3, (address >> 6) & 0x7FF, address & 0x3F


def cycle_set(mask: int, base: int) -> int:
  """64-bit set of the cycles where cycle & mask == base"""
  return sum(1 << c for c in range(64) if c & mask == base)


def forward_time_us(length: int, data_rate: int = DATA_RATE_2M) -> float:
  """Roughly how long forwarding a frame takes on the link: 500 kbit/s arbitration, then the data at 2 or 5 Mbit/s with stuff bits"""
  segments = 1 if length <= 64 else (length + 62) // 63
  per_byte = 4.5 if data_rate == DATA_RATE_2M else 1.8
  return max(110. * segments + per_byte * length, 200. if data_rate == DATA_RATE_2M else 140.)


def parse_inventory(data: bytes) -> list[tuple[int, int, int]]:
  """INVENTORY: [source][flags][count] + count x {u16 frame_id, u8 words, u8 flags, u64 data cycles, u64 null cycles}
  -> (frame ID, payload length, data cycles)"""
  if len(data) < 3 or len(data) < 3 + 20 * data[2]:
    return []
  entries = [struct.unpack_from("<HBBQQ", data, 3 + 20 * i) for i in range(data[2])]
  return [(frame_id, 2 * words, cycles) for frame_id, words, _, cycles, _ in entries]


def build_inventory(source: int, entries: list[tuple[int, int, int, int, int]]) -> bytes:
  """The box's encoder, for tests"""
  return (bytes([source, 0, len(entries)]) + b"".join(struct.pack("<HBBQQ", *e) for e in entries)).ljust(64, b"\x00")


def parse_status(data: bytes) -> tuple[int, int] | None:
  """(forwarded, dropped) frames since the box started, from STATUS page 0"""
  return struct.unpack_from("<II", data, 38) if len(data) == 64 and data[0] == 0 else None


def build_status(forwarded: int, dropped: int) -> bytes:
  """The box's encoder, for tests"""
  return bytes(38) + struct.pack("<II", forwarded, dropped) + bytes(18)


@dataclass(frozen=True)
class FlexRayRoute:
  """A FlexRay frame to read, in the cycles where cycle & cycle_mask == cycle_base; or with a stride, every stride-th time
  the box receives it, whatever the cycle (boxes with STRIDE_PROTO_MINOR)"""
  frame_id: int
  cycle_mask: int = 0
  cycle_base: int = 0
  stride: int = 0

  def entry(self) -> bytes:
    if self.stride:
      return struct.pack("<HBB", self.frame_id, SUB_STRIDE_FLAG, self.stride)
    return struct.pack("<HBB", self.frame_id, self.cycle_mask, self.cycle_base)


def record_stride(occurrences: int) -> int:
  """A stride near RECORD_STRIDE that shares no factor with how often the box receives a frame in 64 cycles, so it walks
  through all of them: every 17th of a frame received 17 times would always land on the same cycle"""
  stride = RECORD_STRIDE
  while occurrences > 0 and math.gcd(stride, occurrences) != 1:
    stride += 1
  return stride


def subscribe_args(routes: tuple[FlexRayRoute, ...], mode: int = SUB_MODE_REPLACE) -> bytes:
  return bytes([mode, len(routes)]) + b"".join(r.entry() for r in routes)


@dataclass(frozen=True)
class FlexRayBoxConfig:
  bus: int
  routes: tuple[FlexRayRoute, ...]
  data_rate: int = DATA_RATE_2M  # asked for once set up; pandad (flexray_box_rate.h) switches the panda along

  def __post_init__(self):
    if len(self.routes) > SUB_MAX_ENTRIES:
      raise ValueError(f"at most {SUB_MAX_ENTRIES} routes")

  def subscribe_args(self) -> bytes:
    return subscribe_args(self.routes)

  def routed(self, frame_id: int, cycle: int) -> bool:
    return any(r.frame_id == frame_id and (cycle & r.cycle_mask) == r.cycle_base for r in self.routes)


def route_forwarded(can_packets, config: FlexRayBoxConfig) -> list:
  """Rewrites the forwarded frames of config's routes to address = frame ID and drops the other forwarded ones"""
  out = []
  for nanos, frames in can_packets:
    routed = []
    for frame in frames:
      address, dat, bus = frame
      fwd = decode_forward_id(address) if bus == config.bus else None
      if fwd is None:
        routed.append(frame)
      else:
        tag, source, frame_id, cycle = fwd
        if tag == FWD_TAG_SINGLE and source in GENUINE_SOURCES and config.routed(frame_id, cycle):
          routed.append((frame_id, dat, bus))
    out.append((nanos, routed))
  return out


@dataclass(frozen=True)
class RecordingStatus:
  """How recording is going, over the last round. openpilot logs it as flexrayRecording"""
  state: str = "off"        # off, starting, ok, degraded (frames get lost), failed (nothing is recorded)
  frames_found: int = 0     # FlexRay frame IDs with data on the car
  frames_recorded: int = 0  # of those, received in the last round. The box follows up to 64, more take turns
  rate: float = 0.          # Hz, the median of the recorded frames
  lost: float = 0.          # share of the frames the box should have sent that didn't arrive
  slow_link: bool = False   # at 2 Mbit/s: less fits


@dataclass(frozen=True)
class BoxStatus:
  nanos: int
  forwarded: int
  dropped: int  # frames that didn't fit in the box's transmit queue
  received: Counter[int]  # frame ID -> forwarded frames received since the previous status


class RecordingPlan:
  """Picks what to subscribe to in each round, so that over time every frame is seen in every cycle it has data in: some
  frames carry other signals in other cycles. A frame is subscribed to in 1 of 16 cycles, 12.5 Hz."""
  PHASES = 16

  def __init__(self, routes: tuple[FlexRayRoute, ...]):
    self.routes = routes
    self.round = 0
    self.last_round: dict[tuple[int, int | None], int] = {}  # (frame ID, phase or None for any) -> round

  def next(self, frames: dict[int, tuple[int, int]], data_rate: int = DATA_RATE_2M) -> tuple[FlexRayRoute, ...]:
    """frames: frame ID -> (payload length, data cycles); data_rate: the link's, more fits at 5 Mbit/s"""
    self.round += 1
    load_us = [sum(forward_time_us(frames[r.frame_id][0], data_rate) for r in self.routes if r.frame_id in frames and phase & r.cycle_mask == r.cycle_base)
               for phase in range(self.PHASES)]
    entries: list[FlexRayRoute] = []
    # longest waiting first, then long frames, which are the hardest to fit
    for frame_id in sorted(frames, key=lambda i: (self.last_round.get((i, None), 0), -frames[i][0], i)):
      length, cycles = frames[frame_id]
      for r in self.routes:  # already received in these
        if r.frame_id == frame_id:
          cycles &= ~cycle_set(r.cycle_mask, r.cycle_base)
      cost_us = forward_time_us(length, data_rate)
      phases = [p for p in range(self.PHASES) if cycles & cycle_set(self.PHASES - 1, p) and load_us[p] + cost_us <= MAX_CYCLE_LOAD_US]
      if len(phases) > 0:
        phase = min(phases, key=lambda p: (self.last_round.get((frame_id, p), 0), load_us[p]))
        load_us[phase] += cost_us
        self.last_round[(frame_id, None)] = self.last_round[(frame_id, phase)] = self.round
        entries.append(FlexRayRoute(frame_id, self.PHASES - 1, phase))
      if len(entries) + len(self.routes) == BOX_MAX_SUBSCRIPTIONS:
        break
    return tuple(entries)


class FlexRayBoxMonitor:
  def __init__(self, bus: int, watch=()):
    self.bus = bus
    self.watch = set(watch)  # frame IDs whose forwarded frames to keep in watched
    self.watched: list[tuple[int, int, bytes]] = []  # (source, cycle, data) since the last update
    self.now_nanos = 0
    self.heartbeat: Heartbeat | None = None
    self.last_heartbeat_nanos = 0
    self.last_forwarded_nanos = 0
    self.resets = 0  # box reboots, seen as a jump of the heartbeat counter
    self.acks: list[bytes] = []  # [cmd, seq, status, ...] since the last update
    self.inventory: list[tuple[int, int, int, int]] = []  # (source, frame ID, payload length, data cycles) since the last update
    self.status: BoxStatus | None = None
    self.received: Counter[int] = Counter()

  @property
  def present(self) -> bool:
    return self.heartbeat is not None and (self.now_nanos - self.last_heartbeat_nanos) <= HEARTBEAT_TIMEOUT_NS

  def update(self, can_packets) -> None:
    self.acks = []
    self.inventory = []
    self.watched = []
    for nanos, frames in can_packets:
      self.now_nanos = max(self.now_nanos, nanos)
      for address, dat, bus in frames:
        if bus != self.bus:
          continue
        if address == CANID_HEARTBEAT:
          heartbeat = parse_heartbeat(bytes(dat))
          if heartbeat is not None:
            if self.heartbeat is not None and heartbeat.counter != (self.heartbeat.counter + 1) & 0xF:
              self.resets += 1
            self.heartbeat = heartbeat
            self.last_heartbeat_nanos = nanos
        elif address == CANID_CMD_ACK:
          if len(dat) >= 3:
            self.acks.append(bytes(dat))
        elif address == CANID_INVENTORY:
          self.inventory.extend((dat[0], *entry) for entry in parse_inventory(bytes(dat)))
        elif address == CANID_STATUS:
          counters = parse_status(bytes(dat))
          if counters is not None:
            self.status = BoxStatus(nanos, *counters, self.received)
            self.received = Counter()
        else:
          fwd = decode_forward_id(address)
          if fwd is not None:
            self.last_forwarded_nanos = nanos
            if fwd[0] == FWD_TAG_SINGLE or (len(dat) > 0 and dat[0] >> 4 == 0):  # a segmented frame counts once
              self.received[fwd[2]] += 1
            if fwd[0] == FWD_TAG_SINGLE and fwd[2] in self.watch:
              self.watched.append((fwd[1], fwd[3], bytes(dat)))


# A step of the session: the command to send, or None to wait for the next control frame. It gets the command's ACK
Step = Generator[tuple[int, bytes] | None, bytes, None]


class FlexRayBoxSession:
  """comma -> box traffic, stepped once per 100 Hz control frame. The box forwards nothing until it is subscribed to,
  so this has to run disengaged too. Subscribing again is harmless: it replaces the box's list.

  With record, it also subscribes to all other FlexRay frames, at a lower rate and in rounds: ask the box which frames
  there are, subscribe to a selection, and compare what the box sent with what arrived.

  setup: commands to send after each SUBSCRIBE, e.g. to configure injection channels; ready once they were all acked,
  until the box resets or a command fails.

  With config.data_rate above the box's, it then asks the box for it with SET_DATA_RATE. The box ACKs at the old rate and
  switches; pandad sees the ACK and switches the panda (flexray_box_rate.h). If that fails the box falls back to 2 Mbit/s by
  itself: asked again after RATE_RETRY_BACKOFF, at most RATE_MAX_ATTEMPTS times until the box reboots."""

  def __init__(self, config: FlexRayBoxConfig, record: bool = False, setup: tuple[tuple[int, bytes], ...] = ()):
    self.config = config
    self.setup = setup
    self.ready = False
    self.rate_attempts = 0
    self.rate_retry_frame = 0
    self.recording = RecordingStatus("starting" if record else "off")
    self.plan = RecordingPlan(config.routes) if record else None
    self.recorded_frame = 0  # when a round last recorded something
    self.frame = 0
    self.host_counter = 0
    self.seq = 0
    self.pending: tuple[int, int, int] | None = None  # (command, seq, frame) waiting for its ACK
    self.retry_frame = 0
    self.subscribed = False
    self.ack_nanos = 0
    self.resets_seen = 0
    self.inventory: dict[tuple[int, int], tuple[int, int]] = {}  # (source, frame ID) -> (payload length, data cycles)
    self.record_routes: tuple[FlexRayRoute, ...] | None = None  # the box's list, while recording with strides
    self.steps: Step | None = None

  def _forwarding(self, monitor: FlexRayBoxMonitor) -> bool:
    # a heartbeat from before the ACK doesn't show the subscription yet
    forward_all = monitor.heartbeat is not None and monitor.heartbeat.forward_all and monitor.last_heartbeat_nanos > self.ack_nanos
    silent = monitor.now_nanos - max(monitor.last_forwarded_nanos, self.ack_nanos) > FORWARD_TIMEOUT_NS
    return not forward_all and not silent

  def _run(self, monitor: FlexRayBoxMonitor) -> Step:
    """Ends when it has to start over. A failed command starts it over too"""
    self.record_routes = None
    yield CMD_SUBSCRIBE, self.config.subscribe_args()
    self.subscribed = True
    for command in self.setup:  # noqa: UP028 not yield from: each command's ACK is sent in, which a tuple iterator can't take
      yield command
    self.ready = True
    while self._forwarding(monitor):
      if self._want_data_rate(monitor):
        yield CMD_SET_DATA_RATE, bytes([self.config.data_rate])
        self.rate_attempts += 1
        self.rate_retry_frame = self.frame + RATE_RETRY_BACKOFF
        self.retry_frame = self.frame + RATE_SETTLE
        yield None
      if self.plan is not None:
        yield from self._record_round(monitor, self.plan)
      else:
        yield None

  def _want_data_rate(self, monitor: FlexRayBoxMonitor) -> bool:
    hb = monitor.heartbeat
    return (hb is not None and hb.data_rate < self.config.data_rate and self.rate_attempts < RATE_MAX_ATTEMPTS and
            self.frame >= self.rate_retry_frame)

  def _record_round(self, monitor: FlexRayBoxMonitor, plan: RecordingPlan) -> Step:
    self.inventory = {}
    for source in GENUINE_SOURCES:
      start_id = 0
      while True:
        ack = yield CMD_GET_INVENTORY, struct.pack("<BH", source, start_id)
        next_id = struct.unpack_from("<H", ack, 3)[0] if len(ack) >= 5 else 0
        if next_id <= start_id:
          break
        start_id = next_id
    found: dict[int, tuple[int, int]] = {}  # frame ID -> (payload length, data cycles on any side)
    occurrences: Counter[int] = Counter()  # frame ID -> times the box receives it in 64 cycles
    for (_, frame_id), (length, cycles) in self.inventory.items():
      if cycles != 0:
        found[frame_id] = (length, cycles | found.get(frame_id, (0, 0))[1])
        occurrences[frame_id] += cycles.bit_count()

    # the routes come first in the message that replaces the list, so they never stop
    hb = monitor.heartbeat
    data_rate = hb.data_rate if hb is not None else DATA_RATE_2M
    strides = tuple(FlexRayRoute(i, stride=record_stride(occurrences[i])) for i in sorted(found))
    load_us = sum(occurrences[r.frame_id] / r.stride * forward_time_us(found[r.frame_id][0], data_rate) for r in strides) / 64
    if hb is not None and hb.proto_minor >= STRIDE_PROTO_MINOR and len(self.config.routes) + len(strides) <= BOX_MAX_SUBSCRIPTIONS \
       and load_us <= MAX_CYCLE_LOAD_US / 2:
      # all of them at once, each every Nth time: they walk through all of their cycles in N * 0.32 s. The box's counts
      # start over with each SUBSCRIBE, so the list is only sent again when it changes
      routes = self.config.routes + strides
      send = routes != self.record_routes
      self.record_routes = routes
    else:
      routes = self.config.routes + plan.next(found, data_rate)
      send, self.record_routes = True, None
    for i in range(0, len(routes), SUB_MAX_ENTRIES) if send else ():
      yield CMD_SUBSCRIBE, subscribe_args(routes[i:i + SUB_MAX_ENTRIES], SUB_MODE_REPLACE if i == 0 else SUB_MODE_APPEND)

    yield CMD_GET_STATUS, b"\x00"
    before = monitor.status
    end = self.frame + RECORD_ROUND
    while self.frame < end:
      if not self._forwarding(monitor):
        return
      yield None
    yield CMD_GET_STATUS, b"\x00"
    after = monitor.status

    if before is not None and after is not None and after.nanos > before.nanos:
      counts = [n for frame_id, n in after.received.items() if frame_id in found]
      if len(counts) > 0:
        sent = ((after.forwarded - before.forwarded) & 0xFFFFFFFF) + ((after.dropped - before.dropped) & 0xFFFFFFFF)
        lost = max(0., 1. - after.received.total() / max(sent, 1))
        rate = statistics.median(counts) / ((after.nanos - before.nanos) * 1e-9)
        self.recorded_frame = self.frame
        self._set_recording(RecordingStatus("degraded" if lost > RECORD_MAX_LOST else "ok", len(found), len(counts), rate, lost, data_rate == DATA_RATE_2M))

  def _set_recording(self, recording: RecordingStatus) -> None:
    if recording.state != self.recording.state:
      carlog.warning(f"FlexRay box: {recording}")
    self.recording = recording

  def _restart(self) -> None:
    self.record_routes = None
    self.pending = None
    self.subscribed = False
    self.ready = False
    self.steps = None

  def update(self, frame: int, monitor: FlexRayBoxMonitor) -> list[tuple[int, bytes, int]]:
    self.frame = frame
    sends = []
    if frame % HOST_HEARTBEAT_STEP == 0:
      self.host_counter = (self.host_counter + 1) & 0xFF
      sends.append((CANID_HOST_HEARTBEAT, bytes([self.host_counter]).ljust(HOST_HEARTBEAT_LEN, b"\x00"), self.config.bus))

    if self.plan is not None and frame - self.recorded_frame > RECORD_TIMEOUT:
      self._set_recording(RecordingStatus("failed"))

    if not monitor.present or monitor.resets != self.resets_seen:
      if monitor.resets != self.resets_seen:  # it rebooted, back at 2 Mbit/s
        self.rate_attempts = 0
        self.rate_retry_frame = 0
      self.resets_seen = monitor.resets
      self._restart()
    if not monitor.present:
      return sends

    for source, frame_id, length, cycles in monitor.inventory:
      self.inventory[(source, frame_id)] = (length, cycles | self.inventory.get((source, frame_id), (0, 0))[1])

    ack: bytes | None = None
    if self.pending is not None:
      cmd, seq, sent_frame = self.pending
      ack = next((a for a in monitor.acks if a[0] == cmd and a[1] == seq), None)
      if ack is None and frame - sent_frame < CMD_ACK_TIMEOUT:
        return sends
      self.pending = None
      if ack is None or ack[2] != ACK_OK:
        carlog.warning(f"FlexRay box: command {cmd:#x} failed, status={None if ack is None else ack[2]}")
        self._restart()
        self.retry_frame = frame + CMD_RETRY_BACKOFF
      elif cmd == CMD_SUBSCRIBE:
        self.ack_nanos = monitor.now_nanos

    if frame >= self.retry_frame:
      command = self._next_command(monitor, ack)
      if command is not None:
        self.seq = (self.seq + 1) & 0xFF
        self.pending = (command[0], self.seq, frame)
        sends.append((CANID_CMD, build_cmd(command[0], self.seq, command[1]), self.config.bus))
    return sends

  def _next_command(self, monitor: FlexRayBoxMonitor, ack: bytes | None) -> tuple[int, bytes] | None:
    if self.steps is not None:
      try:
        return self.steps.send(ack or b"")
      except StopIteration:
        self._restart()
    self.steps = self._run(monitor)
    return next(self.steps)


def probe_flexray_box(can_recv, set_obd_multiplexing, bus: int, timeout: float = PROBE_TIMEOUT) -> bool:
  """Listens for a FlexRay box. Its link is on the OBD pins, which the panda only connects to bus 1 with OBD multiplexing."""
  set_obd_multiplexing(True)
  can_recv()  # drop what was received before the switch
  found = False
  deadline = time.monotonic() + timeout
  while not found and time.monotonic() < deadline:
    found = any(src == bus and address == CANID_HEARTBEAT and parse_heartbeat(bytes(dat)) is not None
                for packet in can_recv(wait_for_one=True) for address, dat, src in packet)
  set_obd_multiplexing(False)
  return found
