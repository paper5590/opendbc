"""FlexRay box <-> comma CAN-FD link, read only.

The FlexRay box sits on a FlexRay bus and forwards the frames the comma subscribes to over a private CAN-FD link on
one panda bus. Ported from thomasfifer/StarPilot (flexray-harness-box) without the parts that inject into FlexRay.

  - FlexRayBoxMonitor: the box's heartbeat, reboots and command ACKs
  - route_forwarded(): rewrites forwarded frames to address = FlexRay frame ID, for a CANParser on the FlexRay DBC
  - FlexRayBoxSession: comma -> box traffic, the host heartbeat and SUBSCRIBE
  - probe_flexray_box(): looks for a box on the OBD pins while fingerprinting

The panda side is opendbc/safety/modes/flexray_box.h.
"""
import struct
import time
from dataclasses import dataclass

from opendbc.car.carlog import carlog

PROTO_MAJOR = 1
PROTO_MINOR = 3

CANID_HEARTBEAT = 0x1FFFF000
CANID_CMD = 0x1FFFF010
CANID_CMD_ACK = 0x1FFFF011
CANID_HOST_HEARTBEAT = 0x1FFFF012

HEARTBEAT_LEN = 8
HOST_HEARTBEAT_LEN = 12
CMD_LEN = 64

CMD_SUBSCRIBE = 0x05
ACK_OK = 0
SUB_MODE_REPLACE = 2
SUB_MAX_ENTRIES = 14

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


def parse_heartbeat(data: bytes) -> Heartbeat | None:
  """None unless it is from a box that speaks this protocol: exact length, valid CRC, same major version"""
  if len(data) != HEARTBEAT_LEN or crc8_j1850(data[:7]) != data[7] or (data[0] >> 4) != PROTO_MAJOR:
    return None
  return Heartbeat(counter=data[6] & 0xF, forward_all=bool(data[5] & 0x40))


def build_heartbeat(counter: int = 0, *, forward_all: bool = False, proto_major: int = PROTO_MAJOR) -> bytes:
  """The box's encoder, for tests"""
  dat = bytes([(proto_major << 4) | PROTO_MINOR, 0, 1, 0, 1, 0x8D | (forward_all << 6), counter & 0xF])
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


@dataclass(frozen=True)
class FlexRayRoute:
  """A FlexRay frame to read, in the cycles where cycle & cycle_mask == cycle_base"""
  frame_id: int
  cycle_mask: int = 0
  cycle_base: int = 0


@dataclass(frozen=True)
class FlexRayBoxConfig:
  bus: int
  routes: tuple[FlexRayRoute, ...]

  def __post_init__(self):
    if len(self.routes) > SUB_MAX_ENTRIES:
      raise ValueError(f"at most {SUB_MAX_ENTRIES} routes")

  def subscribe_args(self) -> bytes:
    return bytes([SUB_MODE_REPLACE, len(self.routes)]) + b"".join(struct.pack("<HBB", r.frame_id, r.cycle_mask, r.cycle_base) for r in self.routes)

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


class FlexRayBoxMonitor:
  def __init__(self, bus: int):
    self.bus = bus
    self.now_nanos = 0
    self.heartbeat: Heartbeat | None = None
    self.last_heartbeat_nanos = 0
    self.last_forwarded_nanos = 0
    self.resets = 0  # box reboots, seen as a jump of the heartbeat counter
    self.acks: list[bytes] = []  # [cmd, seq, status, ...] since the last update

  @property
  def present(self) -> bool:
    return self.heartbeat is not None and (self.now_nanos - self.last_heartbeat_nanos) <= HEARTBEAT_TIMEOUT_NS

  def update(self, can_packets) -> None:
    self.acks = []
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
        elif decode_forward_id(address) is not None:
          self.last_forwarded_nanos = nanos


class FlexRayBoxSession:
  """comma -> box traffic, stepped once per 100 Hz control frame. The box forwards nothing until it is subscribed to,
  so this has to run disengaged too. Subscribing again is harmless: it replaces the box's list."""

  def __init__(self, config: FlexRayBoxConfig):
    self.config = config
    self.host_counter = 0
    self.seq = 0
    self.pending: tuple[int, int] | None = None  # (seq, frame) of the SUBSCRIBE waiting for its ACK
    self.retry_frame = 0
    self.subscribed = False
    self.ack_nanos = 0
    self.resets_seen = 0

  def _needs_subscribe(self, monitor: FlexRayBoxMonitor) -> bool:
    if not self.subscribed:
      return True
    # a heartbeat from before the ACK doesn't show the subscription yet
    forward_all = monitor.heartbeat is not None and monitor.heartbeat.forward_all and monitor.last_heartbeat_nanos > self.ack_nanos
    silent = monitor.now_nanos - max(monitor.last_forwarded_nanos, self.ack_nanos) > FORWARD_TIMEOUT_NS
    return forward_all or silent

  def update(self, frame: int, monitor: FlexRayBoxMonitor) -> list[tuple[int, bytes, int]]:
    sends = []
    if frame % HOST_HEARTBEAT_STEP == 0:
      self.host_counter = (self.host_counter + 1) & 0xFF
      sends.append((CANID_HOST_HEARTBEAT, bytes([self.host_counter]).ljust(HOST_HEARTBEAT_LEN, b"\x00"), self.config.bus))

    if not monitor.present or monitor.resets != self.resets_seen:
      self.resets_seen = monitor.resets
      self.pending = None
      self.subscribed = False
    if not monitor.present:
      return sends

    if self.pending is not None:
      seq, sent_frame = self.pending
      status = next((ack[2] for ack in monitor.acks if ack[0] == CMD_SUBSCRIBE and ack[1] == seq), None)
      if status == ACK_OK:
        self.pending = None
        self.subscribed = True
        self.ack_nanos = monitor.now_nanos
      elif status is not None or frame - sent_frame >= CMD_ACK_TIMEOUT:
        carlog.warning(f"FlexRay box: SUBSCRIBE failed, {status=}")
        self.pending = None
        self.retry_frame = frame + CMD_RETRY_BACKOFF

    if self.pending is None and frame >= self.retry_frame and self._needs_subscribe(monitor):
      self.seq = (self.seq + 1) & 0xFF
      self.pending = (self.seq, frame)
      sends.append((CANID_CMD, build_cmd(CMD_SUBSCRIBE, self.seq, self.config.subscribe_args()), self.config.bus))
    return sends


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
