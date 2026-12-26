"""Lower the headlights through the FlexRay box: the VolvoHeadlightLowering setting.

VCU1 sends the body tilt it gets from the height sensors in FlexRay frame 59 (bits 36-47, higher = nose up), and the
headlight levelling follows it. The box replaces frame 59 on its way to the rest of the car with the same frame and the
tilt raised by one of LEVELS, so the levelling aims the low beam lower. Measured on an XC40 with the camera and a laser meter
(about +-25%): +100 about 0.55 deg, +250 about 1.7 deg, +400 about 2.6 deg. Low beams normally point about 1 deg down.

Frame 59 is sent in every 5 ms cycle. The box replaces a frame with a payload built from the genuine frame of the same
channel before it, one channel per cycle % 4, so each payload has 20 ms to arrive. The counter goes up about once in 2
cycles, so by COUNTER_STEP in 4. Without a payload in time, or when openpilot stops, the box sends the genuine frame.
The panda allows only these channels, and payloads up to MAX_OFFSET above the genuine tilt (safety/modes/volvo.h).
"""
import struct

from opendbc.car import flexray_box as fb

ALT_EXP = 512  # bit 9 of alternativeExperience: the VolvoHeadlightLowering setting is on
LEVEL_SHIFT = 10  # bits 10-11: which level, 0 = the first

TARGET = 59
TRIGGER = 58          # the slot before it: the box arms a replacement at its end
PHASES = 4
PAYLOAD_ID_BASE = 0x700
COUNTER_STEP = 2
# tilt counts for the setting's choices. Measured on an XC40 (wide camera, beam edge on a wall 10.8 m away): each +50 is
# about 0.3 deg lower, +100 about 0.55 deg. Its low beam points about 1.1% (0.65 deg) down from the factory, with the lamps
# at 0.89 m, where the rules allow 0.5-2.5%: +125 is about 2.3% in all. One person in the back seat is about +9
LEVELS = (50, 75, 100, 125)
MAX_OFFSET = 400      # what the panda allows
HOLD_STEP = 2         # a tilt change this big goes through at once
HOLD_FRAMES = 200     # a smaller one once it has lasted this many frames 59 in a row (1 s)

SOURCE_MASK_FR1 = 0x08   # the ECU side, VCU1
DIRECTION_TO_FR2 = 1     # replace what goes to the vehicle side

# byte 3: CRC-8 with polynomial 0x1D over bytes 5 and 4, XOR a value for each counter (byte 4 bits 4-7, 0 to 14).
# Found from 36049 frames of a drive, all of which match.
CRC_XOR = (0x2e, 0x7e, 0x8e, 0xde, 0x73, 0x23, 0xd3, 0x83, 0x94, 0xc4, 0x34, 0x64, 0xc9, 0x99, 0x69)
COUNTER_MAX = len(CRC_XOR)

ROUTE = fb.FlexRayRoute(TARGET, 0, 0)  # every cycle, for a payload per genuine frame


def crc8_1d(data) -> int:
  crc = 0
  for byte in data:
    crc ^= byte
    for _ in range(8):
      crc = ((crc << 1) ^ 0x1D) & 0xFF if crc & 0x80 else (crc << 1) & 0xFF
  return crc


def counter(frame: bytes) -> int:
  return frame[4] >> 4


def tilt(frame: bytes) -> int:
  return ((frame[4] & 0x0F) << 8) | frame[5]


def checksum_ok(frame: bytes) -> bool:
  return len(frame) >= 8 and counter(frame) < COUNTER_MAX and frame[3] == crc8_1d((frame[5], frame[4])) ^ CRC_XOR[counter(frame)]


class TiltHold:
  """VCU1's tilt flickers by a count all the time. The levelling ignores that at its normal aim, but passed on lowered
  it keeps correcting: a motor noise every few seconds. This passes on real changes only: HOLD_STEP or more at once,
  smaller ones once they last HOLD_FRAMES. The panda still checks each payload against the latest genuine tilt."""
  def __init__(self):
    self.held: int | None = None
    self.frames = 0  # how long the genuine tilt has been off the held one

  def update(self, genuine_tilt: int) -> int:
    if self.held is None or abs(genuine_tilt - self.held) >= HOLD_STEP:
      self.held, self.frames = genuine_tilt, 0
    elif genuine_tilt == self.held:
      self.frames = 0
    else:
      self.frames += 1
      if self.frames >= HOLD_FRAMES:
        self.held, self.frames = genuine_tilt, 0
    return self.held


def build_payload(genuine: bytes, offset: int, base: int | None = None) -> bytes:
  """The first 8 bytes of frame 59 for 4 cycles later: base (the genuine tilt by default) + offset, counter +
  COUNTER_STEP, new checksum. The box takes the rest from the genuine frame"""
  out = bytearray(genuine[:8])
  value = min(max((tilt(genuine) if base is None else base) + offset, 0), 0xFFF)
  out[4] = (((counter(genuine) + COUNTER_STEP) % COUNTER_MAX) << 4) | (value >> 8)
  out[5] = value & 0xFF
  out[3] = crc8_1d((out[5], out[4])) ^ CRC_XOR[out[4] >> 4]
  return bytes(out)


def channel_configure_args(phase: int) -> bytes:
  """CHANNEL_CONFIGURE schema 3.0: replace frame 59 from VCU1 where cycle % 4 == phase, payloads on 0x700 + phase"""
  fields = struct.pack("<HHBBBBBBBBH", TARGET, TRIGGER, SOURCE_MASK_FR1, DIRECTION_TO_FR2, PHASES - 1, phase,
                       0, 0, 0, 0, PAYLOAD_ID_BASE + phase)
  return bytes([0x30, len(fields)]) + fields


SETUP_COMMANDS = tuple((fb.CMD_CHANNEL_CONFIGURE, channel_configure_args(p)) for p in range(PHASES)) + \
                 ((fb.CMD_INJECTOR_ENABLE, b"\x01"),)


def alt_exp(level: int) -> int:
  """The alternativeExperience bits for the VolvoHeadlightLowering setting: 0 = off, 1-3 = LEVELS"""
  if not 1 <= level <= len(LEVELS):
    return 0
  return ALT_EXP | ((level - 1) << LEVEL_SHIFT)


def offset(alternative_experience: int) -> int:
  """The tilt offset that alternativeExperience asks for, 0 = off"""
  if not alternative_experience & ALT_EXP:
    return 0
  return LEVELS[(alternative_experience >> LEVEL_SHIFT) & 3]


def payloads(frames, bus: int, offset: int, hold: TiltHold | None = None) -> list[tuple[int, bytes, int]]:
  """frames: forwarded frame 59 since the last control frame, as (source, cycle, data). One payload per channel, from its
  latest genuine frame: an older one would be for a cycle that has passed"""
  latest: dict[int, tuple[bytes, int | None]] = {}
  for source, cycle, data in frames:
    if source == fb.SRC_ECU and checksum_ok(data):
      latest[cycle % PHASES] = (data, None if hold is None else hold.update(tilt(data)))
  return [(PAYLOAD_ID_BASE + phase, build_payload(data, offset, base), bus) for phase, (data, base) in latest.items()]
