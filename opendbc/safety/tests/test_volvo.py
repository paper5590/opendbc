#!/usr/bin/env python3
"""
Safety tests for Volvo CMA/SPA.

The safety mode lives at ``opendbc/safety/modes/volvo.h`` and is parameterized
by ``safetyParam``:

  - ``safetyParam == 0``       → CMA platform (Volvo XC40 Recharge)
  - ``safetyParam == VOLVO_FLAG_SPA`` → SPA platform (Volvo S60 Recharge,
    Polestar 2)

The two platforms share LCA/PSCM/etc. addresses on the main and party buses
but use *different* PT-bus addresses and signal scales for ECM_1 and
BUS1_CRUISE_CONTROL. Vehicle speed is read from main-bus SPEED on both, so it
is not platform-dependent. This test file exercises both platforms through the
same generic ``CarSafetyTest`` harness so that any future divergence between
``carstate.py`` and ``volvo.h`` — e.g. a threshold drifting out of sync — is
caught on a laptop instead of in the car.

Companion to: ``opendbc/car/volvo/carstate.py`` (must agree on thresholds).
"""

import pathlib
import re
import unittest
from types import SimpleNamespace

from opendbc.car import flexray_box as fb
from opendbc.car.volvo import headlight_lowering as hl
from opendbc.car.structs import CarParams
from opendbc.safety.tests.libsafety import libsafety_py
import opendbc.safety.tests.common as common
from opendbc.safety.tests.common import CANPackerSafety


# Must match VOLVO_FLAG_SPA in opendbc/safety/modes/volvo.h
VOLVO_FLAG_SPA = 1
VOLVO_FLAG_FLEXRAY_BOX = 2
VOLVO_FLAG_FLEXRAY_RECORD_ONLY = 4

# Must match VOLVO_SPEED_TO_MS in volvo.h and SPEED_TO_MS in carstate.py
VOLVO_SPEED_TO_MS = 0.003977

# Bus layout (must match volvo.h)
VOLVO_MAIN_BUS = 0
VOLVO_PT_BUS = 1
VOLVO_PARTY_BUS = 2

# Shared platform-independent addresses
VOLVO_SPEED         = 0x60
VOLVO_LCA_STEER     = 0x58
VOLVO_LCA_RATE_OF_CHANGE_MAX = 80  # volvo.h
VOLVO_LCA_2         = 0x69
VOLVO_LCA_3         = 0x57
VOLVO_LCA_4         = 0x90
VOLVO_LCA_5         = 0x67
VOLVO_LCA_6         = 0x97
VOLVO_LCA_7         = 0x92
VOLVO_PSCM          = 0x16
VOLVO_PSCM_RELATED  = 0x17
VOLVO_SAS           = 0x55
VOLVO_DRIVER_INPUT  = 0x15

# Addresses panda TX'd with .check_relay = true, grouped by bus
_TX_PARTY_BUS_ADDRS = (
  VOLVO_LCA_STEER, VOLVO_LCA_2, VOLVO_LCA_3, VOLVO_LCA_4,
  VOLVO_LCA_5, VOLVO_LCA_6, VOLVO_LCA_7,
)
_TX_MAIN_BUS_ADDRS = (VOLVO_PSCM, VOLVO_PSCM_RELATED)


class _VolvoPackerSafety:
  """The mid DBC (main and party buses) and the PT DBC as one packer, for the generic tests that look up
  RX checked msgs in self.packer. The two DBCs share no addresses or names, so each msg routes to the one that has it."""

  def __init__(self, *packers: CANPackerSafety):
    self._packers = packers
    self.dbc = SimpleNamespace(
      addr_to_msg={a: m for p in packers for a, m in p.dbc.addr_to_msg.items()},
      name_to_msg={n: m for p in packers for n, m in p.dbc.name_to_msg.items()},
      vals=[v for p in packers for v in p.dbc.vals],
    )

  def make_can_msg_safety(self, name_or_addr, bus, values):
    lookup = "name_to_msg" if isinstance(name_or_addr, str) else "addr_to_msg"
    packer = next(p for p in self._packers if name_or_addr in getattr(p.dbc, lookup))
    return packer.make_can_msg_safety(name_or_addr, bus, values)


class TestVolvoSafetyBase(common.CarSafetyTest):
  """Shared RX/TX/relay tests for both CMA and SPA.

  Subclasses pin down the PT-bus DBC and per-platform gas/cruise encoding.
  """

  TX_MSGS = (
    [[a, VOLVO_PARTY_BUS] for a in _TX_PARTY_BUS_ADDRS]
    + [[a, VOLVO_MAIN_BUS] for a in _TX_MAIN_BUS_ADDRS]
  )
  RELAY_MALFUNCTION_ADDRS = {
    VOLVO_PARTY_BUS: _TX_PARTY_BUS_ADDRS,
    VOLVO_MAIN_BUS: _TX_MAIN_BUS_ADDRS,
  }
  # volvo.h installs no custom fwd hook, so the panda uses the default main<->party
  # forwarding (bus 0 <-> bus 2). For each TX addr with .check_relay=true, the panda
  # automatically refuses to forward from the bus where stock traffic lives TO the
  # bus where openpilot is TX'ing — that's what keeps the stock ECU from fighting us.
  FWD_BLACKLISTED_ADDRS = {
    VOLVO_MAIN_BUS: list(_TX_PARTY_BUS_ADDRS),   # stock on 0 must not forward to 2
    VOLVO_PARTY_BUS: list(_TX_MAIN_BUS_ADDRS),   # stock on 2 must not forward to 0
  }
  STANDSTILL_THRESHOLD = 0.1  # m/s, matches volvo.h

  # Subclasses set these
  SAFETY_PARAM: int = 0
  PT_DBC: str = ""

  MID_DBC = "volvo_mid_1"

  @classmethod
  def setUpClass(cls):
    if cls.__name__ == "TestVolvoSafetyBase":
      cls.safety = None
      raise unittest.SkipTest
    super().setUpClass()

  def setUp(self):
    self.pt_packer = CANPackerSafety(self.PT_DBC)
    self.mid_packer = CANPackerSafety(self.MID_DBC)
    # the generic RX tests look up every RX checked msg in self.packer, and Volvo's span both DBCs
    self.packer = _VolvoPackerSafety(self.mid_packer, self.pt_packer)
    self.safety = libsafety_py.libsafety
    self.safety.set_safety_hooks(CarParams.SafetyModel.volvo, self.SAFETY_PARAM)
    self.safety.init_tests()

  # ---- Abstract methods from CarSafetyTest ----

  def _user_brake_msg(self, brake):
    # volvo.h reads BRAKE_PEDAL_PRESSED_B (bit 46, factor 1, active high)
    values = {"BRAKE_PEDAL_PRESSED_B": 1 if brake else 0}
    return self.mid_packer.make_can_msg_safety("LCA_2", VOLVO_MAIN_BUS, values)

  def _speed_msg(self, speed):
    # Main-bus SPEED, the same message on both platforms. The DBC carries it as
    # raw counts (factor 1) and volvo.h applies VOLVO_SPEED_TO_MS, so convert here.
    values = {"SPEED": round(speed / VOLVO_SPEED_TO_MS)}
    return self.mid_packer.make_can_msg_safety("SPEED", VOLVO_MAIN_BUS, values)

  def _speed_msg_2(self, speed):
    # Volvo's safety mode only consumes a single vehicle-speed source, so the
    # generic rx_hook_speed_mismatch test doesn't apply. Returning None asks
    # the harness to skip it (see common.CarSafetyTest.test_rx_hook_speed_mismatch).
    return None

  # ---- Volvo-specific consistency tests ----

  def _lca_msg(self, enabled: bool, rate: int):
    values = {"LCA_ENABLE_INV": 0 if enabled else 1, "LCA_RATE_OF_CHANGE": rate}
    return self.mid_packer.make_can_msg_safety("LCA", VOLVO_PARTY_BUS, values)

  def test_lca_rate_of_change_limit(self):
    """
    An enabled LCA frame (0x58) can't ask the PSCM for a faster steering rate
    than openpilot's 80 (about 25 deg/s), engaged or not. A disabled frame is
    the stock passthrough, which carries 251 there.
    """
    for controls_allowed in (True, False):
      self.safety.set_controls_allowed(controls_allowed)
      for rate in range(256):
        with self.subTest(controls_allowed=controls_allowed, rate=rate):
          self.assertEqual(rate <= VOLVO_LCA_RATE_OF_CHANGE_MAX, self._tx(self._lca_msg(True, rate)))
          self.assertTrue(self._tx(self._lca_msg(False, rate)))

  def test_tx_hook_wrong_bus_blocked(self):
    """
    Every TX address is pinned to exactly one bus by the VOLVO_TX_MSGS
    allowlist, which safety_tx_hook() enforces before volvo_tx_hook() runs.
    TX attempts anywhere off the allowlisted bus must be rejected, even with
    controls allowed. Also covers the relayed-RX addresses (SAS, DRIVER_INPUT)
    that volvo_tx_hook() used to re-check: they are not TX'able on any bus.
    """
    tx_msgs = {tuple(m) for m in self.TX_MSGS}
    addrs = {addr for addr, _ in tx_msgs} | {VOLVO_SAS, VOLVO_DRIVER_INPUT}
    self.safety.set_controls_allowed(True)
    for addr in sorted(addrs):
      for bus in range(4):
        if (addr, bus) in tx_msgs:
          self.assertTrue(self._tx(common.make_msg(bus, addr)),
                          f"blocked TX addr={hex(addr)} on allowlisted bus={bus}")
        else:
          self.assertFalse(self._tx(common.make_msg(bus, addr)),
                           f"allowed TX addr={hex(addr)} on wrong bus={bus}")

  def test_gas_threshold_self_consistent(self):
    """
    Sanity: the panda's gas_pressed edge is exactly where GAS_PRESSED_THRESHOLD
    is defined. Regression guard for the CMA-vs-SPA scale mismatch bug where
    carstate.py applied CMA thresholds (raw 0-255) to SPA's DBC-scaled percent.
    If you change the threshold in volvo.h, update carstate.py AND this test.
    """
    # Just below threshold → not pressed. Use a value strictly less than threshold.
    just_below = max(self.GAS_PRESSED_THRESHOLD - 1, 0)
    self._rx(self._user_gas_msg(just_below))
    self.assertFalse(self.safety.get_gas_pressed_prev(),
                     f"gas flagged at {just_below} (threshold={self.GAS_PRESSED_THRESHOLD})")

    # Just above threshold → pressed.
    self._rx(self._user_gas_msg(self.GAS_PRESSED_THRESHOLD + 1))
    self.assertTrue(self.safety.get_gas_pressed_prev(),
                    f"gas not flagged above {self.GAS_PRESSED_THRESHOLD}")

  def test_gas_threshold_edge(self):
    """
    gas_pressed is strictly above GAS_PRESSED_THRESHOLD: half the threshold and
    the threshold itself read as released, one DBC step above reads as pressed.
    Kills the volvo.h scaling mutants (e.g. SPA's percent factor applied as a
    division) that the 0 / threshold + 1 checks above can't see.
    """
    for gas in (self.GAS_PRESSED_THRESHOLD / 2, self.GAS_PRESSED_THRESHOLD):
      self._rx(self._user_gas_msg(gas))
      self.assertFalse(self.safety.get_gas_pressed_prev(), f"gas flagged at {gas}")
    self._rx(self._user_gas_msg(self.GAS_PRESSED_THRESHOLD + self.GAS_LSB))
    self.assertTrue(self.safety.get_gas_pressed_prev(),
                    f"gas not flagged one step above {self.GAS_PRESSED_THRESHOLD}")

  def test_vehicle_speed_measured(self):
    """
    The panda's vehicle speed matches what SPEED carries, to within one LSB.
    The scale check below only compares constants; this exercises volvo.h's
    conversion and UPDATE_VEHICLE_SPEED.
    """
    for speed in (0.0, 5.0, 20.0, 35.0):
      for _ in range(6):  # fill the sample buffer (MAX_SAMPLE_VALS) so min and max both settle
        self._rx(self._speed_msg(speed))
      self.assertAlmostEqual(self.safety.get_vehicle_speed_max(), speed, delta=VOLVO_SPEED_TO_MS)
      self.assertAlmostEqual(self.safety.get_vehicle_speed_min(), speed, delta=VOLVO_SPEED_TO_MS)

  def test_speed_scale_self_consistent(self):
    """
    The main-bus SPEED LSB is written out in three places: volvo.h, carstate.py
    and this file. They must agree, or the panda and openpilot disagree about
    vehicle speed. Parsed as text so this holds without importing either.
    """
    root = pathlib.Path(__file__).parents[3]
    sources = {
      "volvo.h": (root / "opendbc/safety/modes/volvo.h",
                  r"#define\s+VOLVO_SPEED_TO_MS\s+([0-9.]+)f?"),
      "carstate.py": (root / "opendbc/car/volvo/carstate.py",
                      r"^SPEED_TO_MS\s*=\s*([0-9.]+)"),
    }
    for name, (path, pattern) in sources.items():
      m = re.search(pattern, path.read_text(), re.MULTILINE)
      self.assertIsNotNone(m, f"could not find the speed LSB in {name}")
      self.assertEqual(float(m.group(1)), VOLVO_SPEED_TO_MS,
                       f"{name} speed LSB disagrees with test_volvo.py")


class TestVolvoCMA(TestVolvoSafetyBase):
  """
  Volvo CMA: XC40 Recharge.

  ECM_1.ACCELERATOR_PEDAL_POS is raw 0-255 (DBC factor 1). Idle is ~20; panda
  fires gas_pressed above 21. carstate.py uses the same raw threshold.
  """
  SAFETY_PARAM = 0
  PT_DBC = "volvo_front_1_cma"
  GAS_PRESSED_THRESHOLD = 21  # raw counts
  GAS_LSB = 1

  def _user_gas_msg(self, gas):
    values = {"ACCELERATOR_PEDAL_POS": gas}
    return self.pt_packer.make_can_msg_safety("ECM_1", VOLVO_PT_BUS, values)

  def _pcm_status_msg(self, enable):
    # CMA cruise is a pair of bools; either one being high enables cruise.
    values = {"CRUISE_CONTROL_ENABLED": 1 if enable else 0,
              "CRUISE_CONTROL_ENABLED_IDLE_TRAFFIC": 0}
    return self.pt_packer.make_can_msg_safety(
      "BUS1_CRUISE_CONTROL", VOLVO_PT_BUS, values)


class TestVolvoSPA(TestVolvoSafetyBase):
  """
  Volvo SPA: S60 Recharge, Polestar 2.

  ECM_1.ACCELERATOR_PEDAL_POS is DBC-scaled to percent (factor 0.00390625,
  range 0-100%). Idle is ~0; panda fires gas_pressed above 1.0%.
  carstate.py MUST use the same percent-based threshold — see
  opendbc/car/volvo/carstate.py. A mismatch here manifests in test_models.py
  as persistent ``panda safety doesn't agree with openpilot: {'gasPressed': N}``.
  """
  SAFETY_PARAM = VOLVO_FLAG_SPA
  PT_DBC = "volvo_front_1_spa"
  GAS_PRESSED_THRESHOLD = 1.0  # percent
  GAS_LSB = 0.00390625  # DBC factor

  def _user_gas_msg(self, gas):
    values = {"ACCELERATOR_PEDAL_POS": gas}
    return self.pt_packer.make_can_msg_safety("ECM_1", VOLVO_PT_BUS, values)

  def _pcm_status_msg(self, enable):
    # SPA cruise signal has DBC factor -1 offset 1, so the "enabled" DBC value
    # is 1 (which encodes as raw bit 0 — panda inverts it).
    values = {"CRUISE_CONTROL_SPA_ENABLED": 1 if enable else 0}
    return self.pt_packer.make_can_msg_safety(
      "BUS1_CRUISE_CONTROL", VOLVO_PT_BUS, values)


class TestVolvoFlexRayBoxBase(TestVolvoSafetyBase):
  """
  Volvo with the FlexRay box: bus 1 is the box's CAN-FD link, not the front_1 CAN. Gas and cruise come from
  forwarded FlexRay frames, which count only while the box's heartbeat and both frames are fresh.
  Read only: the comma may send the host heartbeat, SUBSCRIBE and two queries, nothing that makes the box transmit on FlexRay.
  """
  PT_DBC = "volvo_flexray"
  GAS_PRESSED_THRESHOLD = 1.0  # percent
  GAS_LSB = 0.00390625  # DBC factor
  FRAME_MAX_AGE = 250_000      # VOLVO_FLEXRAY_FRAME_MAX_AGE_US
  HEARTBEAT_MAX_AGE = 2_500_000  # FLEXRAY_BOX_HEARTBEAT_MAX_AGE_US

  FLEXRAY_TX = {(fb.CANID_HOST_HEARTBEAT, VOLVO_PT_BUS): bytes(fb.HOST_HEARTBEAT_LEN),
                (fb.CANID_CMD, VOLVO_PT_BUS): fb.build_cmd(fb.CMD_SUBSCRIBE, 1)}
  TX_MSGS = TestVolvoSafetyBase.TX_MSGS + [list(k) for k in FLEXRAY_TX]
  SCANNED_ADDRS = TestVolvoSafetyBase.SCANNED_ADDRS + [*range(0x1FFFF000, 0x1FFFF020)]

  @classmethod
  def setUpClass(cls):
    if cls.__name__ == "TestVolvoFlexRayBoxBase":
      raise unittest.SkipTest
    super().setUpClass()

  def setUp(self):
    super().setUp()
    # the generic signal tests look messages up by CAN ID, which for these is the forwarded one
    for msg in list(self.pt_packer.dbc.addr_to_msg.values()):
      self.packer.dbc.addr_to_msg[fb.forward_id(fb.SRC_ECU, msg.address, 0)] = msg
    self._prime()

  def _prime(self):
    self._rx(self._heartbeat_msg())
    self._rx(self._user_gas_msg(0))
    self._rx(self._pcm_status_msg(False))

  def _reset(self):
    self.safety.set_safety_hooks(CarParams.SafetyModel.volvo, self.SAFETY_PARAM)
    self.safety.init_tests()

  def _heartbeat_msg(self, data=None, bus=VOLVO_PT_BUS):
    return libsafety_py.make_CANPacket(fb.CANID_HEARTBEAT, bus, fb.build_heartbeat() if data is None else data)

  def _flexray_msg(self, name, values, source=fb.SRC_ECU, cycle=0, tag=fb.FWD_TAG_SINGLE, bus=VOLVO_PT_BUS, frame_id=None, length=32):
    addr, dat, _ = self.pt_packer.make_can_msg(name, bus, values)
    return libsafety_py.make_CANPacket(fb.forward_id(source, addr if frame_id is None else frame_id, cycle, tag), bus, dat[:length])

  def _user_gas_msg(self, gas, **kwargs):
    return self._flexray_msg("VCU_STATUS_1C", {"ACCEL_PEDAL": gas}, **kwargs)

  def _pcm_status_msg(self, enable, **kwargs):
    return self._flexray_msg("VCU_STATUS_0E", {"CRUISE_ENABLED": 1 if enable else 0}, **kwargs)

  def _raw_msg(self, name, bus, raw_values):
    msg = self.packer.dbc.name_to_msg[name]
    if msg.address not in self.pt_packer.dbc.addr_to_msg:
      return super()._raw_msg(name, bus, raw_values)
    return self._flexray_msg(name, {sig: raw * msg.sigs[sig].factor + msg.sigs[sig].offset for sig, raw in raw_values.items()})

  def test_tx_hook_wrong_bus_blocked(self):
    self.safety.set_controls_allowed(True)
    allowed = {(a, b): bytes(8) for a, b in TestVolvoSafetyBase.TX_MSGS} | self.FLEXRAY_TX
    for (addr, _), dat in allowed.items():
      for bus in range(4):
        self.assertEqual((addr, bus) in allowed, self._tx(common.make_msg(bus, addr, dat=dat)), f"{addr=:#x} {bus=}")

  def test_flexray_tx_without_controls(self):
    # the box only forwards frames once it is subscribed to, which has to happen before engaging
    self.safety.set_controls_allowed(False)
    for (addr, bus), dat in self.FLEXRAY_TX.items():
      self.assertTrue(self._tx(common.make_msg(bus, addr, dat=dat)))

  def test_flexray_tx_lengths(self):
    for (addr, bus), dat in self.FLEXRAY_TX.items():
      self.assertFalse(self._tx(common.make_msg(bus, addr, dat=dat[:8])))

  def test_only_read_commands_allowed(self):
    # and the link rate, 2 or 5 Mbit/s: it doesn't touch FlexRay
    self.safety.set_controls_allowed(True)
    for cmd in range(0x100):
      for major in (fb.PROTO_MAJOR, fb.PROTO_MAJOR + 1):
        dat = bytes([major << 4]) + fb.build_cmd(cmd, 1, b"\x01")[1:]
        allowed = (fb.CMD_SUBSCRIBE, fb.CMD_GET_INVENTORY, fb.CMD_GET_STATUS, fb.CMD_SET_DATA_RATE)
        self.assertEqual(cmd in allowed and major == fb.PROTO_MAJOR,
                         self._tx(common.make_msg(VOLVO_PT_BUS, fb.CANID_CMD, dat=dat)), f"{cmd=:#x} {major=}")

  def test_data_rate_codes(self):
    for code, ok in ((fb.DATA_RATE_2M, True), (fb.DATA_RATE_5M, True), (2, False), (0xFF, False)):
      self.assertEqual(ok, self._tx(common.make_msg(VOLVO_PT_BUS, fb.CANID_CMD, dat=fb.build_cmd(fb.CMD_SET_DATA_RATE, 1, bytes([code])))), code)
    self.assertFalse(self._tx(common.make_msg(VOLVO_PT_BUS, fb.CANID_CMD, dat=fb.build_cmd(fb.CMD_SET_DATA_RATE, 1, b""))))

  def test_no_flexray_injection(self):
    # injection payloads go out on the 11-bit FlexRay frame ID
    self.safety.set_controls_allowed(True)
    for frame_id in range(0x800):
      self.assertFalse(self._tx(common.make_msg(VOLVO_PT_BUS, frame_id, dat=bytes(32))))

  # VolvoHeadlightLowering: the box replaces VCU1's frame 59, the body tilt, with payloads from the comma
  def _genuine59(self, tilt, source=fb.SRC_ECU, counter=0):
    frame = bytearray(bytes.fromhex("0000470000000000"))
    frame[4], frame[5] = (counter << 4) | (tilt >> 8), tilt & 0xFF
    return libsafety_py.make_CANPacket(fb.forward_id(source, hl.TARGET, 0), VOLVO_PT_BUS, bytes(frame) + bytes(24))

  def _payload(self, tilt, phase=0, bus=VOLVO_PT_BUS, length=8):
    frame = bytearray(8)
    frame[4], frame[5] = tilt >> 8, tilt & 0xFF
    return common.make_msg(bus, hl.PAYLOAD_ID_BASE + phase, dat=bytes(frame) + bytes(length - 8))

  def _lowering(self, on=True):
    self.safety.set_alternative_experience(hl.ALT_EXP if on else 0)

  def test_lowering_needs_the_setting(self):
    self._lowering(False)
    self._rx(self._genuine59(1960))
    self.assertFalse(self._tx(common.make_msg(VOLVO_PT_BUS, fb.CANID_CMD, dat=fb.build_cmd(hl.SETUP_COMMANDS[0][0], 1, hl.SETUP_COMMANDS[0][1]))))
    self.assertFalse(self._tx(common.make_msg(VOLVO_PT_BUS, fb.CANID_CMD, dat=fb.build_cmd(fb.CMD_INJECTOR_ENABLE, 1, b"\x01"))))
    self.assertFalse(self._tx(self._payload(1960 + 250)))

  def test_lowering_commands(self):
    self._lowering()

    def cmd(c, args):
      return self._tx(common.make_msg(VOLVO_PT_BUS, fb.CANID_CMD, dat=fb.build_cmd(c, 1, args)))
    for c, args in hl.SETUP_COMMANDS:
      self.assertTrue(cmd(c, args))
    self.assertTrue(cmd(fb.CMD_INJECTOR_ENABLE, b"\x00"))
    self.assertFalse(cmd(fb.CMD_INJECTOR_ENABLE, b"\x02"))
    good = hl.channel_configure_args(2)
    for i in range(len(good)):  # any other field: another frame, side, cycle or payload ID
      bad = bytearray(good)
      bad[i] ^= 0x01
      self.assertFalse(cmd(fb.CMD_CHANNEL_CONFIGURE, bytes(bad)), f"byte {i}")
    self.assertFalse(cmd(fb.CMD_CHANNEL_CONFIGURE, good[:-1]))
    # the others still: relay, reboot, firmware
    for c in range(0x100):
      if c not in (fb.CMD_SUBSCRIBE, fb.CMD_GET_INVENTORY, fb.CMD_GET_STATUS, fb.CMD_INJECTOR_ENABLE, fb.CMD_CHANNEL_CONFIGURE,
                   fb.CMD_SET_DATA_RATE):
        self.assertFalse(cmd(c, b"\x01"), f"{c=:#x}")

  def test_lowering_payload_limits(self):
    self._lowering()
    self._rx(self._genuine59(1960))
    for phase in range(hl.PHASES):
      self.assertTrue(self._tx(self._payload(1960 + max(hl.LEVELS), phase)))
    for offset in (0, hl.MAX_OFFSET):
      self.assertTrue(self._tx(self._payload(1960 + offset)))
    for offset in (-1, hl.MAX_OFFSET + 1):
      self.assertFalse(self._tx(self._payload(1960 + offset)), offset)
    self.assertFalse(self._tx(self._payload(1960 + max(hl.LEVELS), phase=hl.PHASES)))
    self.assertFalse(self._tx(self._payload(1960 + max(hl.LEVELS), bus=0)))
    self.assertFalse(self._tx(self._payload(1960 + max(hl.LEVELS), length=32)))

  def test_lowering_payload_needs_a_fresh_genuine_frame(self):
    self._lowering()
    self.assertFalse(self._tx(self._payload(1960 + max(hl.LEVELS))))
    for source in (fb.SRC_VEHICLE, fb.SRC_INJECTED, fb.SRC_BYPASS):
      self._rx(self._genuine59(1960, source=source))
    self.assertFalse(self._tx(self._payload(1960 + max(hl.LEVELS))))
    self.safety.set_timer(1_000_000)
    self._rx(self._genuine59(1960))
    self.assertTrue(self._tx(self._payload(1960 + max(hl.LEVELS))))
    self.safety.set_timer(1_000_000 + 100_001)
    self.assertFalse(self._tx(self._payload(1960 + max(hl.LEVELS))))

  def test_lowering_follows_the_latest_genuine_tilt(self):
    self._lowering()
    self._rx(self._genuine59(1960))
    self._rx(self._genuine59(1600))
    self.assertFalse(self._tx(self._payload(1960 + max(hl.LEVELS))))
    self.assertTrue(self._tx(self._payload(1600 + max(hl.LEVELS))))

  def test_no_flexray_without_flag(self):
    self.safety.set_safety_hooks(CarParams.SafetyModel.volvo, self.SAFETY_PARAM & ~VOLVO_FLAG_FLEXRAY_BOX)
    self.safety.init_tests()
    self._prime()
    self._rx(self._pcm_status_msg(True))
    self.assertFalse(self.safety.get_controls_allowed())
    for (addr, bus), dat in self.FLEXRAY_TX.items():
      self.assertFalse(self._tx(common.make_msg(bus, addr, dat=dat)))

  def test_front_1_ignored(self):
    for dbc, cruise in (("volvo_front_1_cma", "CRUISE_CONTROL_ENABLED"), ("volvo_front_1_spa", "CRUISE_CONTROL_SPA_ENABLED")):
      packer = CANPackerSafety(dbc)
      self._rx(packer.make_can_msg_safety("BUS1_CRUISE_CONTROL", VOLVO_PT_BUS, {cruise: 0}))
      self._rx(packer.make_can_msg_safety("BUS1_CRUISE_CONTROL", VOLVO_PT_BUS, {cruise: 1}))
      self.assertFalse(self.safety.get_controls_allowed())
      self._rx(packer.make_can_msg_safety("ECM_1", VOLVO_PT_BUS, {"ACCELERATOR_PEDAL_POS": 100}))
      self.assertFalse(self.safety.get_gas_pressed_prev())

  def test_cruise_needs_heartbeat(self):
    self._reset()
    self._rx(self._user_gas_msg(0))
    self._rx(self._pcm_status_msg(True))
    self.assertFalse(self.safety.get_controls_allowed())

  def test_cruise_needs_gas_frames(self):
    # without the pedal the panda can't see an override, so there is no engaging
    self._reset()
    self._rx(self._heartbeat_msg())
    self._rx(self._pcm_status_msg(True))
    self.assertFalse(self.safety.get_controls_allowed())
    self._rx(self._user_gas_msg(0))
    self._rx(self._pcm_status_msg(True))
    self.assertTrue(self.safety.get_controls_allowed())

  def test_record_only(self):
    self.safety.set_safety_hooks(CarParams.SafetyModel.volvo, self.SAFETY_PARAM | VOLVO_FLAG_FLEXRAY_RECORD_ONLY)
    self.safety.init_tests()
    self._prime()
    for enable in (True, False, True):
      self._rx(self._pcm_status_msg(enable))
      self.assertFalse(self.safety.get_controls_allowed())
    self._rx(self._user_gas_msg(50))
    self.assertTrue(self.safety.get_gas_pressed_prev())
    for (addr, bus), dat in self.FLEXRAY_TX.items():
      self.assertTrue(self._tx(common.make_msg(bus, addr, dat=dat)))

  def test_controls_drop_without_cruise_frames(self):
    self._reset()
    self._rx(self._heartbeat_msg())
    self._rx(self._user_gas_msg(0))
    self.safety.set_controls_allowed(True)
    self._rx(self._speed_msg(10))
    self.assertFalse(self.safety.get_controls_allowed())

  def test_invalid_heartbeats(self):
    good = fb.build_heartbeat()
    cases = {"crc": good[:7] + bytes([good[7] ^ 1]), "major": fb.build_heartbeat(proto_major=2), "short": good[:7], "long": good + bytes(4)}
    for name, data in cases.items():
      with self.subTest(name):
        self._reset()
        self._rx(self._heartbeat_msg(data))
        self._rx(self._user_gas_msg(0))
        self._rx(self._pcm_status_msg(True))
        self.assertFalse(self.safety.get_controls_allowed())
    self._reset()
    self._rx(self._heartbeat_msg(bus=0))
    self._rx(self._user_gas_msg(0))
    self._rx(self._pcm_status_msg(True))
    self.assertFalse(self.safety.get_controls_allowed())

  def test_every_source_and_routed_cycle(self):
    for source in fb.GENUINE_SOURCES:
      for cycle in (0, 4, 60):
        with self.subTest(source=source, cycle=cycle):
          self._reset()
          self._prime()
          self._rx(self._user_gas_msg(50, source=source, cycle=cycle))
          self.assertTrue(self.safety.get_gas_pressed_prev())
          self._rx(self._pcm_status_msg(True, source=source, cycle=cycle))
          self.assertTrue(self.safety.get_controls_allowed())

  def test_other_frames_ignored(self):
    for kwargs in ({"source": fb.SRC_INJECTED}, {"tag": fb.FWD_TAG_SEGMENTED}, {"tag": 0}, {"frame_id": 15}, {"length": 24},
                   {"cycle": 1}, {"cycle": 2}, {"cycle": 63}, {"bus": 0}, {"bus": 2}):
      with self.subTest(**kwargs):
        self._rx(self._pcm_status_msg(True, **kwargs))
        self.assertFalse(self.safety.get_controls_allowed())
        self._rx(self._user_gas_msg(50, **kwargs))
        self.assertFalse(self.safety.get_gas_pressed_prev())

  def _run(self, start, stop, heartbeat=True, cruise=True, gas=True):
    for t in range(start, stop, 10_000):
      self.safety.set_timer(t)
      if heartbeat:
        self._rx(self._heartbeat_msg())
      if gas:
        self._rx(self._user_gas_msg(50))
      if cruise:
        self._rx(self._pcm_status_msg(True))
      self._rx(self._speed_msg(10))

  def test_stale_disengages(self):
    for lost, max_age in (("heartbeat", self.HEARTBEAT_MAX_AGE), ("cruise", self.FRAME_MAX_AGE), ("gas", self.FRAME_MAX_AGE)):
      with self.subTest(lost):
        self._reset()
        self._prime()
        self._run(0, 10_000)
        self.assertTrue(self.safety.get_controls_allowed())
        self._run(10_000, max_age + 10_000, **{lost: False})
        self.assertTrue(self.safety.get_controls_allowed())
        self.assertTrue(self.safety.get_gas_pressed_prev())
        self._run(max_age + 10_000, max_age + 20_000, **{lost: False})
        self.assertFalse(self.safety.get_controls_allowed())
        self.assertEqual(lost == "cruise", self.safety.get_gas_pressed_prev())  # as in carstate.py

  def test_speed_without_flexray_flag_keeps_controls(self):
    self.safety.set_safety_hooks(CarParams.SafetyModel.volvo, self.SAFETY_PARAM & ~VOLVO_FLAG_FLEXRAY_BOX)
    self.safety.init_tests()
    self.safety.set_controls_allowed(True)
    self.safety.set_timer(10_000_000)
    self._rx(self._speed_msg(10))
    self.assertTrue(self.safety.get_controls_allowed())


class TestVolvoCMAFlexRayBox(TestVolvoFlexRayBoxBase):
  SAFETY_PARAM = VOLVO_FLAG_FLEXRAY_BOX


class TestVolvoSPAFlexRayBox(TestVolvoFlexRayBoxBase):
  SAFETY_PARAM = VOLVO_FLAG_SPA | VOLVO_FLAG_FLEXRAY_BOX


class TestVolvoIgnition(common.CanIgnitionSafetyTest):
  """
  Main-bus 0x150 power state, IGN_DRAFT (byte 0 bits 5-4). The frames are the ones the car sends:
  1 while a diagnostic interface keeps it awake with the car off (the harness ignition line is high
  then too), 3 once the car is on, through park and reverse, 0 as it goes to sleep. 2 was never seen.
  """
  VOLVO_FRAMES = {0: 0xCC, 1: 0x94, 3: 0xB4}  # IGN_DRAFT -> byte 0
  IGNITION_VALUES = tuple(VOLVO_FRAMES)
  IGNITION_ON_VALUES = {3}

  def _ignition_msg(self, value, counter=None, bus=0):
    return common.make_msg(bus, 0x150, dat=bytes([self.VOLVO_FRAMES[value]]) + b"\x00" * 7)

  def test_ignition_other_cars_0x150_ignored(self):
    """0x150 is used by other cars (e.g. Rivian): only the exact Volvo frames are read"""
    on = bytes([self.VOLVO_FRAMES[3]]) + b"\x00" * 7
    for dat in (
      bytes([0xB4]) + b"\x01" + b"\x00" * 6,  # IGN_DRAFT=3 with data in another byte
      bytes([0xB4]) + b"\x00" * 6 + b"\x80",
      bytes([0x30]) + b"\x00" * 7,            # IGN_DRAFT=3 bits, unknown byte 0
      bytes([0xA4]) + b"\x00" * 7,            # IGN_DRAFT=2, never seen on the car
      bytes([0xFF]) * 8,
    ):
      with self.subTest(dat=dat.hex()):
        self.safety.init_tests()
        self.assertFalse(self._ignition(common.make_msg(0, 0x150, dat=dat), read=False))
        self.assertTrue(self._ignition(common.make_msg(0, 0x150, dat=on), read=True))
        self.assertTrue(self._ignition(common.make_msg(0, 0x150, dat=dat), read=False))


class TestVolvoIgnitionComfortMode(common.SafetyTestBase):
  """
  In comfort mode kept on with the key (lock, unlock, brake and hazard button) and nobody in the seat, the car is on
  (power steering too) but 0x150 says awake (1), as with a diagnostic interface and the car off. The power steering
  module's 0x16 byte 2 bit 0 tells them apart: 1 while it's on, 0 while the car is only awake. Read only after a Volvo
  0x150 frame, since other cars use 0x16 too. Frames from the car.
  """
  AWAKE = common.make_msg(0, 0x150, dat=bytes([0x94]) + b"\x00" * 7)
  ON = common.make_msg(0, 0x150, dat=bytes([0xB4]) + b"\x00" * 7)
  ASLEEP = common.make_msg(0, 0x150, dat=bytes([0xCC]) + b"\x00" * 7)
  STEERING_ON = common.make_msg(0, 0x16, dat=bytes.fromhex("8019f99a98ff5fac"))   # comfort mode, nobody in the seat
  STEERING_OFF = common.make_msg(0, 0x16, dat=bytes.fromhex("8070c09a98ffeeac"))  # diagnostic interface, car off
  SAFETY_MODEL = CarParams.SafetyModel.volvo

  def _ignition(self, msg, read: bool) -> bool:
    self.safety.ignition_can_cnt = 1234
    self.safety.ignition_can_hook(msg)
    self.assertEqual(read, self.safety.ignition_can_cnt == 0, "msg read" if read else "msg ignored")
    return self.safety.get_ignition_can()

  def test_comfort_mode_is_on(self):
    self.assertFalse(self._ignition(self.AWAKE, read=True))
    self.assertTrue(self._ignition(self.STEERING_ON, read=True))
    self.assertTrue(self._ignition(self.AWAKE, read=True))

  def test_diagnostic_interface_stays_off(self):
    self.assertFalse(self._ignition(self.AWAKE, read=True))
    self.assertFalse(self._ignition(self.STEERING_OFF, read=True))
    self.assertFalse(self._ignition(self.AWAKE, read=True))

  def test_comfort_mode_ends(self):
    self._ignition(self.AWAKE, read=True)
    self._ignition(self.STEERING_ON, read=True)
    self.assertFalse(self._ignition(self.STEERING_OFF, read=True))

  def test_on_stays_on_while_switching_off(self):
    self._ignition(self.ON, read=True)
    self.assertTrue(self._ignition(self.STEERING_OFF, read=True))
    self.assertFalse(self._ignition(self.ASLEEP, read=True))

  def test_asleep_ignores_steering(self):
    self._ignition(self.ASLEEP, read=True)
    self.assertFalse(self._ignition(self.STEERING_ON, read=False))

  def test_steering_ignored_before_a_volvo_0x150(self):
    self.assertFalse(self._ignition(self.STEERING_ON, read=False))
    self.assertFalse(self._ignition(self.AWAKE, read=True))

  def test_steering_read_on_the_party_bus(self):
    # onroad the relay opens, and the power steering module's 0x16 is then only on bus 2
    self._ignition(self.AWAKE, read=True)
    self.assertTrue(self._ignition(common.make_msg(2, 0x16, dat=bytes.fromhex("8019f99a98ff5fac")), read=True))
    self.assertTrue(self._ignition(self.AWAKE, read=True))
    self.assertFalse(self._ignition(common.make_msg(2, 0x16, dat=bytes.fromhex("8070c09a98ffeeac")), read=True))

  def test_steering_on_bus_1_ignored(self):
    self._ignition(self.AWAKE, read=True)
    self.assertFalse(self._ignition(common.make_msg(1, 0x16, dat=bytes.fromhex("8019f99a98ff5fac")), read=False))

  def test_0x80_no_longer_read(self):
    self._ignition(self.AWAKE, read=True)
    self.assertFalse(self._ignition(common.make_msg(0, 0x80, dat=bytes.fromhex("462b000001153008")), read=False))

  def test_steering_on_expires_without_0x16(self):
    # 0x16 comes 5 times per 0x150; if it stops for a second, the awake car counts as off again
    self._ignition(self.AWAKE, read=True)
    self._ignition(self.STEERING_ON, read=True)
    results = [self._ignition(self.AWAKE, read=True) for _ in range(12)]
    self.assertTrue(results[0])
    self.assertFalse(results[-1])

  def test_reset_forgets(self):
    self._ignition(self.AWAKE, read=True)
    self._ignition(self.STEERING_ON, read=True)
    self.safety.init_tests()
    self.assertFalse(self._ignition(self.STEERING_ON, read=False))


if __name__ == "__main__":
  unittest.main()
