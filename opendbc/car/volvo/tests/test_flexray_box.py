import unittest
from unittest import mock

from opendbc.can import CANPacker
from opendbc.car import Bus, car_helpers, gen_empty_fingerprint, structs
from opendbc.car import flexray_box as fb
from opendbc.car.car_helpers import interfaces
from opendbc.car.can_definitions import CanData
from opendbc.car.volvo import headlight_lowering as hl
from opendbc.car.volvo.values import CAR, FLEXRAY_RECORD_ONLY, VolvoFlags
from opendbc.safety.tests.libsafety import libsafety_py
from opendbc.testing import parameterized

FLEXRAY = CANPacker('volvo_flexray')
MID = CANPacker('volvo_mid_1')
SAFETY_PARAMS = {CAR.VOLVO_XC40_RECHARGE: 0, CAR.VOLVO_S60_RECHARGE: 1, CAR.POLESTAR_2: 1}


def get_params(car, box=True, record_only=False, blinkers=True):
  fingerprint = gen_empty_fingerprint()
  if box:
    fingerprint[1][fb.CANID_HEARTBEAT] = fb.HEARTBEAT_LEN
  with mock.patch('opendbc.car.volvo.interface.FLEXRAY_RECORD_ONLY', record_only):
    CP = interfaces[car].get_params(car, fingerprint, [], False, False, False)
  if blinkers:
    CP.alternativeExperience |= 256  # the VolvoFlexrayBlinkers setting
  return CP


def frame59(tilt, counter):
  frame = bytearray(bytes.fromhex("0000470000000000"))
  frame[4], frame[5] = (counter << 4) | (tilt >> 8), tilt & 0xFF
  frame[3] = hl.crc8_1d((frame[5], frame[4])) ^ hl.CRC_XOR[counter]
  return bytes(frame)


def forwarded(name, values, source=fb.SRC_ECU, cycle=4):
  addr, dat, bus = FLEXRAY.make_can_msg(name, 1, values)
  return fb.forward_id(source, addr, cycle), dat, bus


class TestVolvoFlexRayBox(unittest.TestCase):
  def _start(self, car=CAR.VOLVO_XC40_RECHARGE, record_only=False):
    self.CP = get_params(car, record_only=record_only)
    self.CI = interfaces[car](self.CP)
    self.safety = libsafety_py.libsafety
    self.safety.set_safety_hooks(self.CP.safetyConfigs[0].safetyModel.raw, self.CP.safetyConfigs[0].safetyParam)
    self.safety.init_tests()
    self.frame = 0
    self.box_acks = False  # answer commands like the box
    self.acks: list = []
    self.tilt59: int | None = None  # forward VCU1's frame 59 with this tilt, in both cycles of each control frame

  def _step(self, n=1, heartbeat=True, cruise=False, gas=0., blinker=(0, 0), blindspot=(0, 0), set_speed=27.):
    """n control frames of car, openpilot and panda together. None = the frame is missing"""
    for _ in range(n):
      msgs = [MID.make_can_msg('SPEED', 0, {'SPEED': 3000})]
      if heartbeat and self.frame % 10 == 0:
        msgs.append((fb.CANID_HEARTBEAT, fb.build_heartbeat(self.frame // 10), 1))
      if gas is not None:
        msgs.append(forwarded('VCU_STATUS_1C', {'ACCEL_PEDAL': gas}))
      if cruise is not None:
        msgs.append(forwarded('VCU_STATUS_0E', {'CRUISE_ENABLED': int(cruise)}))
      if blinker is not None:
        msgs.append(forwarded('SWM', {'LEFT_SIGNAL_ACTIVE': blinker[0], 'RIGHT_SIGNAL_ACTIVE': blinker[1]}, fb.SRC_VEHICLE))
      if blindspot is not None:
        msgs.append(forwarded('RADAR_INFO', {'BLIND_SPOT_LEFT': blindspot[0], 'BLIND_SPOT_RIGHT': blindspot[1]}, fb.SRC_VEHICLE))
      if set_speed is not None:
        msgs.append(forwarded('CRUISE', {'CRUISE_SET_SPEED': set_speed, 'CRUISE_SET_SPEED_DISPLAYED': 100}, fb.SRC_VEHICLE, cycle=7))
      msgs += self.acks
      self.acks = []
      if self.tilt59 is not None:
        for cycle in (2 * self.frame % 64, (2 * self.frame + 1) % 64):
          msgs.append((fb.forward_id(fb.SRC_ECU, hl.TARGET, cycle), frame59(self.tilt59, self.frame % 15) + bytes(24), 1))
      self.safety.set_timer(self.frame * 10_000)
      for address, dat, bus in msgs:
        self.safety.safety_rx_hook(libsafety_py.make_CANPacket(address, bus, dat))
      CS = self.CI.update([(1 + self.frame * 10_000_000, msgs)])
      _, sends = self.CI.apply(structs.CarControl().as_reader(), 0)
      self.sends = sends
      for address, dat, bus in sends:
        if bus == 1:
          self.assertTrue(self.safety.safety_tx_hook(libsafety_py.make_CANPacket(address, bus, dat)), hex(address))
          if self.box_acks and address == fb.CANID_CMD:
            self.acks.append((fb.CANID_CMD_ACK, bytes([dat[1], dat[2], fb.ACK_OK]), 1))
      self.frame += 1
    return CS

  @parameterized("car, param", SAFETY_PARAMS.items())
  def test_params(self, car, param):
    CP = get_params(car)
    self.assertEqual(CP.flags, VolvoFlags.FLEXRAY_BOX)
    self.assertEqual(CP.safetyConfigs[0].safetyParam, param | 2)
    self.assertFalse(CP.openpilotLongitudinalControl or CP.alphaLongitudinalAvailable)
    self.assertNotIn(Bus.pt, interfaces[car](CP).can_parsers)

    CP = get_params(car, box=False)
    self.assertEqual(CP.flags, 0)
    self.assertEqual(CP.safetyConfigs[0].safetyParam, param)
    self.assertNotIn(Bus.adas, interfaces[car](CP).can_parsers)

  @parameterized("car, param", SAFETY_PARAMS.items())
  def test_record_only(self, car, param):
    """openpilot can't engage, whatever the car does, but the signals are still in the log to compare with the car"""
    self._start(car, record_only=True)
    self.assertEqual(self.CP.safetyConfigs[0].safetyParam, param | 2 | 4)
    self.CP.alternativeExperience |= 64  # double tap
    for cruise in (False, True, False, True, True):
      CS = self._step(5, cruise=cruise, gas=50., blinker=(1, 0))
      self.assertTrue(CS.blockPcmEnable)
      self.assertFalse(self.safety.get_controls_allowed())
      self.assertEqual(CS.cruiseState.enabled, cruise)
      self.assertTrue(CS.gasPressed and CS.leftBlinker)
      self.assertEqual(self.CI.CS.flexray_recording.state, 'starting')
    self._step(1000)  # this box doesn't answer commands
    self.assertEqual(self.CI.CS.flexray_recording.state, 'failed')

  def test_engages_while_recording(self):
    """the default: recording doesn't depend on FLEXRAY_RECORD_ONLY, and the box not answering it doesn't disengage"""
    self.assertFalse(FLEXRAY_RECORD_ONLY)
    self._start()
    self.assertEqual(self.CI.CS.flexray_recording.state, 'starting')
    self._step(5)
    CS = self._step(1000, cruise=True)
    self.assertFalse(CS.blockPcmEnable)
    self.assertTrue(CS.cruiseState.enabled and self.safety.get_controls_allowed())
    self.assertEqual(self.CI.CS.flexray_recording.state, 'failed')

  def test_record_only_needs_box(self):
    CP = get_params(CAR.VOLVO_XC40_RECHARGE, box=False, record_only=True)
    self.assertEqual((CP.flags, CP.safetyConfigs[0].safetyParam), (0, 0))

  @parameterized("car, param", SAFETY_PARAMS.items())
  def test_signals_match_panda(self, car, param):
    self._start(car)
    self._step(5)
    for cruise in (False, True, False):
      for gas in (0., 1., 1.01, 100.):
        CS = self._step(cruise=cruise, gas=gas)
        self.assertEqual(CS.cruiseState.enabled, cruise)
        self.assertEqual(CS.gasPressed, gas > 1)
        self.assertEqual(self.safety.get_controls_allowed(), cruise)
        self.assertEqual(self.safety.get_gas_pressed_prev(), gas > 1)

  def test_blinkers(self):
    self._start()
    for blinker in ((0, 0), (1, 0), (0, 1), (1, 1)):
      CS = self._step(blinker=blinker)
      self.assertEqual((CS.leftBlinker, CS.rightBlinker), tuple(map(bool, blinker)))

  def test_blinkers_are_opt_in(self):
    CI = interfaces[CAR.VOLVO_XC40_RECHARGE](get_params(CAR.VOLVO_XC40_RECHARGE, blinkers=False))
    for i in range(20):
      heartbeat = (fb.CANID_HEARTBEAT, fb.build_heartbeat(i), 1)
      CS = CI.update([(1 + i * 10_000_000, [heartbeat, forwarded('SWM', {'LEFT_SIGNAL_ACTIVE': 1, 'RIGHT_SIGNAL_ACTIVE': 0})])])
      self.assertFalse(CS.leftBlinker or CS.rightBlinker)

  @parameterized("lost, timeout", [('gas', 26), ('cruise', 26), ('heartbeat', 252)])
  def test_lost_frames(self, lost, timeout):
    self._start()
    ok = {'gas': 50., 'cruise': True, 'blinker': (1, 0)}
    CS = self._step(11, **ok)
    self.assertTrue(CS.cruiseState.enabled and CS.gasPressed and CS.leftBlinker and self.safety.get_controls_allowed())
    CS = self._step(24, **{**ok, lost: None})
    self.assertTrue(CS.cruiseState.enabled and self.safety.get_controls_allowed())
    CS = self._step(timeout - 24, **{**ok, lost: None})
    self.assertFalse(CS.cruiseState.enabled or self.safety.get_controls_allowed())
    self.assertEqual(CS.gasPressed, lost == 'cruise')
    self.assertEqual(self.safety.get_gas_pressed_prev(), lost == 'cruise')
    self.assertEqual(CS.leftBlinker, lost != 'heartbeat')

  def test_lost_blinker_frame_turns_them_off(self):
    self._start()
    ok = {'cruise': True}
    self.assertTrue(self._step(11, blinker=(1, 0), **ok).leftBlinker)
    CS = self._step(26, blinker=None, **ok)
    self.assertFalse(CS.leftBlinker)
    self.assertTrue(CS.cruiseState.enabled)

  def test_blind_spot(self):
    self._start()
    for blindspot in ((0, 0), (1, 0), (0, 1), (1, 1)):
      CS = self._step(blindspot=blindspot)
      self.assertEqual((CS.leftBlindspot, CS.rightBlindspot), tuple(map(bool, blindspot)))

  def test_lost_blind_spot_frame_turns_it_off(self):
    self._start()
    self.assertTrue(self._step(11, blindspot=(1, 1)).leftBlindspot)
    CS = self._step(26, blindspot=None)
    self.assertFalse(CS.leftBlindspot or CS.rightBlindspot)

  def test_set_speed(self):
    """the speed cruise holds, in m/s: the dashboard shows a little more (CRUISE_SET_SPEED_DISPLAYED)"""
    self._start()
    for set_speed in (10.34375, 26.96875):
      self.assertAlmostEqual(self._step(set_speed=set_speed).cruiseState.speed, set_speed)

  def test_set_speed_only_in_its_cycles(self):
    """frame 36 carries other data in the cycles where cycle % 4 != 3"""
    self._start()
    self._step(set_speed=26.96875)
    other = forwarded('CRUISE', {'CRUISE_SET_SPEED': 5.}, fb.SRC_VEHICLE, cycle=4)
    CS = self.CI.update([(1 + self.frame * 10_000_000, [other])])
    self.assertAlmostEqual(CS.cruiseState.speed, 26.96875)

  def test_lost_set_speed_frame(self):
    self._start()
    self.assertAlmostEqual(self._step(11).cruiseState.speed, 27.)
    self.assertEqual(self._step(26, set_speed=None).cruiseState.speed, 0.)

  def test_subscribes_disengaged(self):
    self._start()
    self._step()
    cmds = [dat for address, dat, _ in self.sends if address == fb.CANID_CMD]
    # frames 14 (cruise), 28 (gas), 20 (blinkers) and 31 (blind spot) every 4th cycle; 36 (set speed) in cycles 3, 7, ...
    self.assertEqual(cmds, [fb.build_cmd(fb.CMD_SUBSCRIBE, 1, bytes([2, 5, 14, 0, 3, 0, 28, 0, 3, 0, 20, 0, 3, 0, 31, 0, 3, 0, 36, 0, 3, 3]))])

  def _lowering(self, on=True, level=1):
    self._start()
    if on:
      self.CP.alternativeExperience |= hl.alt_exp(level)  # the VolvoHeadlightLowering setting
      self.safety.set_alternative_experience(self.CP.alternativeExperience)
    self.box_acks = True
    self.tilt59 = 0x7A9

  def _sent(self, n):
    out = []
    for _ in range(n):
      self._step()
      out += self.sends
    return out

  def test_stays_at_2m_without_a_fast_panda(self):
    self._start()
    self.box_acks = True
    self.assertNotIn(fb.CMD_SET_DATA_RATE, [s[1][1] for s in self._sent(1000) if s[0] == fb.CANID_CMD])

  def test_asks_for_5m(self):
    """once subscribed, the box is asked to run its link at 5 Mbit/s, which the panda allows (see _step)"""
    self._start()
    self.CP.flags |= VolvoFlags.FLEXRAY_FAST_LINK.value
    self.box_acks = True
    cmds = [s[1] for s in self._sent(100) if s[0] == fb.CANID_CMD]
    self.assertIn(fb.build_cmd(fb.CMD_SET_DATA_RATE, cmds.index(next(c for c in cmds if c[1] == fb.CMD_SET_DATA_RATE)) + 1,
                               bytes([fb.DATA_RATE_5M])), cmds)

  def test_headlight_lowering_is_opt_in(self):
    self._lowering(on=False)
    sends = self._sent(300)
    self.assertFalse([s for s in sends if s[0] in range(0x700, 0x704)])
    self.assertFalse([s for s in sends if s[0] == fb.CANID_CMD and s[1][1] in (fb.CMD_CHANNEL_CONFIGURE, fb.CMD_INJECTOR_ENABLE)])

  def test_headlight_lowering(self):
    """the box gets the channels, then a payload for every genuine frame 59, all allowed by the panda (see _step)"""
    self._lowering()
    sends = self._sent(300)
    cmds = [s[1] for s in sends if s[0] == fb.CANID_CMD]
    self.assertEqual(cmds[0][1], fb.CMD_SUBSCRIBE)
    self.assertIn(hl.TARGET, [int.from_bytes(cmds[0][6 + 4 * i:8 + 4 * i], 'little') for i in range(cmds[0][5])])
    self.assertEqual([c[1] for c in cmds[1:6]], [fb.CMD_CHANNEL_CONFIGURE] * 4 + [fb.CMD_INJECTOR_ENABLE])
    payloads = [s for s in sends if s[0] in range(0x700, 0x704)]
    self.assertGreater(len(payloads), 2 * 250)  # two per control frame once set up
    self.assertEqual({hl.tilt(d) for _, d, _ in payloads}, {0x7A9 + hl.LEVELS[0]})
    self.assertTrue(all(hl.checksum_ok(d) for _, d, _ in payloads))

  def test_headlight_lowering_levels(self):
    """the highest level is allowed by the panda too (see _step)"""
    for level, offset in ((1, 50), (2, 75), (4, 125)):
      with self.subTest(level=level):
        self.setUp()
        self._lowering(level=level)
        payloads = [s for s in self._sent(300) if s[0] in range(0x700, 0x704)]
        self.assertGreater(len(payloads), 2 * 250)
        self.assertEqual({hl.tilt(d) for _, d, _ in payloads}, {0x7A9 + offset})

  def test_headlight_lowering_stops_without_vcu1_frames(self):
    self._lowering()
    self._sent(100)
    self.tilt59 = None
    self._step()
    self.assertFalse([s for s in self._sent(5) if s[0] in range(0x700, 0x704)])

  def test_no_box_traffic_without_box(self):
    CI = interfaces[CAR.VOLVO_XC40_RECHARGE](get_params(CAR.VOLVO_XC40_RECHARGE, box=False))
    CI.update([(1, [])])
    _, sends = CI.apply(structs.CarControl().as_reader(), 0)
    self.assertFalse([s for s in sends if s[2] == 1])
    self.assertEqual(CI.CS.flexray_recording.state, 'off')


class TestVolvoDriverTorque(unittest.TestCase):
  def test_positive_is_left(self):
    """like openpilot expects: it starts a lane change on a push toward the blinker's side"""
    for raw in (9, -9):  # the car's signal is positive to the left too
      CI = interfaces[CAR.VOLVO_XC40_RECHARGE](get_params(CAR.VOLVO_XC40_RECHARGE, box=False))
      for i in range(2):  # the parser only follows a message from the first read on
        CS = CI.update([(1 + i * 10_000_000, [MID.make_can_msg('DRIVER_INPUT', 2, {'STEERING_DRIVER_INPUT': raw})])])
      self.assertEqual(CS.steeringTorque, raw)
      self.assertTrue(CS.steeringPressed)


class TestVolvoFlexRayBoxDetection(unittest.TestCase):
  def _get_car(self, car, box):
    self.obd_calls = []

    def can_recv(wait_for_one=False):
      on_obd = bool(self.obd_calls) and self.obd_calls[-1]
      heartbeat = [CanData(fb.CANID_HEARTBEAT, fb.build_heartbeat(), 1)]
      return [[CanData(1, b'\x00', 0)] + (heartbeat if box and on_obd else [])]

    with mock.patch.dict('os.environ', {'FINGERPRINT': car, 'SKIP_FW_QUERY': '1'}):
      return car_helpers.get_car(can_recv, lambda msgs: None, self.obd_calls.append, False, False).CP

  @parameterized("car, param", SAFETY_PARAMS.items())
  def test_box(self, car, param):
    self.assertTrue(self._get_car(car, True).flags & VolvoFlags.FLEXRAY_BOX)
    self.assertFalse(self.obd_calls[-1])  # the OBD pins are left the way the rest of openpilot expects

  def test_no_box(self):
    self.assertEqual(self._get_car(CAR.VOLVO_XC40_RECHARGE, False).flags, 0)
    self.assertFalse(self.obd_calls[-1])

  def test_other_brands_not_probed(self):
    self._get_car('TOYOTA_COROLLA_TSS2', True)
    self.assertNotIn(True, self.obd_calls)
