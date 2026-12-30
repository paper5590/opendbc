import unittest

from opendbc.can import CANPacker
from opendbc.car import gen_empty_fingerprint, structs
from opendbc.car.car_helpers import interfaces
from opendbc.car.common.conversions import Conversions as CV
from opendbc.car.volvo.values import CAR
from opendbc.testing import parameterized

MID = CANPacker('volvo_mid_1')
CRUISE = 0x349

# stock frames from a 2024 Polestar 2
OFF = "06800280ffffffff"
NOT_SHOWN = "0400000000000000"  # cruise on, following a car
SET_SPEEDS = [("043c0052000000ba", 20), ("045f007600000118", 30), ("849500ab000001a4", 45), ("04a700bd000001d3", 50),
              # counts down to 0 and back up every 3 s, the set speed doesn't
              ("845f007600000028", 30), ("845f007600000000", 30),
              # 9th bit of the position
              ("05110127000002ea", 80), ("8523013900000319", 85)]


class TestVolvoSetSpeed(unittest.TestCase):
  def setUp(self):
    self._start(CAR.POLESTAR_2)

  def _start(self, car):
    self.CI = interfaces[car](interfaces[car].get_params(car, gen_empty_fingerprint(), [], False, False, False))
    self.frame = 0
    self._step(OFF)  # the parser starts reading a message after its first use

  def _step(self, dat=None, n=1) -> structs.CarState:
    for _ in range(n):
      msgs = [MID.make_can_msg('SPEED', 0, {'SPEED': 3000})]
      if dat is not None:
        msgs.append((CRUISE, bytes.fromhex(dat), 1))
      CS = self.CI.update([(1 + self.frame * 10_000_000, msgs)])
      self.frame += 1
    return CS

  def _assert_speed(self, CS, mph):
    self.assertAlmostEqual(CS.cruiseState.speed * CV.MS_TO_MPH, mph, delta=0.2)  # one step of the signal is 0.28 mph

  @parameterized("dat, mph", SET_SPEEDS)
  def test_set_speed(self, dat, mph):
    CS = self._step(dat)
    self.assertTrue(CS.cruiseState.enabled)
    self._assert_speed(CS, mph)

  def test_kept_until_cruise_off(self):
    self._step("845f007600000118")
    CS = self._step(NOT_SHOWN, n=500)
    self.assertTrue(CS.cruiseState.enabled)
    self._assert_speed(CS, 30)
    self._assert_speed(self._step("04a700bd000001d3"), 50)

    CS = self._step(OFF)
    self.assertFalse(CS.cruiseState.enabled)
    self.assertEqual(CS.cruiseState.speed, 0)
    # not the set speed from last time
    CS = self._step(NOT_SHOWN)
    self.assertTrue(CS.cruiseState.enabled)
    self.assertEqual(CS.cruiseState.speed, 0)

  def test_no_message(self):
    self.assertEqual(self._step(n=5).cruiseState.speed, 0)

  def test_not_on_cma(self):
    self._start(CAR.VOLVO_XC40_RECHARGE)
    self.assertEqual(self._step("845f007600000118").cruiseState.speed, 0)


if __name__ == "__main__":
  unittest.main()
