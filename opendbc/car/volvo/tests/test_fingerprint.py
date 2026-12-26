import unittest

from opendbc.car.can_definitions import CanData
from opendbc.car.car_helpers import can_fingerprint
from opendbc.car.volvo.fingerprints import FINGERPRINTS
from opendbc.car.volvo.values import CAR

# bus 0 of an XC40 with newer car software: it also sends these
NEW_MESSAGES = (1318, 1319, 1554, 1557, 1587, 2047)
XC40 = dict.fromkeys((304, 336, 394, 1336, 1426) + NEW_MESSAGES, 8)


def identify(buses: dict[int, dict[int, int]]) -> str | None:
  """buses: bus -> address -> length"""
  packet = [CanData(address, bytes(length), bus) for bus, messages in buses.items() for address, length in messages.items()]
  return can_fingerprint(lambda wait_for_one=False: [packet])[0]


class TestVolvoFingerprint(unittest.TestCase):
  def test_xc40_with_flexray_box(self):
    # the box takes the place of the CAN on bus 1, so only bus 0 is left to tell the car from
    self.assertEqual(identify({0: XC40}), CAR.VOLVO_XC40_RECHARGE)

  def test_bus_1_decides_without_the_box(self):
    # its front_1 CAN is laid out as on the Polestar 2, whose DBC it needs
    polestar = {a: length for a, length in FINGERPRINTS[CAR.POLESTAR_2][0].items() if a < 0x7df}
    self.assertEqual(identify({0: XC40, 1: polestar}), CAR.POLESTAR_2)


if __name__ == "__main__":
  unittest.main()
