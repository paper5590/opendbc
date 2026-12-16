import unittest

from opendbc.car.volvo.steering_limit import SteeringLimit
from opendbc.car.volvo.values import CarControllerParams as P


def run(sl: SteeringLimit, torque: float, frames: int, lat_active: bool = True) -> list[float]:
  return [sl.update(lat_active, torque) for _ in range(frames)]


class TestSteeringLimit(unittest.TestCase):
  def setUp(self):
    self.sl = SteeringLimit()
    run(self.sl, 0, 400)  # engaged, openpilot steering alone

  def test_inactive_is_zero(self):
    self.assertEqual(0.0, run(SteeringLimit(), 0, 10, lat_active=False)[-1])
    self.assertEqual(0.0, run(self.sl, 0, 1, lat_active=False)[-1])

  def test_full_when_openpilot_steers_alone(self):
    self.assertEqual(P.LCA_LIMIT_MAX, self.sl.limit)
    # resting hands below the entry threshold don't lower it
    self.assertTrue(all(x == P.LCA_LIMIT_MAX for x in run(self.sl, P.LCA_OVERRIDE_ENTER, 300)))

  def test_driver_takes_over_fast_to_light_pull(self):
    out = run(self.sl, -9, 25)  # driver steers left
    self.assertEqual(P.LCA_LIMIT_OVERRIDE, out[-1])
    self.assertLessEqual(next(i for i, x in enumerate(out) if x == P.LCA_LIMIT_OVERRIDE), 25)
    # never below the light pull while the driver steers: openpilot keeps a gentle pull toward its path
    self.assertGreaterEqual(min(run(self.sl, -15, 200)), P.LCA_LIMIT_OVERRIDE)

  def test_relax_and_direction_change_within_hold_is_one_override(self):
    # lane change left, a short relax, then a push right: no rebuild in between (no tap)
    out = run(self.sl, -9, 100) + run(self.sl, 0, P.LCA_RELEASE_HOLD_FRAMES - 5) + run(self.sl, 7, 100)
    self.assertTrue(all(x == P.LCA_LIMIT_OVERRIDE for x in out[30:]))

  def test_light_steering_keeps_override(self):
    # torque between EXIT and ENTER after an override: the driver is still steering, keep the light pull
    out = run(self.sl, -9, 50) + run(self.sl, -P.LCA_OVERRIDE_EXIT, 300)
    self.assertTrue(all(x == P.LCA_LIMIT_OVERRIDE for x in out[30:]))

  def test_release_holds_then_rebuilds_slowly(self):
    run(self.sl, -9, 100)
    out = run(self.sl, 0, 600)
    hold = P.LCA_RELEASE_HOLD_FRAMES
    self.assertTrue(all(x == P.LCA_LIMIT_OVERRIDE for x in out[:hold - 1]))
    rebuild_frames = next(i for i, x in enumerate(out) if x == P.LCA_LIMIT_MAX) - hold
    expected = (P.LCA_LIMIT_MAX - P.LCA_LIMIT_OVERRIDE) / P.LCA_LIMIT_UP_RATE * 100
    self.assertAlmostEqual(expected, rebuild_frames, delta=3)
    self.assertTrue(all(b >= a for a, b in zip(out[:-1], out[1:], strict=True)))  # monotonic, no dips


if __name__ == "__main__":
  unittest.main()
