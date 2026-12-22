import unittest

from opendbc.car.volvo.steering_limit import SteeringLimit
from opendbc.car.volvo.values import CarControllerParams as P

# long enough to reach full strength after engaging, whatever the rebuild rate
ENGAGE_FRAMES = int(P.LCA_LIMIT_MAX / P.LCA_LIMIT_UP_RATE * 100) + 20


def run(sl: SteeringLimit, torque: float, frames: int, lat_active: bool = True) -> list[float]:
  return [sl.update(lat_active, torque) for _ in range(frames)]


class TestSteeringLimit(unittest.TestCase):
  def setUp(self):
    self.sl = SteeringLimit()
    run(self.sl, 0, ENGAGE_FRAMES)  # engaged, openpilot steering alone

  def test_inactive_is_zero(self):
    self.assertEqual(0.0, run(SteeringLimit(), 0, 10, lat_active=False)[-1])
    self.assertEqual(0.0, run(self.sl, 0, 1, lat_active=False)[-1])

  def test_full_when_openpilot_steers_alone(self):
    self.assertEqual(P.LCA_LIMIT_MAX, self.sl.limit)
    # resting hands up to the entry threshold don't lower it
    self.assertTrue(all(x == P.LCA_LIMIT_MAX for x in run(self.sl, P.LCA_OVERRIDE_ENTER, 300)))

  def test_driver_takes_over_fast(self):
    out = run(self.sl, -9, 25)  # driver steers left
    self.assertLessEqual(out[-1], P.LCA_LIMIT_OVERRIDE)

  def test_gentle_push_keeps_light_pull_firm_push_fades(self):
    gentle = run(self.sl, -(P.LCA_OVERRIDE_ENTER + 1), 300)[-1]
    self.assertAlmostEqual(P.LCA_LIMIT_OVERRIDE - P.LCA_OVERRIDE_FADE_SLOPE, gentle, delta=1)
    sl = SteeringLimit()
    run(sl, 0, ENGAGE_FRAMES)
    out = run(sl, -15, 300)
    self.assertEqual(P.LCA_LIMIT_OVERRIDE_MIN, out[-1])  # nearly out of the way
    self.assertGreaterEqual(min(out), P.LCA_LIMIT_OVERRIDE_MIN)  # but never 0 while active: the wheel got heavy
    sl = SteeringLimit()
    run(sl, 0, ENGAGE_FRAMES)
    settled = [run(sl, -t, 200)[-1] for t in (6, 8, 10, 12, 15)]
    self.assertTrue(all(b <= a for a, b in zip(settled[:-1], settled[1:], strict=True)), settled)  # never stiffer

  def test_left_and_right_are_the_same(self):
    for t in (6, 9, 15):
      left, right = SteeringLimit(), SteeringLimit()
      run(left, 0, ENGAGE_FRAMES)
      run(right, 0, ENGAGE_FRAMES)
      self.assertEqual(run(left, -t, 300), run(right, t, 300))

  def test_light_steering_keeps_override(self):
    # torque between EXIT and ENTER after an override: the driver is still steering, stay light
    out = run(self.sl, -9, 50) + run(self.sl, -P.LCA_OVERRIDE_EXIT, 300)
    self.assertTrue(all(x <= P.LCA_LIMIT_OVERRIDE for x in out[30:]))

  def test_release_climbs_steadily_at_once(self):
    start = run(self.sl, 7, 100)[-1]
    out = run(self.sl, 0, 400)
    self.assertFalse(self.sl.override)
    # from the first frame, one steady rate: no wait, no jump
    self.assertAlmostEqual(start + 0.1 * P.LCA_LIMIT_UP_RATE, out[9], delta=1)
    self.assertAlmostEqual(start + P.LCA_LIMIT_UP_RATE, out[99], delta=1)
    steps = [y - x for x, y in zip(out[:-1], out[1:], strict=True)]
    self.assertTrue(all(0 <= d <= P.LCA_LIMIT_UP_RATE * 0.01 + 1e-6 for d in steps))
    self.assertEqual(P.LCA_LIMIT_MAX, out[-1])

  def test_twitch_after_release_keeps_climbing(self):
    # torque 2-4 after letting go isn't a new push: the strength must not fall back
    run(self.sl, 7, 50)
    out = run(self.sl, 0, 30) + run(self.sl, 3, 10) + run(self.sl, 0, 30)
    self.assertTrue(all(b >= a for a, b in zip(out[:-1], out[1:], strict=True)))

  def test_climb_pauses_while_driver_still_pushes(self):
    run(self.sl, 7, 50)
    reached = run(self.sl, 0, 20)[-1]
    self.assertTrue(all(x == reached for x in run(self.sl, P.LCA_CLIMB_PAUSE, 100)))   # doesn't grow against the hand
    self.assertGreater(run(self.sl, 0, 1)[-1], reached)                                # relaxed: climbs on at once
    run(self.sl, 0, ENGAGE_FRAMES)
    self.assertEqual(P.LCA_LIMIT_MAX, run(self.sl, P.LCA_CLIMB_PAUSE, 100)[-1])          # full again: same as normal driving

  def test_brief_relax_barely_adds_strength(self):
    before = run(self.sl, 7, 50)[-1]
    self.assertLess(run(self.sl, 1, 9)[-1] - before, 25)

  def test_engaging_ramps(self):
    out = run(SteeringLimit(), 0, 20)
    self.assertAlmostEqual(20 * P.LCA_LIMIT_UP_RATE * 0.01, out[-1], delta=1)

  def test_aims_at_plan_when_openpilot_steers(self):
    self.assertEqual(3.0, self.sl.aim(3.0, 0.0))
    run(self.sl, 7, 50)
    run(self.sl, 0, 1)                       # let go: the real plan at once
    self.assertEqual(3.0, self.sl.aim(3.0, 0.0))

  def test_leans_slightly_toward_plan_while_driver_steers(self):
    run(self.sl, P.LCA_OVERRIDE_ENTER + 1, 100)
    lean = self.sl.aim(13.0, 10.0) - 10.0
    self.assertGreater(lean, 0.5)
    self.assertLessEqual(lean, P.LCA_OVERRIDE_LEAN_DEG)
    self.assertAlmostEqual(-lean, self.sl.aim(7.0, 10.0) - 10.0)       # same both ways
    self.assertAlmostEqual(10.1, self.sl.aim(10.1, 10.0))              # never past the plan
    run(self.sl, 15, 200)                                             # firm push: out of the way
    self.assertLess(self.sl.aim(13.0, 10.0) - 10.0, 0.5 * lean)


if __name__ == "__main__":
  unittest.main()
