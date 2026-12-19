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
    self.assertEqual(0.0, run(sl, -15, 300)[-1])  # out of the way: no counter-torque left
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

  def test_release_catches_at_once_then_old_rate(self):
    run(self.sl, -9, 100)
    out = run(self.sl, 0, 400)
    # back to the floor within ~0.15 s of letting go
    self.assertGreaterEqual(out[15], P.LCA_LIMIT_RELEASE_FLOOR)
    # then the old envelope's rate to full
    full = next(i for i, x in enumerate(out) if x == P.LCA_LIMIT_MAX)
    expected = 15 + (P.LCA_LIMIT_MAX - P.LCA_LIMIT_RELEASE_FLOOR) / P.LCA_LIMIT_UP_RATE * 100
    self.assertAlmostEqual(expected, full, delta=10)
    self.assertTrue(all(b >= a for a, b in zip(out[:-1], out[1:], strict=True)))  # monotonic, no dips

  def test_engaging_ramps_without_the_catch(self):
    # the fast catch is only for a release after the driver steered, not for engaging
    out = run(SteeringLimit(), 0, 20)
    self.assertAlmostEqual(20 * P.LCA_LIMIT_UP_RATE * 0.01, out[-1], delta=1)


  def test_relax_while_plan_opposes_builds_up_gradually(self):
    # driver pushes right (torque +); the plan still wants left (gap +): mid lane change, no hard grab
    start = run(self.sl, 7, 50)[-1]
    out = [self.sl.update(True, 1, 5.0) for _ in range(100)]
    self.assertTrue(all(b >= a for a, b in zip(out[:-1], out[1:], strict=True)))     # only rises
    self.assertLess(out[29], 70)                                                       # 0.3 s: still light
    self.assertAlmostEqual(out[69], start + 0.7 * P.LCA_OPPOSE_RATE, delta=2)          # steady rate from where it was
    self.assertFalse(self.sl.aim_at_wheel)                                             # aims at openpilot's plan
    run(self.sl, 7, 30)                                                                # pushes again: gives way
    self.assertLessEqual(self.sl.limit, P.LCA_LIMIT_OVERRIDE)
    self.assertTrue(self.sl.aim_at_wheel)

  def test_relax_when_plan_agrees_catches_at_once(self):
    run(self.sl, 7, 50)
    out = [self.sl.update(True, 1, -0.5) for _ in range(20)]   # plan with the driver: a real release
    self.assertGreaterEqual(out[15], P.LCA_LIMIT_RELEASE_FLOOR)

  def test_hands_off_with_plan_opposing_reaches_full(self):
    run(self.sl, -7, 50)                                         # pushed left, plan wants right (gap -)
    out = [self.sl.update(True, 0, -5.0) for _ in range(800)]
    self.assertEqual(P.LCA_LIMIT_MAX, out[-1])                   # openpilot never stays limp
    self.assertFalse(self.sl.override)

  def test_plan_same_side_as_push_is_not_opposing(self):
    run(self.sl, -7, 50)                                         # pushed left, plan also left (gap +)
    self.sl.update(True, 1, 5.0)
    self.assertFalse(self.sl.override)

if __name__ == "__main__":
  unittest.main()
