import unittest

from opendbc.car.volvo.steering_limit import SteeringLimit
from opendbc.car.volvo.values import CarControllerParams as P


# long enough to reach full strength after engaging, whatever the rebuild rate
ENGAGE_FRAMES = int(P.LCA_LIMIT_MAX / P.LCA_LIMIT_UP_RATE * 100) + 20


class Hold1s(P):
  LCA_RELEASE_HOLD_FRAMES = 100


def run(sl: SteeringLimit, torque: float, frames: int, lat_active: bool = True, desired: float = 0.0, actual: float = 0.0) -> list[float]:
  return [sl.update(lat_active, torque, desired, actual) for _ in range(frames)]


class TestSteeringLimit(unittest.TestCase):
  def setUp(self):
    self.sl = SteeringLimit()
    run(self.sl, 0, ENGAGE_FRAMES)  # engaged, openpilot steering alone

  def test_inactive_is_zero(self):
    self.assertEqual(0.0, run(SteeringLimit(), 0, 10, lat_active=False)[-1])
    self.assertEqual(0.0, run(self.sl, 0, 1, lat_active=False)[-1])

  def test_full_when_openpilot_steers_alone(self):
    self.assertEqual(P.LCA_LIMIT_MAX, self.sl.limit)
    # resting hands below the entry threshold don't lower it
    self.assertTrue(all(x == P.LCA_LIMIT_MAX for x in run(self.sl, P.LCA_OVERRIDE_ENTER, 300)))

  def test_driver_takes_over_fast(self):
    out = run(self.sl, -9, 25)  # driver steers left
    self.assertLessEqual(out[-1], P.LCA_LIMIT_OVERRIDE)
    self.assertLessEqual(next(i for i, x in enumerate(out) if x <= P.LCA_LIMIT_OVERRIDE), 25)

  def test_gentle_push_keeps_light_pull_firm_push_fades(self):
    gentle = run(self.sl, -(P.LCA_OVERRIDE_ENTER + 1), 300)[-1]
    self.assertAlmostEqual(P.LCA_LIMIT_OVERRIDE - P.LCA_OVERRIDE_FADE_SLOPE, gentle, delta=1)
    sl = SteeringLimit()
    run(sl, 0, ENGAGE_FRAMES)
    self.assertEqual(0.0, run(sl, -15, 300)[-1])  # out of the way: no counter-torque left
    # pushing harder never makes it stiffer
    sl = SteeringLimit()
    run(sl, 0, ENGAGE_FRAMES)
    settled = [run(sl, -t, 200)[-1] for t in (6, 8, 10, 12, 15)]
    self.assertTrue(all(b <= a for a, b in zip(settled[:-1], settled[1:], strict=True)), settled)

  def test_left_and_right_are_the_same(self):
    for t in (6, 9, 15):
      left, right = SteeringLimit(), SteeringLimit()
      run(left, 0, ENGAGE_FRAMES)
      run(right, 0, ENGAGE_FRAMES)
      self.assertEqual(run(left, -t, 300), run(right, t, 300))

  def test_release_takes_over_after_short_hold(self):
    run(self.sl, -9, 100)
    hold = P.LCA_RELEASE_HOLD_FRAMES
    self.assertLessEqual(hold, 50)  # a short wait: a long one felt like a delay
    out = run(self.sl, 0, hold + 50)
    self.assertTrue(all(x <= P.LCA_LIMIT_OVERRIDE for x in out[:hold - 1]))
    self.assertGreater(out[-1], P.LCA_LIMIT_OVERRIDE)  # taking over right after the hold

  def test_relax_and_direction_change_within_hold_is_one_override(self):
    # with a hold: lane change left, a short relax, then a push right: no rebuild toward full (no tap)
    self.sl = SteeringLimit(Hold1s)
    run(self.sl, 0, ENGAGE_FRAMES)
    out = run(self.sl, -9, 100) + run(self.sl, 0, Hold1s.LCA_RELEASE_HOLD_FRAMES - 5) + run(self.sl, 7, 100)
    self.assertTrue(all(x <= P.LCA_LIMIT_OVERRIDE for x in out[30:]))

  def test_light_steering_keeps_override(self):
    # torque between EXIT and ENTER after an override: the driver is still steering, stay at the light pull
    out = run(self.sl, -9, 50) + run(self.sl, -P.LCA_OVERRIDE_EXIT, 300)
    self.assertTrue(all(x <= P.LCA_LIMIT_OVERRIDE for x in out[30:]))
    self.assertEqual(P.LCA_LIMIT_OVERRIDE, out[-1])

  def test_release_holds_then_rebuilds_slowly(self):
    self.sl = SteeringLimit(Hold1s)
    run(self.sl, 0, ENGAGE_FRAMES)
    run(self.sl, -9, 100)
    out = run(self.sl, 0, 600)
    hold = Hold1s.LCA_RELEASE_HOLD_FRAMES
    self.assertTrue(all(x <= P.LCA_LIMIT_OVERRIDE for x in out[:hold - 1]))
    rebuild_frames = next(i for i, x in enumerate(out) if x == P.LCA_LIMIT_MAX) - hold
    expected = (P.LCA_LIMIT_MAX - P.LCA_LIMIT_OVERRIDE) / P.LCA_LIMIT_UP_RATE * 100
    self.assertAlmostEqual(expected, rebuild_frames, delta=3)
    self.assertTrue(all(b >= a for a, b in zip(out[:-1], out[1:], strict=True)))  # monotonic, no dips

  # cooperation. Steering angle + = left; driver torque - = pushing left
  def test_push_against_openpilot_is_a_takeover(self):
    out = run(self.sl, -7, 50, desired=-2.0, actual=1.0)  # driver left, openpilot wants right (old lane)
    self.assertLessEqual(out[-1], P.LCA_LIMIT_OVERRIDE)

  def test_push_with_openpilot_keeps_it_strong(self):
    out = run(self.sl, -7, 50, desired=3.0, actual=1.0)  # driver left, openpilot wants further left
    self.assertEqual(P.LCA_LIMIT_MAX, min(out))

  def test_countersteer_into_the_new_lane_ends_the_takeover(self):
    # lane change right (openpilot still wants the old lane on the left), then the driver countersteers left
    # into the new lane while openpilot also wants left: openpilot rebuilds to help straighten
    run(self.sl, 7, 100, desired=2.0, actual=-2.0)
    out = run(self.sl, -6, 100, desired=3.0, actual=1.0)
    self.assertGreater(out[25], out[0])
    self.assertGreater(out[-1], P.LCA_LIMIT_OVERRIDE)

  def test_pushing_past_openpilots_target_is_against_it(self):
    # same push direction, but the wheel already went past openpilot's target: its correction opposes the push
    run(self.sl, -7, 50, desired=3.0, actual=1.0)
    out = run(self.sl, -7, 50, desired=1.0, actual=3.0)
    self.assertLessEqual(out[-1], P.LCA_LIMIT_OVERRIDE)

  def test_same_direction_jitter_keeps_the_takeover(self):
    # mid lane change right, openpilot's target briefly 1.2 deg ahead of the wheel (same side as the push):
    # the takeover continues, no rebuild (that was a tap)
    run(self.sl, 7, 100, desired=2.0, actual=-1.0)  # openpilot still wants the old lane (left)
    out = run(self.sl, 5, 50, desired=-2.2, actual=-1.0)  # its target briefly 1.2 deg right of the wheel
    self.assertTrue(all(x <= P.LCA_LIMIT_OVERRIDE for x in out))

  def test_small_disagreement_counts_as_against(self):
    # openpilot's target within COOP_DEG of the wheel: no preference, a push is a takeover as before
    out = run(self.sl, -7, 50, desired=1.5, actual=1.0)
    self.assertLessEqual(out[-1], P.LCA_LIMIT_OVERRIDE)

if __name__ == "__main__":
  unittest.main()
