import unittest

import numpy as np

from opendbc.car.volvo.steering_limit import SteeringLimit
from opendbc.car.volvo.values import CarControllerParams as P

# long enough to reach full strength after engaging, whatever the rebuild rate
V = 22.0  # m/s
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
    out = run(self.sl, 9, 25)  # driver steers left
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
      self.assertEqual(run(left, t, 300), run(right, -t, 300))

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

  def test_resisting_the_return_eases_off(self):
    # pushing against the return just below ENTER: the strength fades back to light instead of waiting for a collapse
    run(self.sl, 7, 50)
    self.sl.aim(3.0, 0.0, V)
    run(self.sl, 0, 50)
    self.sl.aim(3.0, 0.0, V)                 # the plan is to the left, negative torque pushes right
    out = run(self.sl, -3.8, 60)
    self.assertLess(out[-1], out[0] - 30)
    self.assertGreaterEqual(out[-1], P.LCA_LIMIT_OVERRIDE)
    self.assertTrue(all(a - b <= P.LCA_RETURN_EASE_RATE * 0.01 + 1e-6 for a, b in zip(out[:-1], out[1:], strict=True)))

  def test_helping_the_return_does_not_ease_off(self):
    run(self.sl, 7, 50)
    self.sl.aim(3.0, 0.0, V)
    reached = run(self.sl, 0, 50)[-1]
    self.sl.aim(3.0, 0.0, V)
    self.assertGreaterEqual(min(run(self.sl, 3.8, 60)), reached)

  def test_steady_hand_on_the_line_stays_strong(self):
    # the wheel is where openpilot wants it: a hand pushing 3 resists nothing, the strength must not fade
    run(self.sl, 7, 50)
    run(self.sl, 0, 50)
    self.sl.aim(0.2, 0.0, V)
    reached = self.sl.limit
    self.assertGreaterEqual(min(run(self.sl, 3, 300)), reached)

  def test_brief_relax_barely_adds_strength(self):
    before = run(self.sl, 7, 50)[-1]
    self.assertLess(run(self.sl, 1, 9)[-1] - before, 25)

  def test_engaging_ramps(self):
    out = run(SteeringLimit(), 0, 20)
    self.assertAlmostEqual(20 * P.LCA_LIMIT_UP_RATE * 0.01, out[-1], delta=1)

  def test_aims_at_plan_when_openpilot_steers(self):
    self.assertEqual(3.0, self.sl.aim(3.0, 0.0, V))

  def _release(self, plan=3.0, wheel=0.0):
    for _ in range(50):
      self.sl.update(True, P.LCA_OVERRIDE_ENTER + 1)
      last = self.sl.aim(plan, wheel, V)
    return last

  def _return(self, frames, torque=0.0, plan=3.0, wheel=0.0):
    out = []
    for _ in range(frames):
      self.sl.update(True, torque)
      out.append(self.sl.aim(plan, wheel, V))
    return out

  def test_target_returns_gradually(self):
    for side in (1, -1):
      self.setUp()
      last = self._release(plan=3.0 * side)
      out = [last] + self._return(200, plan=3.0 * side)
      steps = [side * (y - x) for x, y in zip(out[:-1], out[1:], strict=True)]
      self.assertTrue(all(d >= 0 for d in steps))
      self.assertLess(max(steps[:20]), 0.05)            # sets off gently, no jump
      self.assertEqual(3.0 * side, out[-1])             # and gets there

  def test_resisting_stops_the_target(self):
    self._release()
    self._return(20)
    held = self._return(60, torque=-3.5)
    self.assertLess(held[-1] - held[30], 0.01)

  def test_target_never_holds_the_wheel_back(self):
    # the wheel gets closer to the plan than the target: the target goes along
    self._release()
    self._return(5)
    self.assertGreaterEqual(self._return(1, wheel=2.0)[0], 2.0)

  def test_no_jump_when_driver_takes_over_again(self):
    self._release()
    before = self._return(20) + self._return(40, torque=-3.9)
    self.sl.update(True, -5)
    self.assertLess(abs(self.sl.aim(3.0, 0.0, V) - before[-1]), 0.25)

  def test_leans_slightly_toward_plan_while_driver_steers(self):
    run(self.sl, P.LCA_OVERRIDE_ENTER + 1, 100)
    lean = self.sl.aim(13.0, 10.0, V) - 10.0
    self.assertGreater(lean, 0.5)
    self.assertLessEqual(lean, P.LCA_OVERRIDE_LEAN_DEG)
    self.assertAlmostEqual(-lean, self.sl.aim(7.0, 10.0, V) - 10.0)       # same both ways
    self.assertAlmostEqual(10.1, self.sl.aim(10.1, 10.0, V))              # never past the plan
    run(self.sl, 15, 200)                                             # firm push: out of the way
    self.assertLess(self.sl.aim(13.0, 10.0, V) - 10.0, 0.5 * lean)

  def _limits_after_release(self, torque, frames=50):
    """strength while the hand still pushes right with `torque`, right after an override, the plan 3 deg to the left"""
    sl = SteeringLimit()
    run(sl, 0, ENGAGE_FRAMES)
    for t, n in ((6, 100), (0, 1), (torque, frames)):
      out = []
      for _ in range(n):
        out.append(sl.update(True, -t))
        sl.aim(3.0, 0.0, V)
    return out

  def test_strength_follows_the_hand_after_an_override(self):
    off, light, more = (self._limits_after_release(t, 150)[-1] for t in (0, 1, 2))
    self.assertGreater(off, 300)                          # hand off: takes over like before
    self.assertLess(light, 0.7 * off)                     # resting against it: climbs slower
    self.assertGreater(light, more)
    self.assertLess(more, P.LCA_LIMIT_OVERRIDE + 15)      # still pushing: stays light

  def test_same_light_pull_just_below_and_above_the_threshold(self):
    for push in (4.5, 12):  # also after a firm push, that let the strength fade to the minimum
      sl = SteeringLimit()
      run(sl, 0, ENGAGE_FRAMES)
      for t, n in ((push, 100), (1, 3), (3, 100)):
        for _ in range(n):
          sl.update(True, -t)
          sl.aim(3.0, 0.0, V)
      self.assertFalse(sl.override)
      self.assertAlmostEqual(P.LCA_LIMIT_OVERRIDE, sl.limit, delta=1)

  def test_keeps_the_light_pull_while_the_driver_steers_back_to_the_plan(self):
    def settled(torque, plan):
      sl = SteeringLimit()
      run(sl, 0, ENGAGE_FRAMES)
      for _ in range(150):
        sl.update(True, torque)
        sl.aim(plan, 0.0, V)
      return sl.limit
    for side in (1, -1):  # positive torque and angles are to the left
      self.assertAlmostEqual(P.LCA_LIMIT_OVERRIDE, settled(9 * side, 3.0 * side), delta=1)     # toward it
      self.assertAlmostEqual(P.LCA_LIMIT_OVERRIDE_MIN, settled(-9 * side, 3.0 * side), delta=1)  # away: out of the way
      self.assertAlmostEqual(P.LCA_LIMIT_OVERRIDE_MIN, settled(9 * side, 0.2 * side), delta=1) # nearly there

  def test_no_tap_when_the_hand_eases_off_for_a_moment(self):
    sl = SteeringLimit()
    run(sl, 0, ENGAGE_FRAMES)
    run(sl, 6, 100)
    out = []
    for _ in range(5):
      for t, n in ((1, 40), (3, 30), (5, 30)):
        for _ in range(n):
          out.append(sl.update(True, -t))
          sl.aim(3.0, 0.0, V)
    self.assertLess(max(out), 80)
    self.assertLess(max(x - y for x, y in zip(out[:-15], out[15:], strict=True)), 50)

  # In a curve the car's own self-centering pushes the wheel straight, so the light pull alone let it spring back
  def _curve(self, torque, wheel, plan, frames=200, v=27.5, sl=None):
    """strength per frame, driving in a curve long enough to know it is one"""
    if sl is None:
      sl = SteeringLimit()
      for _ in range(1000):
        sl.update(True, 0)
        sl.aim(wheel, wheel, v)
    out = []
    for _ in range(frames):
      out.append(sl.update(True, torque))
      sl.aim(plan, wheel, v)
    return out

  def test_curve_keeps_the_strength_to_hold_the_wheel(self):
    for side in (1, -1):
      helping = self._curve(8 * side, 7 * side, 9 * side)
      nudged_out = self._curve(-5 * side, 7 * side, 9 * side)
      self.assertGreater(min(helping), 100)     # logs of 2026-12-28: 60-120 just held the wheel in a curve like this
      self.assertGreater(min(nudged_out), 100)
      self.assertLess(helping[-1], 0.5 * P.LCA_LIMIT_MAX)  # but nowhere near full: the driver steers

  def test_curve_firm_push_out_still_gets_it_out_of_the_way(self):
    for side in (1, -1):
      self.assertAlmostEqual(P.LCA_LIMIT_OVERRIDE_MIN, self._curve(-12 * side, 7 * side, 9 * side)[-1], delta=1)

  def test_curve_never_adds_force_against_steering_in_tighter(self):
    # the plan is outside of the wheel: holding would push the driver out, on top of the self-centering
    for side in (1, -1):
      self.assertAlmostEqual(P.LCA_LIMIT_OVERRIDE_MIN, self._curve(9 * side, 9 * side, 6 * side)[-1], delta=1)

  def test_curve_is_the_same_left_and_right(self):
    for torque in (-12, -7, -5, -3, 3, 5, 8, 12):
      self.assertEqual(self._curve(torque, 7, 9), self._curve(-torque, -7, -9))

  def test_curve_known_when_engaging_in_it(self):
    # 37 km/h, the wheel held at 50 deg before engaging
    sl = SteeringLimit()
    for _ in range(600):
      sl.update(False, 8)
      sl.aim(50, 50, 10.3)
    self.assertGreater(self._curve(8, 50, 53, v=10.3, sl=sl)[-1], 100)

  def test_straight_lane_change_has_no_curve_hold(self):
    # ~3 deg out and back at 120 km/h, the plan first back to the old lane, then on to the new one
    for side in (1, -1):
      sl = SteeringLimit()
      run(sl, 0, ENGAGE_FRAMES)
      for i in range(400):
        wheel = side * 3.0 * np.sin(np.pi * i / 200) if i < 400 else 0.0
        sl.update(True, 5 * side if i < 200 else -5 * side)
        sl.aim(-2.0 * side if i < 100 else wheel + side, wheel, 33.3)
        self.assertEqual(0.0, sl.hold, i)

  # Engaging with a hand already on the wheel: "take over from here". On 2026-12-30 a push along with openpilot, 0.3 s after
  # engaging in a bend, kept it at the light pull
  def _engage(self, torque, frames, plan=-12.0, wheel=-9.0, v=17.8):
    sl = SteeringLimit()
    sl.update(False, 1)
    sl.aim(wheel, wheel, v)
    out = []
    for i in range(frames):
      out.append(sl.update(True, torque if i > 25 else 0))
      aim = sl.aim(plan, wheel, v)
    return sl, out, aim

  def test_pushing_along_while_engaging_does_not_weaken_it(self):
    for side in (1, -1):
      sl, out, aim = self._engage(8 * side, 200, plan=12.0 * side, wheel=9.0 * side)
      self.assertTrue(all(b >= a for a, b in zip(out[:-1], out[1:], strict=True)))
      self.assertAlmostEqual(P.LCA_ENGAGE_LIMIT, out[-1], delta=1)  # not full either: the driver is still steering
      self.assertEqual(12.0 * side, aim)                            # and it aims at the plan, not just off the wheel

  def test_pushing_against_it_right_after_engaging_takes_over(self):
    for side in (1, -1):
      sl, out, _ = self._engage(-8 * side, 100, plan=12.0 * side, wheel=9.0 * side)
      self.assertTrue(sl.override)
      self.assertLessEqual(out[-1], P.LCA_LIMIT_OVERRIDE)
      # taken over once: pushing along again is a normal override, like the second half of a lane change
      run(sl, 8 * side, 50)
      self.assertLess(sl.limit, P.LCA_ENGAGE_LIMIT / 2)

  def test_engage_assist_ends_after_the_hand_relaxes(self):
    sl, _, _ = self._engage(8, 150, plan=12.0, wheel=9.0)
    for _ in range(int(P.LCA_ENGAGE_TIME * 100)):
      sl.update(True, 0)
      sl.aim(12.0, 9.0, 17.8)
    for _ in range(50):
      sl.update(True, 8)
      sl.aim(12.0, 9.0, 17.8)
    self.assertTrue(sl.override)  # a normal push again

  def _after_push(self, raw_gap, frames=30, torque=0.0, v=17.8):
    """degrees the target leads the wheel, a while after letting go, with the plan raw_gap away from it"""
    sl = SteeringLimit()
    run(sl, 0, ENGAGE_FRAMES)
    for t, n in ((6, 50), (torque, frames)):
      for _ in range(n):
        sl.update(True, t)
        target = sl.aim(raw_gap, 0.0, v)
    return target

  def test_return_speeds_up_when_the_plan_runs_away(self):
    for side in (1, -1):
      self.assertGreater(side * self._after_push(8.0 * side), 2.9)   # an S-bend: all of the 3 deg at once
      self.assertLess(side * self._after_push(3.0 * side), 2.0)      # near the plan: gently, as before

  def test_return_stays_gentle_at_highway_speed(self):
    # the plan jumps sideways when a lane change crosses the line, that isn't a bend (2026-12-28 drives, ~120 km/h)
    self.assertLess(self._after_push(8.0, v=27.0), 1.5)

  def test_return_does_not_speed_up_against_a_hand(self):
    self.assertLess(self._after_push(-8.0, torque=3.5), 0.0)
    self.assertGreater(self._after_push(-8.0, torque=3.5), -P.LCA_OVERRIDE_LEAN_DEG - 0.1)


if __name__ == "__main__":
  unittest.main()
