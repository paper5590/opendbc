import numpy as np

from opendbc.car.volvo.values import CarControllerParams

DT_CTRL = 0.01  # 100 Hz


class SteeringLimit:
  """The LCA steering torque limit, sent with the same value on both arms (LOOSELY = +limit, INV = -limit), and
  the angle to aim at.

  Full strength while openpilot steers alone. When the driver steers (|torque| above ENTER) it drops fast to a
  light limit that fades the harder they push, and openpilot only leans slightly from the wheel toward its plan:
  a gentle push still feels openpilot's line, a firm one gets it nearly out of the way (never to 0).
  The fade follows a filtered
  |torque|, so hand jitter doesn't ripple.

  As soon as the driver lets go (|torque| below EXIT), the return starts: the target moves from the wheel to the plan,
  setting off gently, and the strength climbs steadily to full. A driver who still pushes against it slows the target
  down, and the strength follows the hand: the climb slows, and from RETURN_EASE_FROM on it settles at the light pull that
  the override has too, so there is little left to collapse at ENTER (= a tap). A driver who steers towards the plan only pauses the climb.

  Right after engaging, a push along with openpilot helps it instead of weakening it.

  In a curve the light pull is raised to what holds the wheel against the car's self-centering, unless the driver pushes
  firmly out of the curve or steers in tighter than the plan. The same to both sides, and nothing on a straight road.
  """

  def __init__(self, P=CarControllerParams):
    self.P = P
    self.limit = 0.0
    self.override = False
    self.climbing = False  # after an override, until back at full strength
    self.drv_filt = 0.0
    self.returning = False  # the target is on its way back to the plan
    self.target = 0.0       # deg
    self.rate = 0.0         # deg/s of the target
    self.side = 0.0         # where the plan is from the wheel, > 0 left
    self.resisting = False  # the driver pushes away from the plan
    self.assist = 0.0       # s left in which a push along with openpilot isn't an override: just engaged
    self.road = 0.0         # deg, slow average of the wheel: the curve of the road without lane changes
    self.hold = 0.0         # strength that holds the wheel in this curve, 0 = not in a curve

  def _update_hold(self, wheel_angle: float, v_ego: float) -> None:
    P = self.P
    self.road += DT_CTRL / P.LCA_CURVE_LP_TAU * (wheel_angle - self.road)
    self.hold = 0.0
    if self.road * wheel_angle <= 0:
      return
    lat_accel = P.LCA_CURVE_DEG_TO_ACCEL * v_ego**2 * min(abs(self.road), abs(wheel_angle))
    if lat_accel <= P.LCA_CURVE_LAT_ACCEL[0]:
      return
    # only while the plan is at least as far into the curve as the wheel, fading out over the lean past it
    inward = self.side if wheel_angle > 0 else -self.side
    share = float(np.interp(inward, [-P.LCA_OVERRIDE_LEAN_DEG, 0.0], [0.0, 1.0]))
    self.hold = share * float(np.interp(lat_accel, P.LCA_CURVE_LAT_ACCEL, P.LCA_CURVE_HOLD))

  def update(self, lat_active: bool, driver_torque: float) -> float:
    P = self.P
    if not lat_active:
      self.limit = 0.0
      self.override = False
      self.climbing = False
      self.drv_filt = 0.0
      self.returning = False
      self.resisting = False
      self.assist = P.LCA_ENGAGE_TIME
      return self.limit

    drv = abs(driver_torque)
    # positive torque and angles are to the left. With the wheel on the plan there is nothing to resist
    self.resisting = driver_torque * self.side < 0 and abs(self.side) > P.LCA_RETURN_DONE
    self.drv_filt += P.LCA_OVERRIDE_LP_ALPHA * (drv - self.drv_filt)
    if drv > P.LCA_OVERRIDE_ENTER and self.resisting:
      self.assist = 0.0
    elif drv < P.LCA_OVERRIDE_EXIT:
      self.assist = max(0.0, self.assist - DT_CTRL)
    helping = self.assist > 0 and drv > P.LCA_OVERRIDE_ENTER

    if drv > P.LCA_OVERRIDE_ENTER and not helping:
      self.override = True
    elif drv < P.LCA_OVERRIDE_EXIT:
      self.override = False

    if self.override:
      self.climbing = True
      self.returning = True
    elif self.limit >= P.LCA_LIMIT_MAX:
      self.climbing = False

    hold = self.hold
    if driver_torque * self.road < 0:  # pushing out of the curve
      hold *= float(np.interp(self.drv_filt, P.LCA_CURVE_PUSH_OUT, [1.0, 0.0]))

    if self.override:
      fade = P.LCA_OVERRIDE_FADE_SLOPE * max(0.0, self.drv_filt - P.LCA_OVERRIDE_ENTER)
      target = max(P.LCA_LIMIT_OVERRIDE_MIN, P.LCA_LIMIT_OVERRIDE - fade)
      if driver_torque * self.side > 0:
        # the driver steers back to the plan themselves: keep the light pull, blending out as the wheel gets there
        target = float(np.interp(abs(self.side), [P.LCA_RETURN_DONE, P.LCA_OVERRIDE_HELP_DEG], [target, P.LCA_LIMIT_OVERRIDE]))
      target = max(target, hold)
    elif helping:
      target = max(self.limit, P.LCA_ENGAGE_LIMIT)
    else:
      target = P.LCA_LIMIT_MAX
    if self.limit > target:
      self.limit = max(float(target), self.limit - P.LCA_LIMIT_DOWN_RATE * DT_CTRL)
    elif self.climbing and not self.override and self.resisting:
      # follow the hand: at once when it pushes harder, filtered when it eases off
      push = max(drv, self.drv_filt)
      if push > P.LCA_RETURN_EASE_FROM:
        ease = P.LCA_RETURN_EASE_RATE * np.interp(push, [P.LCA_RETURN_EASE_FROM, P.LCA_RETURN_EASE_FULL], [0.0, 1.0])
        light = max(float(P.LCA_LIMIT_OVERRIDE), hold)
        if self.limit > light:
          self.limit = max(light, self.limit - float(ease) * DT_CTRL)
        else:  # after a firm push: back to the light pull, the same as just above ENTER
          self.limit = min(light, self.limit + P.LCA_LIMIT_UP_RATE * DT_CTRL)
      else:
        climb = P.LCA_LIMIT_UP_RATE * np.interp(push, [P.LCA_RETURN_CLIMB_FREE, P.LCA_RETURN_EASE_FROM], [1.0, 0.0])
        self.limit = min(float(target), self.limit + float(climb) * DT_CTRL)
    elif self.override or not (self.climbing and drv >= P.LCA_CLIMB_PAUSE):
      self.limit = min(float(target), self.limit + P.LCA_LIMIT_UP_RATE * DT_CTRL)
    return self.limit

  def aim(self, plan_angle: float, wheel_angle: float, v_ego: float) -> float:
    """The angle to send: the plan, or while the driver steers a slight lean from the wheel toward it. The lean
    fades with the limit: even at limit 0 the EPS pulls toward a target away from the wheel. After that the target
    returns to the plan gradually."""
    P = self.P
    behind = abs(plan_angle - wheel_angle)
    # bounds how hard the EPS pulls toward a plan far from the wheel
    plan_angle = float(np.clip(plan_angle, wheel_angle - P.MAX_ERR_DEG, wheel_angle + P.MAX_ERR_DEG))
    self.side = plan_angle - wheel_angle
    self._update_hold(wheel_angle, v_ego)
    if self.override:
      lean = P.LCA_OVERRIDE_LEAN_DEG * min(1.0, self.limit / P.LCA_OVERRIDE_LEAN_FULL)
      self.target = float(np.clip(plan_angle, wheel_angle - lean, wheel_angle + lean))
      self.rate = 0.0
      return self.target
    if not self.returning:
      return plan_angle

    # never behind the wheel: a driver or the car itself straightening the wheel isn't held back
    self.target = float(np.clip(self.target, min(plan_angle, wheel_angle), max(plan_angle, wheel_angle)))
    gap = plan_angle - self.target
    self.rate = min(self.rate + np.interp(v_ego, P.LCA_RETURN_SPEEDS, P.LCA_RETURN_ACCEL) * DT_CTRL,
                    max(np.interp(v_ego, P.LCA_RETURN_SPEEDS, P.LCA_RETURN_RATE), P.LCA_RETURN_GAIN * abs(gap)))
    catch_up = np.interp(behind, P.LCA_RETURN_BEHIND, [0.0, P.LCA_RETURN_CATCH_UP]) * np.interp(v_ego, P.LCA_RETURN_CATCH_UP_SPEEDS, [1.0, 0.0])
    step = max(self.rate, catch_up) * DT_CTRL
    if self.resisting:
      step *= np.interp(self.drv_filt, [P.LCA_RETURN_RESIST, P.LCA_CLIMB_PAUSE], [1.0, 0.0])
      # and closer to the wheel, down to the lean the override starts with. Already there halfway to ENTER, so crossing
      # it doesn't move the target
      reach = np.interp(self.drv_filt, [P.LCA_CLIMB_PAUSE, 0.5 * (P.LCA_CLIMB_PAUSE + P.LCA_OVERRIDE_ENTER)], [P.MAX_ERR_DEG, P.LCA_OVERRIDE_LEAN_DEG])
      self.target = float(np.clip(self.target, wheel_angle - reach, wheel_angle + reach))
      gap = plan_angle - self.target
    self.target += float(np.clip(gap, -step, step))
    if abs(plan_angle - self.target) < P.LCA_RETURN_DONE:
      self.returning = False
      self.rate = 0.0
    return self.target
