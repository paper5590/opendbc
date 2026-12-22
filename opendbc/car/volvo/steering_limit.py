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
  |torque|, so hand jitter doesn't ripple. As soon as the driver lets go (|torque| below EXIT), openpilot aims at
  its plan and the strength climbs steadily to full: no wait, no jump, only a pause while the driver still pushes
  (|torque| at CLIMB_PAUSE or more; otherwise it grows against the hand, then collapses = a tap). This doesn't depend on what the plan wants:
  it opposes the driver's push both mid lane change and when straightening the car in the new lane.
  """

  def __init__(self, P=CarControllerParams):
    self.P = P
    self.limit = 0.0
    self.override = False
    self.climbing = False  # after an override, until back at full strength
    self.drv_filt = 0.0

  def update(self, lat_active: bool, driver_torque: float) -> float:
    P = self.P
    if not lat_active:
      self.limit = 0.0
      self.override = False
      self.climbing = False
      self.drv_filt = 0.0
      return self.limit

    drv = abs(driver_torque)
    self.drv_filt += P.LCA_OVERRIDE_LP_ALPHA * (drv - self.drv_filt)
    if drv > P.LCA_OVERRIDE_ENTER:
      self.override = True
    elif drv < P.LCA_OVERRIDE_EXIT:
      self.override = False

    if self.override:
      self.climbing = True
    elif self.limit >= P.LCA_LIMIT_MAX:
      self.climbing = False

    if self.override:
      fade = P.LCA_OVERRIDE_FADE_SLOPE * max(0.0, self.drv_filt - P.LCA_OVERRIDE_ENTER)
      target = max(P.LCA_LIMIT_OVERRIDE_MIN, P.LCA_LIMIT_OVERRIDE - fade)
    else:
      target = P.LCA_LIMIT_MAX
    if self.limit > target:
      self.limit = max(float(target), self.limit - P.LCA_LIMIT_DOWN_RATE * DT_CTRL)
    elif self.override or not (self.climbing and drv >= P.LCA_CLIMB_PAUSE):
      self.limit = min(float(target), self.limit + P.LCA_LIMIT_UP_RATE * DT_CTRL)
    return self.limit

  def aim(self, plan_angle: float, wheel_angle: float) -> float:
    """The angle to send: the plan, or while the driver steers a slight lean from the wheel toward it. The lean
    fades with the limit: even at limit 0 the EPS pulls toward a target away from the wheel."""
    if not self.override:
      return plan_angle
    lean = self.P.LCA_OVERRIDE_LEAN_DEG * min(1.0, self.limit / self.P.LCA_LIMIT_OVERRIDE)
    return float(np.clip(plan_angle, wheel_angle - lean, wheel_angle + lean))
