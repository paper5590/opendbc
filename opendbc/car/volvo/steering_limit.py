from opendbc.car.volvo.values import CarControllerParams

DT_CTRL = 0.01  # 100 Hz


class SteeringLimit:
  """The LCA steering torque limit, sent with the same value on both arms (LOOSELY = +limit, INV = -limit).

  Full strength while openpilot steers alone. When the driver steers (|torque| above ENTER) it drops fast to a
  light limit that fades the harder they push: a gentle push still feels openpilot's line, a firm one gets it
  out of the way. The fade follows a filtered |torque|, so hand jitter doesn't ripple. As soon as the driver lets
  go (|torque| below EXIT), openpilot catches the car: quickly back to RELEASE_FLOOR, then UP_RATE to full.
  """

  def __init__(self, P=CarControllerParams):
    self.P = P
    self.limit = 0.0
    self.override = False
    self.catch = False   # just released: back to the floor at CATCH_RATE
    self.drv_filt = 0.0
    self.push_dir = 0.0   # sign of the driver's last push above ENTER (torque: + = right)
    self.relaxed = 0      # frames the driver's torque has been below EXIT
    self.building = False # relaxed mid lane change: strength building up gradually, aiming at openpilot's plan

  def update(self, lat_active: bool, driver_torque: float, plan_gap: float = 0.0) -> float:
    """plan_gap: openpilot's desired angle - the wheel angle (deg, + = left)."""
    P = self.P
    if not lat_active:
      self.limit = 0.0
      self.override = False
      self.catch = False
      self.drv_filt = 0.0
      self.relaxed = 0
      self.building = False
      return self.limit

    drv = abs(driver_torque)
    self.drv_filt += P.LCA_OVERRIDE_LP_ALPHA * (drv - self.drv_filt)
    self.relaxed = self.relaxed + 1 if drv < P.LCA_OVERRIDE_EXIT else 0
    if drv > P.LCA_OVERRIDE_ENTER:
      self.override = True
      self.push_dir = 1.0 if driver_torque > 0 else -1.0
    self.building = False
    if self.override and self.relaxed and drv <= P.LCA_OVERRIDE_ENTER:
      # the plan wants the other way than the driver pushed (angle + = left, torque + = right: same sign)
      opposing = plan_gap * self.push_dir > P.LCA_OPPOSE_DEG
      if opposing:
        self.building = True   # mid lane change: no hard grab, strength builds up gradually
      else:
        self.override = False
        self.catch = True

    if self.building:
      self.limit = min(float(P.LCA_LIMIT_MAX), self.limit + P.LCA_OPPOSE_RATE * DT_CTRL)
      if self.limit >= P.LCA_LIMIT_MAX:
        self.override = False
        self.building = False
      return self.limit

    if self.override:
      fade = P.LCA_OVERRIDE_FADE_SLOPE * max(0.0, self.drv_filt - P.LCA_OVERRIDE_ENTER)
      target = max(0.0, P.LCA_LIMIT_OVERRIDE - fade)
    else:
      target = P.LCA_LIMIT_MAX
    if self.limit > target:
      self.limit = max(float(target), self.limit - P.LCA_LIMIT_DOWN_RATE * DT_CTRL)
    else:
      rate = P.LCA_LIMIT_CATCH_RATE if self.catch and self.limit < P.LCA_LIMIT_RELEASE_FLOOR else P.LCA_LIMIT_UP_RATE
      self.limit = min(float(target), self.limit + rate * DT_CTRL)
      if self.limit >= P.LCA_LIMIT_RELEASE_FLOOR:
        self.catch = False
    return self.limit

  @property
  def aim_at_wheel(self) -> bool:
    """While the driver steers, aim at the wheel (no pull-back); while building up, aim at openpilot's plan."""
    return self.override and not self.building
