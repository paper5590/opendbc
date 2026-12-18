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

  def update(self, lat_active: bool, driver_torque: float) -> float:
    P = self.P
    if not lat_active:
      self.limit = 0.0
      self.override = False
      self.catch = False
      self.drv_filt = 0.0
      return self.limit

    drv = abs(driver_torque)
    self.drv_filt += P.LCA_OVERRIDE_LP_ALPHA * (drv - self.drv_filt)
    if drv > P.LCA_OVERRIDE_ENTER:
      self.override = True
    elif self.override and drv < P.LCA_OVERRIDE_EXIT:
      self.override = False
      self.catch = True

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
