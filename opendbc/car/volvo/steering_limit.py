from opendbc.car.volvo.values import CarControllerParams

DT_CTRL = 0.01  # 100 Hz


class SteeringLimit:
  """The LCA steering torque limit, sent with the same value on both arms (LOOSELY = +limit, INV = -limit).

  Full strength while openpilot steers alone. When the driver steers (|torque| above ENTER) it drops fast to a
  light limit that fades the harder they push: a gentle push still feels openpilot's line, a firm one gets it
  out of the way. The fade follows a filtered |torque|, so hand jitter doesn't ripple. The override lasts
  until the driver's torque has stayed below EXIT for RELEASE_HOLD, then the limit rebuilds slowly. A push that
  comes back within the hold, also in the other direction, continues the same override: no rebuild and
  re-collapse in between. After the hold it also waits, at most DISAGREE_MAX, until openpilot's target agrees with
  the driver: not more than AGREE_DEG off the wheel on the side opposite to the driver's last push.
  """

  def __init__(self, P=CarControllerParams):
    self.P = P
    self.limit = 0.0
    self.override = False
    self.hold = 0
    self.drv_filt = 0.0
    self.push_dir = 0          # +1 driver last pushed left, -1 right (steering angle convention: + = left)
    self.released_frames = 0   # frames since the driver's torque fell below EXIT

  def update(self, lat_active: bool, driver_torque: float, desired_angle: float = 0.0, actual_angle: float = 0.0) -> float:
    P = self.P
    if not lat_active:
      self.limit = 0.0
      self.override = False
      self.hold = 0
      self.drv_filt = 0.0
      self.push_dir = 0
      self.released_frames = 0
      return self.limit

    drv = abs(driver_torque)
    self.drv_filt += P.LCA_OVERRIDE_LP_ALPHA * (drv - self.drv_filt)
    if drv > P.LCA_OVERRIDE_ENTER:
      self.override = True
      self.hold = P.LCA_RELEASE_HOLD_FRAMES
      self.released_frames = 0
      self.push_dir = 1 if driver_torque < 0 else -1  # negative torque = pushing left
    elif self.override:
      if drv >= P.LCA_OVERRIDE_EXIT:
        self.hold = P.LCA_RELEASE_HOLD_FRAMES  # still steering lightly
        self.released_frames = 0
      else:
        self.hold -= 1
        self.released_frames += 1
        # openpilot's correction points against the driver's last push: it still wants the old lane
        disagrees = (desired_angle - actual_angle) * self.push_dir < -P.LCA_AGREE_DEG
        if self.hold <= 0 and (not disagrees or self.released_frames >= P.LCA_DISAGREE_MAX_FRAMES):
          self.override = False

    if self.override:
      fade = P.LCA_OVERRIDE_FADE_SLOPE * max(0.0, self.drv_filt - P.LCA_OVERRIDE_ENTER)
      target = max(0.0, P.LCA_LIMIT_OVERRIDE - fade)
    else:
      target = P.LCA_LIMIT_MAX
    if self.limit > target:
      self.limit = max(float(target), self.limit - P.LCA_LIMIT_DOWN_RATE * DT_CTRL)
    else:
      self.limit = min(float(target), self.limit + P.LCA_LIMIT_UP_RATE * DT_CTRL)
    return self.limit
