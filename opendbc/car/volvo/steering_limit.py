from opendbc.car.volvo.values import CarControllerParams

DT_CTRL = 0.01  # 100 Hz


class SteeringLimit:
  """The LCA steering torque limit, sent with the same value on both arms (LOOSELY = +limit, INV = -limit).

  Full strength while openpilot steers alone. When the driver steers (|torque| above ENTER) it drops fast to a
  light limit that fades the harder they push: a gentle push still feels openpilot's line, a firm one gets it
  out of the way. The fade follows a filtered |torque|, so hand jitter doesn't ripple. The override lasts
  until the driver's torque has stayed below EXIT for RELEASE_HOLD, then the limit rebuilds slowly. A push that
  comes back within the hold, also in the other direction, continues the same override: no rebuild and
  re-collapse in between. Only a push against openpilot counts: pushing the way openpilot already wants to steer
  (its target more than COOP_DEG beyond the wheel in that direction) is cooperation, so openpilot stays strong and
  an ongoing takeover ends at once.
  """

  def __init__(self, P=CarControllerParams):
    self.P = P
    self.limit = 0.0
    self.override = False
    self.hold = 0
    self.drv_filt = 0.0
    self.override_dir = 0.0   # direction of the push that started the takeover (+1 left, -1 right)

  def update(self, lat_active: bool, driver_torque: float, desired_angle: float = 0.0, actual_angle: float = 0.0) -> float:
    P = self.P
    if not lat_active:
      self.limit = 0.0
      self.override = False
      self.hold = 0
      self.drv_filt = 0.0
      return self.limit

    drv = abs(driver_torque)
    self.drv_filt += P.LCA_OVERRIDE_LP_ALPHA * (drv - self.drv_filt)
    # steering angle convention: + = left; driver torque - = pushing left
    push_dir = 1.0 if driver_torque < 0 else -1.0
    cooperating = (desired_angle - actual_angle) * push_dir > P.LCA_COOP_DEG

    if drv > P.LCA_OVERRIDE_ENTER and not cooperating:
      if not self.override:
        self.override_dir = push_dir
      self.override = True
      self.hold = P.LCA_RELEASE_HOLD_FRAMES
    elif self.override:
      if cooperating and push_dir != self.override_dir and drv >= P.LCA_OVERRIDE_EXIT:
        # countersteering the way openpilot wants (e.g. into the new lane): steer together. A push the same way as
        # the one that started the takeover keeps it, even if openpilot's target briefly sits ahead of the wheel
        self.override = False
      elif drv >= P.LCA_OVERRIDE_EXIT:
        self.hold = P.LCA_RELEASE_HOLD_FRAMES  # still steering lightly
      else:
        self.hold -= 1
        if self.hold <= 0:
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
