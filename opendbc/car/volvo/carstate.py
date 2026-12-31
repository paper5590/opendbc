from opendbc.car import structs, Bus
from opendbc.can.parser import CANParser
from opendbc.car.common.conversions import Conversions as CV
from opendbc.car.flexray_box import FlexRayBoxMonitor, RecordingStatus
from opendbc.car.volvo.values import DBC, FLEXRAY_BOX_CONFIG, CarControllerParams, VolvoFlags, VolvoSPAPlatformConfig, CAR
from opendbc.car.interfaces import CarStateBase

GearShifter = structs.CarState.GearShifter
TransmissionType = structs.CarParams.TransmissionType

# main-bus SPEED (0x60) is raw counts in the DBC; measured against GPS ground speed
SPEED_TO_MS = 0.003977

# native rest value of ACCELERATOR_PEDAL_POS, per PT DBC (they are different messages)
GAS_IDLE_CMA = 20
GAS_IDLE_SPA = 0

# SPA: CRUISE_SET_SPEED_POSITION to mph. Fitted on 42 set speeds from 20 to 86 mph
SET_SPEED_OFFSET = 11
SET_SPEED_PER_MPH = 3.552

# FlexRay box: frames older than this many 100 Hz updates are stale, matches VOLVO_FLEXRAY_FRAME_MAX_AGE_US in volvo.h
FLEXRAY_FRAME_MAX_AGE = 25
FLEXRAY_FRAMES = ("VCU_STATUS_0E", "VCU_STATUS_1C", "SWM", "RADAR_INFO", "CRUISE")


class CarState(CarStateBase):
  def __init__(self, CP):
    super().__init__(CP)
    self.is_spa = isinstance(CAR(CP.carFingerprint).config, VolvoSPAPlatformConfig)
    self.flexray_box_monitor = FlexRayBoxMonitor(FLEXRAY_BOX_CONFIG.bus) if CP.flags & VolvoFlags.FLEXRAY_BOX else None
    self.flexray_recording = RecordingStatus("starting" if CP.flags & VolvoFlags.FLEXRAY_BOX else "off")
    self.flexray_frame_age = dict.fromkeys(FLEXRAY_FRAMES, FLEXRAY_FRAME_MAX_AGE + 1)
    self.flexray_set_speed = 0.  # m/s, 0 = unknown
    self.cruise_enabled_prev = False
    self.cruise_set_speed = 0.  # m/s, 0 = unknown
    self.cruise_last_disabled_frame = 0
    self.cruise_double_tap_active = False
    self.gas_pressed_prev = False
    self.CC_frame = 0 # CarController frame
    self.dispatch_lca_2_msg = False
    self.msg_pscm = {}
    self.msg_lca = {}
    self.msg_lca_2 = {}
    self.msg_lca_3 = {}
    self.msg_gear_position = {}
    self.pilot_assist_engaged = False
    self.msg_lca_5 = {}  # Formerly msg_speed_1
    self.msg_speed = {}
    self.msg_speed_2 = {}
    self.msg_0x1a = {}
    self.msg_egsm = {}
    self.msg_pscm_related = {}
    self.msg_lca_4 = {}
    self.msg_lca_6 = {}
    self.msg_lca_7 = {}

  def update_set_speed(self, cruise_enabled: bool, position: float) -> float:
    """The car stops sending the set speed while it follows a car: keep the last one until cruise is off"""
    if not cruise_enabled:
      self.cruise_set_speed = 0.
    elif position > 0:
      self.cruise_set_speed = (position + SET_SPEED_OFFSET) / SET_SPEED_PER_MPH * CV.MPH_TO_MS
    return self.cruise_set_speed

  def update_flexray(self, cp, ret: structs.CarState) -> tuple[bool, bool, bool, bool]:
    """(gas pressed, cruise enabled, left blinker, right blinker) from the FlexRay box, which must match volvo.h.
    Also fills in the blind spot and the set speed"""
    assert self.flexray_box_monitor is not None
    # forwarded frames aren't frequency checked by the parser: missing ones drop cruise here instead
    for name in FLEXRAY_FRAMES:
      received = len(next(iter(cp.vl_all[name].values()), [])) > 0
      self.flexray_frame_age[name] = 0 if received else min(self.flexray_frame_age[name] + 1, FLEXRAY_FRAME_MAX_AGE + 1)
    fresh = {name: self.flexray_box_monitor.present and age <= FLEXRAY_FRAME_MAX_AGE for name, age in self.flexray_frame_age.items()}

    gas_pressed = fresh["VCU_STATUS_1C"] and cp.vl["VCU_STATUS_1C"]["ACCEL_PEDAL"] > 1.0  # percent
    # no engaging without the gas pedal
    cruise = fresh["VCU_STATUS_0E"] and fresh["VCU_STATUS_1C"] and cp.vl["VCU_STATUS_0E"]["CRUISE_ENABLED"] == 1
    left = fresh["SWM"] and cp.vl["SWM"]["LEFT_SIGNAL_ACTIVE"] == 1
    right = fresh["SWM"] and cp.vl["SWM"]["RIGHT_SIGNAL_ACTIVE"] == 1
    ret.leftBlindspot = fresh["RADAR_INFO"] and cp.vl["RADAR_INFO"]["BLIND_SPOT_LEFT"] == 1
    ret.rightBlindspot = fresh["RADAR_INFO"] and cp.vl["RADAR_INFO"]["BLIND_SPOT_RIGHT"] == 1
    self.flexray_set_speed = cp.vl["CRUISE"]["CRUISE_SET_SPEED"] if fresh["CRUISE"] else 0.
    return gas_pressed, cruise, left, right

  def update(self, can_parsers) -> structs.CarState:
    cp_main = can_parsers[Bus.main]
    cp_pt = can_parsers.get(Bus.pt)  # not with the FlexRay box
    cp_party = can_parsers[Bus.party]
    ret = structs.CarState()

    if self.flexray_box_monitor is not None:
      ret.gasPressed, cruise_raw, left_blinker, right_blinker = self.update_flexray(can_parsers[Bus.adas], ret)
      # opt-in for now (bit 8 of alternativeExperience): blinkers turn on openpilot's lane changes
      if self.CP.alternativeExperience & 256:
        ret.leftBlinker, ret.rightBlinker = left_blinker, right_blinker

    # car speed
    # SPEED on the main bus, not BUS1_SPEED on the PT bus: the main bus is identical
    # across harnesses, while which car bus lands on PT (bus 1) is not, and the PT DBC
    # in use depends on the fingerprint. Regressed against GPS ground speed over two
    # routes on different harnesses: r=0.99989 both, residual sd 0.35-0.40 km/h.
    ret.vEgoRaw = cp_main.vl["SPEED"]["SPEED"] * SPEED_TO_MS
    ret.vEgo, ret.aEgo = self.update_speed_kf(ret.vEgoRaw)
    ret.standstill = ret.vEgoRaw <= 0.1 # 0.1 m/s

    # gas
    # The two ECM_1 messages are different signals on different networks, each with its
    # own native rest value: the CMA one floors at 20, the SPA one at 0. Compare against
    # the right idle baseline rather than a shared constant.
    if self.flexray_box_monitor is None:
      gas_idle = GAS_IDLE_SPA if self.is_spa else GAS_IDLE_CMA
      ret.gasPressed = cp_pt.vl["ECM_1"]["ACCELERATOR_PEDAL_POS"] > gas_idle + 1 # + 1 tolerance

    # brake
    #ret.brakePressed = bool(cp_main.vl["LCA_2"]["BRAKE_PEDAL_PRESSED_A"] or cp_main.vl["LCA_2"]["BRAKE_PEDAL_PRESSED_B"])
    # BRAKE_PEDAL_PRESSED_A goes active when user starts pressing brake pedal, but no brake light is on yet due to tolerance
    # BRAKE_PEDAL_PRESSED_B goes active when when the brake pedal is pressed above minimum threshold, brake light is on
    ret.brakePressed = cp_main.vl["LCA_2"]["BRAKE_PEDAL_PRESSED_B"] == 1
    ret.parkingBrake = False # TODO: add parking brake

    # stability control - becomes true when ESC intervenes (e.g., aquaplaning)
    ret.espActive = cp_main.vl["LCA_2"]["ESC_ACTUATING"] == 1 and cp_main.vl["LCA_2"]["ESC_ELIGIBLE"] == 1

    # steering wheel
    ret.steeringAngleDeg = cp_party.vl['PSCM']['PSCM_ANGLE_SENSOR'] # openpilot expects a negative value for a right turn
    #ret.steeringAngleDeg = cp_party.vl['SAS']['SAS_ANGLE_SENSOR']

    # Driver steering torque feedback (used for driver override detection)
    ret.steeringTorque = cp_party.vl['DRIVER_INPUT']['STEERING_DRIVER_INPUT']  # positive is to the left, like the steering angle
    ret.steeringPressed = abs(cp_party.vl['DRIVER_INPUT']['STEERING_DRIVER_INPUT']) > 2

    # EPS status - placeholder until actual signal is found
    self.eps_active = True  # Assume EPS is active for now

    # cruise - double-tap detection (on-off-on within 500ms/50 frames / 1000ms/100 frames)
    if self.flexray_box_monitor is not None:
      pass  # cruise_raw is set above
    elif self.is_spa:
      # SPA: byte 0 bit 1, inverted (0 = cruise on, 1 = cruise off)
      cruise_raw = cp_pt.vl["BUS1_CRUISE_CONTROL"]["CRUISE_CONTROL_SPA_ENABLED"] == 1
      ret.cruiseState.speed = self.update_set_speed(cruise_raw, cp_pt.vl["BUS1_CRUISE_CONTROL"]["CRUISE_SET_SPEED_POSITION"])
    else:
      # CMA: two separate boolean signals
      cruise_raw = cp_pt.vl["BUS1_CRUISE_CONTROL"]["CRUISE_CONTROL_ENABLED"] == 1 or cp_pt.vl["BUS1_CRUISE_CONTROL"]["CRUISE_CONTROL_ENABLED_IDLE_TRAFFIC"] == 1

    # Check if double-tap cruise feature is enabled (bit 6 of alternativeExperience)
    use_double_tap = bool(self.CP.alternativeExperience & 64)

    if use_double_tap:
      # Detect on-off-on double-tap pattern
      if cruise_raw and not self.cruise_enabled_prev:
        # Just turned ON - check if we turned OFF recently (within 100 frames = 1000ms)
        if self.CC_frame - self.cruise_last_disabled_frame <= 100:
          self.cruise_double_tap_active = True
      elif not cruise_raw and self.cruise_enabled_prev:
        # Just turned OFF - clear the double-tap flag
        self.cruise_last_disabled_frame = self.CC_frame
        self.cruise_double_tap_active = False

    # cruiseState.enabled always reflects raw car state (must match panda safety)
    # blockPcmEnable prevents openpilot engagement until double-tap detected
    ret.cruiseState.enabled = cruise_raw
    ret.blockPcmEnable = use_double_tap and not self.cruise_double_tap_active
    if self.CP.flags & VolvoFlags.FLEXRAY_RECORD_ONLY:
      # the exception to matching the panda, which never allows controls then: the raw state is there to check the signal
      ret.blockPcmEnable = True

    self.cruise_enabled_prev = cruise_raw
    self.gas_pressed_prev = ret.gasPressed
    ret.cruiseState.available = True  # TODO: Determine actual availability
    if self.flexray_box_monitor is not None:
      ret.cruiseState.speed = self.flexray_set_speed  # TODO: CMA without the FlexRay box
    ret.cruiseState.nonAdaptive = False
    ret.cruiseState.standstill = ret.standstill # False # Todo: Find cruise control standstill signal

    # gear
    gearPosition = cp_main.vl['GEAR_POSITION']['GEAR_POSITION'] # 0: P; 1: R; 2: N; 3: D; 4: B;
    if gearPosition == 0:
      ret.gearShifter = GearShifter.park
    elif gearPosition == 1:
      ret.gearShifter = GearShifter.reverse
    elif gearPosition == 2:
      ret.gearShifter = GearShifter.neutral
    elif gearPosition == 3:
      ret.gearShifter = GearShifter.drive
    elif gearPosition == 4:
      ret.gearShifter = GearShifter.drive

    # lock info TODO FlexRay
    ret.doorOpen = False # TODO: add door open
    ret.seatbeltUnlatched = False # TODO: add seatbelt unlatched

    # Store entire message dictionaries
    self.msg_pscm = cp_party.vl['PSCM']
    self.msg_lca = cp_main.vl['LCA']
    self.msg_lca_2 = cp_main.vl['LCA_2']
    self.msg_lca_3 = cp_main.vl['LCA_3']
    self.msg_lca_4 = cp_main.vl['LCA_4']
    self.msg_lca_5 = cp_main.vl['LCA_5']
    self.msg_lca_6 = cp_main.vl['LCA_6']
    self.msg_lca_7 = cp_main.vl['LCA_7']
    self.msg_speed = cp_main.vl['SPEED']
    self.msg_speed_2 = cp_main.vl['SPEED_2']
    self.msg_gear_position = cp_main.vl['GEAR_POSITION']
    self.msg_egsm = cp_party.vl['EGSM']
    self.msg_pscm_related = cp_party.vl['PSCM_RELATED']

    self.pilot_assist_engaged = cp_main.vl['LCA_2']['PILOT_ASSIST_ENGAGED'] == 1
    return ret

  @staticmethod
  def get_can_parsers(CP):
    parsers = {
      Bus.main: CANParser(DBC[CP.carFingerprint][Bus.main], [], 0),
      Bus.party: CANParser(DBC[CP.carFingerprint][Bus.party], [], 2),
    }
    if CP.flags & VolvoFlags.FLEXRAY_BOX:
      # nan: no frequency check, see update_flexray
      parsers[Bus.adas] = CANParser(DBC[CP.carFingerprint][Bus.adas], [(name, float('nan')) for name in FLEXRAY_FRAMES], FLEXRAY_BOX_CONFIG.bus)
    else:
      parsers[Bus.pt] = CANParser(DBC[CP.carFingerprint][Bus.pt], [], 1)
    return parsers
