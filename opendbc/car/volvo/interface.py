from opendbc.car import structs, get_safety_config
from opendbc.car.flexray_box import CANID_HEARTBEAT, HEARTBEAT_LEN, route_forwarded
from opendbc.car.interfaces import CarInterfaceBase
from opendbc.car.volvo.carcontroller import CarController
from opendbc.car.volvo.carstate import CarState
from opendbc.car.volvo.values import FLEXRAY_BOX_CONFIG, FLEXRAY_RECORD_ONLY, VolvoFlags, VolvoSPAPlatformConfig, CAR

TransmissionType = structs.CarParams.TransmissionType

# must match opendbc/safety/modes/volvo.h, and pandad for the FlexRay box
VOLVO_FLAG_SPA = 1
VOLVO_FLAG_FLEXRAY_BOX = 2
VOLVO_FLAG_FLEXRAY_RECORD_ONLY = 4


class CarInterface(CarInterfaceBase):
  CarState = CarState
  CarController = CarController

  def update(self, can_packets) -> structs.CarState:
    if self.CP.flags & VolvoFlags.FLEXRAY_BOX:
      assert isinstance(self.CS, CarState) and self.CS.flexray_box_monitor is not None
      self.CS.flexray_box_monitor.update(can_packets)
      can_packets = route_forwarded(can_packets, FLEXRAY_BOX_CONFIG)
    return super().update(can_packets)

  @staticmethod
  def _get_params(ret: structs.CarParams, candidate, fingerprint, car_fw, alpha_long, is_release, docs) -> structs.CarParams:
    ret.brand = 'volvo'

    safety_param = 0
    if isinstance(CAR(candidate).config, VolvoSPAPlatformConfig):
      safety_param |= VOLVO_FLAG_SPA
    if fingerprint[FLEXRAY_BOX_CONFIG.bus].get(CANID_HEARTBEAT) == HEARTBEAT_LEN:
      ret.flags |= VolvoFlags.FLEXRAY_BOX.value
      safety_param |= VOLVO_FLAG_FLEXRAY_BOX
      if FLEXRAY_RECORD_ONLY:
        ret.flags |= VolvoFlags.FLEXRAY_RECORD_ONLY.value
        safety_param |= VOLVO_FLAG_FLEXRAY_RECORD_ONLY
    ret.safetyConfigs = [get_safety_config(structs.CarParams.SafetyModel.volvo, safety_param)]
    #ret.safetyConfigs = [get_safety_config(structs.CarParams.SafetyModel.noOutput)]

    ret.dashcamOnly = False

    ret.steerActuatorDelay = 0.3
    ret.steerLimitTimer = 0.1
    ret.steerAtStandstill = True

    # Use angle-based steering control for Volvo CMA platform
    ret.steerControlType = structs.CarParams.SteerControlType.angle
    # Note: No lateral tuning configuration needed for basic angle control
    ret.radarUnavailable = True

    ret.alphaLongitudinalAvailable = False

    ret.pcmCruise = True

    return ret