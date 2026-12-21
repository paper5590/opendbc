from opendbc.car import structs, get_safety_config
from opendbc.car.interfaces import CarInterfaceBase
from opendbc.car.volvo.carcontroller import CarController
from opendbc.car.volvo.carstate import CarState
from opendbc.car.volvo.values import VolvoSPAPlatformConfig, CAR

TransmissionType = structs.CarParams.TransmissionType

VOLVO_FLAG_SPA = 1


class CarInterface(CarInterfaceBase):
  CarState = CarState
  CarController = CarController

  @staticmethod
  def _get_params(ret: structs.CarParams, candidate, fingerprint, car_fw, alpha_long, is_release, docs) -> structs.CarParams:
    ret.brand = 'volvo'

    safety_param = 0
    if isinstance(CAR(candidate).config, VolvoSPAPlatformConfig):
      safety_param = VOLVO_FLAG_SPA
    ret.safetyConfigs = [get_safety_config(structs.CarParams.SafetyModel.volvo, safety_param)]
    #ret.safetyConfigs = [get_safety_config(structs.CarParams.SafetyModel.noOutput)]

    ret.dashcamOnly = False

    # Polestar 2: measured lateral delay is ~0.28 s (desired vs actual lateral accel, 50 windows, 5 city drives),
    # and a fully converged lagd on a second car learned 0.29 s. lagd only learns above 50 mph, so city drivers sat on
    # the 0.3 + 0.2 = 0.5 s fallback and the car turned in early. 0.1 + 0.2 = 0.3 s matches.
    ret.steerActuatorDelay = 0.1 if candidate == CAR.POLESTAR_2 else 0.3
    ret.steerLimitTimer = 0.1
    ret.steerAtStandstill = True

    # Use angle-based steering control for Volvo CMA platform
    ret.steerControlType = structs.CarParams.SteerControlType.angle
    # Note: No lateral tuning configuration needed for basic angle control
    ret.radarUnavailable = True

    ret.alphaLongitudinalAvailable = False

    ret.pcmCruise = True

    return ret