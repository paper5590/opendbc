from dataclasses import dataclass, field

from opendbc.car.structs import CarParams
from opendbc.car import Bus, CarSpecs, DbcDict, PlatformConfig, Platforms
from opendbc.car.lateral import AngleSteeringLimits
from opendbc.car.docs_definitions import CarDocs, CarHarness, CarParts
from opendbc.car.fw_query_definitions import FwQueryConfig, Request, StdQueries

Ecu = CarParams.Ecu


class CarControllerParams:
  STEER_STEP = 1  # 100 Hz LCA command frequency (controlsd runs at 100 Hz)

  # Max absolute error between commanded and actual steering angle. Bounds EPS
  # fight torque during driver override: driver torque needed scales ~linearly
  # with |cmd - actual|, so capping the gap caps the driver effort. 6° matches
  # stock Pilot Assist's observed steady-state override gap.
  # See docs/plans/2026-04-21-override-softening-investigation.md.
  #MAX_ERR_DEG = 6.0
  MAX_ERR_DEG = 3.0

  # Steering torque limit sent in LCA (0x58) as LCA_STEER_LOOSELY / LCA_STEER_LOOSELY_INV: it caps how
  # hard the EPS may push. The EPS doesn't blend with the driver, so openpilot lowers the limit itself
  # when the driver steers. Measured on the car (steering_response_test.py): the limit is a force cap
  # (parked, 150+ turns the wheel fully, 60 barely, 0 not at all), and the two numbers are not one per
  # side (+ governs both directions, - only rightward), so both always carry the same value.
  LCA_LIMIT_MAX = 614             # full strength, the signal's saturation
  # While the driver steers: a light pull toward openpilot's path that fades the harder they push, so a gentle
  # push still feels openpilot's line and a firm one gets it out of the way (no sustained counter-torque).
  # limit = OVERRIDE - FADE_SLOPE * (filtered |torque| - ENTER), between 0 and OVERRIDE, the same on both arms.
  LCA_LIMIT_OVERRIDE = 30         # at the override threshold (60 still felt like counter-torque on the road)
  LCA_OVERRIDE_FADE_SLOPE = 6     # limit counts less per unit of driver torque above ENTER: 0 at |torque| 9
  LCA_OVERRIDE_LP_ALPHA = 0.1     # ~100 ms filter on |torque| for the fade: lets go quickly, still smooths hand jitter
  # Driver steering = |steeringTorque| above ENTER; it ends as soon as it drops below EXIT.
  LCA_OVERRIDE_ENTER = 4   # gentle lane changes (driver torque 2-5) count as steering sooner; resting hands rarely reach 4
  LCA_OVERRIDE_EXIT = 2    # a brief relax mid lane change doesn't end the override (a tap when it rebuilds and re-collapses)
  # While the driver steers against openpilot's plan (mid lane change: the plan still wants the old lane), a brief
  # relax is not a release: grabbing then gave taps. Release only once the plan agrees, or hands stay off this long.
  LCA_OPPOSE_DEG = 2.0            # plan - wheel beyond this, toward the other side from the driver's push = opposing
  LCA_OPPOSE_MAX_FRAMES = 20      # 0.2 s of relaxed hands releases anyway: covers the 60-90 ms relaxes that gave taps,
                                  # yet bounds the late catch (worst recorded sideways speed 1.85 m/s -> ~37 cm)
  # When the driver lets go, openpilot catches the car as the old envelope did (it still had ~100 when the driver
  # let go after a lane change, and kept rising): quickly back to RELEASE_FLOOR, then UP_RATE to full.
  LCA_LIMIT_RELEASE_FLOOR = 100
  LCA_LIMIT_CATCH_RATE = 700      # counts/s up to the floor: 30 -> 100 in 0.1 s
  LCA_LIMIT_DOWN_RATE = 2500      # counts/s: full to light in ~0.2 s when the driver takes over
  LCA_LIMIT_UP_RATE = 230         # counts/s: floor to full in ~2.2 s after release, as the old envelope

  # Angle limits for rate limiting
  ANGLE_LIMITS: AngleSteeringLimits = AngleSteeringLimits(
    540, # deg - 1.5 turns to lock
    ([0., 5., 25.], [2.5, 1.5, .2]),  # rate up limits at different speeds
    ([0., 5., 25.], [5., 2., .3]),    # rate down limits at different speeds
  )


@dataclass
class VolvoCarDocs(CarDocs):
  package: str = "Pilot Assist & Adaptive Cruise Control"
  car_parts: CarParts = field(default_factory=CarParts.common([CarHarness.custom]))


@dataclass
class VolvoCMAPlatformConfig(PlatformConfig):
  dbc_dict: DbcDict = field(default_factory=lambda: {
    Bus.main: 'volvo_mid_1',
    Bus.party: 'volvo_mid_1',
    Bus.pt: 'volvo_front_1_cma',
  })

@dataclass
class VolvoSPAPlatformConfig(PlatformConfig):
  dbc_dict: DbcDict = field(default_factory=lambda: {
    Bus.main: 'volvo_mid_1',
    Bus.party: 'volvo_mid_1',
    Bus.pt: 'volvo_front_1_spa',
  })


class CAR(Platforms):
  VOLVO_XC40_RECHARGE = VolvoCMAPlatformConfig(
    [VolvoCarDocs("Volvo XC40 Recharge 2021-2023")],
    CarSpecs(
      wheelbase=2.702,
      steerRatio=15.8,
      centerToFrontRatio=0.52,
    ),
  )

  VOLVO_S60_RECHARGE = VolvoSPAPlatformConfig(
    [VolvoCarDocs("Volvo S60 Recharge 2024")],
    CarSpecs(
      wheelbase=2.872,
      steerRatio=16.2,
      centerToFrontRatio=0.516,
    ),
  )

  # Polestar 2 is technically CMA, but appears to use SPA DBC for CAN 1 bus
  POLESTAR_2 = VolvoSPAPlatformConfig(
    [VolvoCarDocs("Polestar 2 2020+")],
    CarSpecs(
      wheelbase=2.735,
      steerRatio=15.8,
      centerToFrontRatio=0.52,
    ),
  )

# FW Query configuration for Volvo CMA platform
# FW_QUERY_CONFIG = FwQueryConfig(
#   requests=[
#     Request(
#       [StdQueries.TESTER_PRESENT_REQUEST, StdQueries.UDS_VERSION_REQUEST],
#       [StdQueries.TESTER_PRESENT_RESPONSE, StdQueries.UDS_VERSION_RESPONSE],
#       bus=0,
#     ),
#   ],
# )
FW_QUERY_CONFIG = FwQueryConfig(
  requests=[],
  fw_version_regex=b"",
)

DBC = CAR.create_dbc_map()
