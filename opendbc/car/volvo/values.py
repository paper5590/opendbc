from dataclasses import dataclass, field
from enum import IntFlag

from opendbc.car.structs import CarParams
from opendbc.car import Bus, CarSpecs, DbcDict, PlatformConfig, Platforms
from opendbc.car.flexray_box import DATA_RATE_5M, FlexRayBoxConfig, FlexRayRoute
from opendbc.car.lateral import AngleSteeringLimits
from opendbc.car.docs_definitions import CarDocs, CarHarness, CarParts
from opendbc.car.fw_query_definitions import FwQueryConfig, Request, StdQueries

Ecu = CarParams.Ecu


class VolvoFlags(IntFlag):
  FLEXRAY_BOX = 1  # bus 1 is the FlexRay box's CAN-FD link instead of the front_1 CAN
  FLEXRAY_RECORD_ONLY = 2  # never engage


# True: with the FlexRay box, openpilot only listens and never engages. For a car where VCU_STATUS_0E (cruise) and
# VCU_STATUS_1C (gas) may be laid out differently. It records all FlexRay frames either way
FLEXRAY_RECORD_ONLY = False


# FlexRay frames read through the box, every 4th cycle (50 Hz). Names and signals are in volvo_flexray.dbc
FLEXRAY_BOX_CONFIG = FlexRayBoxConfig(bus=1, routes=(
  FlexRayRoute(14, cycle_mask=0x3),  # VCU_STATUS_0E: cruise
  FlexRayRoute(28, cycle_mask=0x3),  # VCU_STATUS_1C: gas
  FlexRayRoute(20, cycle_mask=0x3),  # SWM: blinkers
  FlexRayRoute(31, cycle_mask=0x3),  # RADAR_INFO: blind spot, even cycles
  FlexRayRoute(36, cycle_mask=0x3, cycle_base=3),  # CRUISE: set speed, only valid in these cycles
), data_rate=DATA_RATE_5M)  # the link at 5 Mbit/s: 2.5 times as much fits, for recording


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
  # limit = OVERRIDE - FADE_SLOPE * (filtered |torque| - ENTER), between OVERRIDE_MIN and OVERRIDE, the same on both arms.
  LCA_LIMIT_OVERRIDE = 45         # at the override threshold (60 still felt like counter-torque on the road, 30 like no pull at all)
  LCA_LIMIT_OVERRIDE_MIN = 10     # never 0 while active: left lane changes with the limit at 0 took ~1.5x the force of openpilot off
  LCA_OVERRIDE_FADE_SLOPE = 10.5     # limit counts less per unit of driver torque above ENTER: at the minimum from |torque| ~7.3
  LCA_OVERRIDE_HELP_DEG = 1.0     # a push toward a plan at least this far away isn't a fight: the light pull doesn't fade
  LCA_OVERRIDE_LP_ALPHA = 0.1     # ~100 ms filter on |torque| for the fade: lets go quickly, still smooths hand jitter
  # Driver steering = |steeringTorque| above ENTER; it ends as soon as it drops below EXIT.
  LCA_OVERRIDE_ENTER = 4   # gentle lane changes (driver torque 2-5) count as steering sooner; resting hands rarely reach 4
  LCA_OVERRIDE_EXIT = 2    # a brief relax mid lane change doesn't end the override (a tap when it rebuilds and re-collapses)
  LCA_OVERRIDE_LEAN_DEG = 1.0     # while the driver steers, aim this far from the wheel toward openpilot's plan; a far target felt stiff
  LCA_OVERRIDE_LEAN_FULL = 30     # limit from which it leans fully, less below
  # Engaging means "take over from here": pushing along with openpilot isn't an override yet, until the hand has relaxed
  # for this long or pushes against it
  LCA_ENGAGE_TIME = 2.0           # s
  LCA_ENGAGE_LIMIT = 300          # strength it builds up to meanwhile, about half of full
  # In a curve the car's self-centering pushes the wheel straight, and the light pull can't hold it: engaging with the
  # wheel already turned, openpilot stayed out, and a nudge let the wheel spring back (2026-12-28 drives). There the
  # strength stays at what holds the wheel, about 60-120 at 1.3-2 m/s^2. Straight roads and lane changes on them: 0.
  LCA_CURVE_LAT_ACCEL = [0.7, 3.0]  # m/s^2, from the wheel angle and speed
  LCA_CURVE_HOLD = [45., 245.]      # counts, starts at LIMIT_OVERRIDE
  LCA_CURVE_DEG_TO_ACCEL = 4.0e-4   # lateral accel / (speed^2 * wheel angle in deg), about 1 / (steering ratio * wheelbase)
  LCA_CURVE_LP_TAU = 3.0            # s, how long the wheel must be turned: longer than one side of a lane change
  LCA_CURVE_PUSH_OUT = [5., 10.]    # driver torque out of the curve where the hold fades to nothing
  # After an override the target returns to the plan gradually, as on the Ford. At once, a relaxed hand while holding the car
  # to one side of its lane got pulled ~2 deg to the centre and pushed back: a tap every second.
  LCA_RETURN_SPEEDS = [8., 22.]   # m/s
  LCA_RETURN_RATE = [12., 3.]     # deg/s, or RETURN_GAIN of the distance left if that's more
  LCA_RETURN_ACCEL = [40., 10.]   # deg/s^2
  LCA_RETURN_GAIN = 2.            # 1/s
  LCA_RETURN_DONE = 0.3           # deg
  # ... but not in a bend that runs away from the wheel: hands off in an S-bend it fell 14 deg behind (2026-12-30)
  LCA_RETURN_BEHIND = [3., 6.]    # deg between plan and wheel where the return speeds up
  LCA_RETURN_CATCH_UP = 40.       # deg/s
  LCA_RETURN_CATCH_UP_SPEEDS = [19., 22.]  # m/s, faded out over this: on the highway the plan also jumps in lane changes
  LCA_RETURN_RESIST = 1.5         # driver torque against the return where it starts slowing down, stopped at CLIMB_PAUSE
  # Meanwhile the strength follows the hand: it climbs slower the more the driver still pushes against the return, and
  # settles at the light pull (LIMIT_OVERRIDE) from EASE_FROM on. Climbing against a hand that only eased off for a moment gave ~1 tap/s
  LCA_RETURN_CLIMB_FREE = 0.5     # driver torque below which the strength climbs at the full UP_RATE
  LCA_RETURN_EASE_FROM = 1.5      # it doesn't climb past the light pull any more, and fades back to it above
  LCA_RETURN_EASE_FULL = 3        # it fades at EASE_RATE
  LCA_RETURN_EASE_RATE = 800      # counts/s
  LCA_CLIMB_PAUSE = 3      # after an override, the strength doesn't climb against a hand still pushing this hard (it gave taps)
  LCA_LIMIT_DOWN_RATE = 2500      # counts/s: full to light in ~0.2 s when the driver takes over
  LCA_LIMIT_UP_RATE = 230         # counts/s: steady climb as soon as the driver lets go, 30 -> 145 in 0.5 s, full in ~2.5 s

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
    Bus.adas: 'volvo_flexray',  # instead of Bus.pt with VolvoFlags.FLEXRAY_BOX
  })

@dataclass
class VolvoSPAPlatformConfig(PlatformConfig):
  dbc_dict: DbcDict = field(default_factory=lambda: {
    Bus.main: 'volvo_mid_1',
    Bus.party: 'volvo_mid_1',
    Bus.pt: 'volvo_front_1_spa',
    Bus.adas: 'volvo_flexray',  # instead of Bus.pt with VolvoFlags.FLEXRAY_BOX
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
