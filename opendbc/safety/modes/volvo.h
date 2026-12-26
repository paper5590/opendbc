#pragma once

#include "opendbc/safety/declarations.h"
#include "opendbc/safety/modes/flexray_box.h"

// safetyParam: 0 = CMA (XC40 Recharge), 1 = SPA (S60 Recharge, Polestar 2)
#define VOLVO_FLAG_SPA 1U
// Added to either: bus 1 is the FlexRay box's link instead of the front_1 CAN, gas and cruise come from FlexRay.
// pandad connects bus 1 to the OBD pins for this flag, see panda_safety.cc
#define VOLVO_FLAG_FLEXRAY_BOX 2U
// With VOLVO_FLAG_FLEXRAY_BOX: listen, but never allow controls
#define VOLVO_FLAG_FLEXRAY_RECORD_ONLY 4U

// Volvo CAN message addresses shared between CMA and SPA
#define VOLVO_LCA_STEER           0x58U    // TX from VCU1 to PSCM, LCA steering command (0x58)
#define VOLVO_LCA_2               0x69U   // RX from BCM, brake pedal, cruise state
#define VOLVO_SAS                 0x55U    // RX from SAS, steering angle sensor
#define VOLVO_PSCM                0x16U    // RX from PSCM, driver steering input
#define VOLVO_GEAR_POSITION       0x80U   // RX from transmission, gear position
#define VOLVO_DRIVER_INPUT        0x15U
#define VOLVO_LCA_3               0x57U   // TX from VCU1 to PSCM
#define VOLVO_LCA_5               0x67U   // TX LCA_5 message (formerly SPEED_1, contains wheel speeds and LCA signals)
#define VOLVO_SPEED               0x60U   // RX/TX SPEED message
#define VOLVO_SPEED_2             0x68U   // RX
#define VOLVO_0x1a                0x1aU   // RX
#define VOLVO_EGSM                0x45U   // RX from EGSM
#define VOLVO_PSCM_RELATED        0x17U   // RX from PSCM, related messages
#define VOLVO_LCA_4               0x90U   // TX LCA_4 message (PA status spoofing)
#define VOLVO_LCA_6               0x97U   // TX LCA_6 message
#define VOLVO_LCA_7               0x92U   // TX LCA_7 message

// CMA-specific PT bus addresses
#define VOLVO_CMA_BUS1_SPEED          0x70U   // RX vehicle speed
#define VOLVO_CMA_ECM_1               0x250U  // RX accelerator pedal position
#define VOLVO_CMA_BUS1_CRUISE_CONTROL 0x340U  // RX cruise control state

// SPA-specific PT bus addresses
#define VOLVO_SPA_BUS1_SPEED          0x75U   // RX vehicle speed
#define VOLVO_SPA_ECM_1               0x25U   // RX accelerator pedal position
#define VOLVO_SPA_BUS1_CRUISE_CONTROL 0x349U  // RX cruise control state

// SPEED (0x60) is raw counts in the DBC. Measured against GPS ground speed on two
// harnesses: implied LSB 0.0039736 and 0.0039792 m/s.
#define VOLVO_SPEED_TO_MS 0.003977

// LCA (0x58) byte 4, LCA_RATE_OF_CHANGE: how fast the PSCM may move the wheel while LCA is enabled
// (byte 0 bit 3, LCA_ENABLE_INV, is 0). openpilot sends 80 (about 25 deg/s); the stock frame has
// LCA disabled and 251 here.
#define VOLVO_LCA_RATE_OF_CHANGE_MAX 80U


// CAN bus definitions for Volvo
// Using same naming as carstate.py for consistency: main, pt, party
#define VOLVO_MAIN_BUS    0U  // Bus.main - VCU1 car side
#define VOLVO_PT_BUS      1U  // Bus.pt - VCU1 ECM side (where ECM is)
#define VOLVO_PARTY_BUS   2U  // Bus.party - VCU PSCM/BCM2 side (BCM2, SAS, EGSM, PSCM, where LCA is sent to)

// FlexRay frame IDs, see volvo_flexray.dbc
#define VOLVO_FLEXRAY_VCU_STATUS_0E 14U  // cruise
#define VOLVO_FLEXRAY_VCU_STATUS_1C 28U  // gas pedal
#define VOLVO_FLEXRAY_FRAME_LEN     32U
// forwarded at 50 Hz, matches FLEXRAY_FRAME_MAX_AGE in carstate.py
#define VOLVO_FLEXRAY_FRAME_MAX_AGE_US 250000U

// VolvoHeadlightLowering (opendbc/car/volvo/headlight_lowering.py): the box replaces VCU1's frame 59 with the same frame
// and a higher body tilt, so the headlight levelling aims lower. Allowed: four injection channels for frame 59 only, the
// injector on or off, and payloads at most VOLVO_HEADLIGHT_MAX_OFFSET above the latest genuine tilt
#define VOLVO_ALT_EXP_HEADLIGHT_LOWERING 512
#define VOLVO_FLEXRAY_BODY_TILT      59U
#define VOLVO_FLEXRAY_BODY_TILT_PREV 58U   // the slot before it, which arms a replacement
#define VOLVO_HEADLIGHT_PAYLOAD_ID   0x700U  // + cycle % 4
#define VOLVO_HEADLIGHT_PHASES       4U
#define VOLVO_HEADLIGHT_MAX_OFFSET   400U
#define VOLVO_BODY_TILT_MAX_AGE_US   100000U  // the frame comes every 5 ms

static bool volvo_headlight_lowering(void) {
  return safety_setup.volvo_flexray_box && ((safety_setup.alternative_experience & VOLVO_ALT_EXP_HEADLIGHT_LOWERING) != 0);
}

// bits 36-47
static uint16_t volvo_body_tilt(const uint8_t *dat) {
  return (uint16_t)(((uint16_t)(dat[4] & 0x0FU) << 8) | dat[5]);
}

// CMD: [protocol version][cmd][seq][len][args...]. CHANNEL_CONFIGURE args: [0x30][14] + u16 target, u16 trigger,
// source mask, direction, cycle mask, cycle base, gate enabled, gate offset, gate mask, gate expect, u16 payload ID
static bool volvo_headlight_cmd_allowed(const CANPacket_t *msg) {
  const uint8_t *d = msg->data;
  bool allowed = false;
  if ((d[0] >> 4U) == FLEXRAY_BOX_PROTO_MAJOR) {
    if (d[1] == FLEXRAY_BOX_CMD_INJECTOR_ENABLE) {
      allowed = (d[3] == 1U) && (d[4] <= 1U);
    } else if (d[1] == FLEXRAY_BOX_CMD_CHANNEL_CONFIGURE) {
      const uint8_t phase = d[13];
      allowed = (d[3] == 16U) && (d[4] == 0x30U) && (d[5] == 14U) &&
                (d[6] == VOLVO_FLEXRAY_BODY_TILT) && (d[7] == 0U) && (d[8] == VOLVO_FLEXRAY_BODY_TILT_PREV) && (d[9] == 0U) &&
                (d[10] == 0x08U) && (d[11] == 1U) && (d[12] == (VOLVO_HEADLIGHT_PHASES - 1U)) && (phase < VOLVO_HEADLIGHT_PHASES) &&
                ((d[14] | d[15] | d[16] | d[17]) == 0U) &&
                (d[18] == (uint8_t)((VOLVO_HEADLIGHT_PAYLOAD_ID + phase) & 0xFFU)) && (d[19] == (uint8_t)(VOLVO_HEADLIGHT_PAYLOAD_ID >> 8));
    } else {
      allowed = false;
    }
  }
  return allowed;
}

static bool volvo_headlight_payload_allowed(const CANPacket_t *msg) {
  bool allowed = false;
  if (volvo_headlight_lowering() && safety.volvo_body_tilt_seen &&
      (safety_get_ts_elapsed(safety_ts, safety.volvo_body_tilt_ts) <= VOLVO_BODY_TILT_MAX_AGE_US)) {
    const uint16_t tilt = volvo_body_tilt(msg->data);
    allowed = (tilt >= safety.volvo_body_tilt) && ((uint32_t)(tilt - safety.volvo_body_tilt) <= VOLVO_HEADLIGHT_MAX_OFFSET);
  }
  return allowed;
}

static bool volvo_flexray_gas_valid(void) {
  return flexray_box_alive() && safety.volvo_flexray_gas_seen &&
         (safety_get_ts_elapsed(safety_ts, safety.volvo_flexray_gas_ts) <= VOLVO_FLEXRAY_FRAME_MAX_AGE_US);
}

// also needs the gas pedal: there is no engaging while the panda can't see it
static bool volvo_flexray_cruise_valid(void) {
  return !safety_setup.volvo_flexray_record_only && volvo_flexray_gas_valid() && safety.volvo_flexray_cruise_seen &&
         (safety_get_ts_elapsed(safety_ts, safety.volvo_flexray_cruise_ts) <= VOLVO_FLEXRAY_FRAME_MAX_AGE_US);
}

// Forwarded frames can't have RX checks, their CAN ID changes with the FlexRay cycle. volvo_flexray_check_stale
// covers their absence instead.
static void volvo_rx_unchecked_hook(const CANPacket_t *msg) {
  if (safety_setup.volvo_flexray_box && (msg->bus == VOLVO_PT_BUS)) {
    flexray_box_heartbeat_rx(msg);

    if (flexray_box_is_frame(msg, VOLVO_FLEXRAY_VCU_STATUS_1C, VOLVO_FLEXRAY_FRAME_LEN)) {
      safety.volvo_flexray_gas_seen = true;
      safety.volvo_flexray_gas_ts = safety_ts;
      // SG_ ACCEL_PEDAL : 6|15@0+ (0.00390625,0) "%"
      uint16_t gas_raw = ((msg->data[0] & 0x7FU) << 8) | msg->data[1];
      safety.gas_pressed = volvo_flexray_gas_valid() && ((gas_raw * 0.00390625) > 1.0); // > 1%
    }

    if (flexray_box_is_frame(msg, VOLVO_FLEXRAY_VCU_STATUS_0E, VOLVO_FLEXRAY_FRAME_LEN)) {
      safety.volvo_flexray_cruise_seen = true;
      safety.volvo_flexray_cruise_ts = safety_ts;
      // SG_ CRUISE_ENABLED : 23|1@0+
      const bool cruise_enabled = ((msg->data[2] >> 7) & 1U) != 0U;
      pcm_cruise_check(cruise_enabled && volvo_flexray_cruise_valid());
    }

    // the genuine body tilt from VCU1, in any cycle
    const uint32_t addr = msg->addr;
    if (((addr >> 19U) == FLEXRAY_BOX_FWD_TAG_SINGLE) && (((addr >> 17U) & 0x3U) == FLEXRAY_BOX_SRC_ECU) &&
        (((addr >> 6U) & 0x7FFU) == VOLVO_FLEXRAY_BODY_TILT) && (GET_LEN(msg) == VOLVO_FLEXRAY_FRAME_LEN)) {
      safety.volvo_body_tilt_seen = true;
      safety.volvo_body_tilt_ts = safety_ts;
      safety.volvo_body_tilt = volvo_body_tilt(msg->data);
    }
  }
}

// Runs on SPEED, which has an RX check: controls drop too if it goes missing
static void volvo_flexray_check_stale(void) {
  if (!volvo_flexray_gas_valid()) {
    safety.gas_pressed = false;
  }
  if (!volvo_flexray_cruise_valid()) {
    pcm_cruise_check(false);
  }
}

static void volvo_rx_hook(const CANPacket_t *msg) {
  // PT bus addresses depend on the platform, set by volvo_init from safetyParam
  const uint16_t volvo_ecm_1_addr = safety_setup.volvo_spa ? VOLVO_SPA_ECM_1 : VOLVO_CMA_ECM_1;
  const uint16_t volvo_bus1_cruise_control_addr = safety_setup.volvo_spa ? VOLVO_SPA_BUS1_CRUISE_CONTROL : VOLVO_CMA_BUS1_CRUISE_CONTROL;

  // Basic vehicle state monitoring - very relaxed implementation

  // Main bus (bus 0) messages
  if (msg->bus == VOLVO_MAIN_BUS) {
    // Update brake pedal and cruise state from BCM2
    if (msg->addr == VOLVO_LCA_2) {
      // DBC: SG_ BRAKE_PEDAL_PRESSED_A : 47|1@0+ (-1,1) - inverted in DBC, so we invert raw bit
      // DBC: SG_ BRAKE_PEDAL_PRESSED_B : 46|1@0+ (1,0) - not inverted
      //bool brake_a = !((msg->data[5] >> 7) & 1U); // Raw bit, active low (DBC inverts it)
      bool brake_b = (msg->data[5] >> 6) & 1U; // Raw bit, active high
      //brake_pressed = brake_a || brake_b;
      safety.brake_pressed = brake_b;
    }

    // Vehicle speed from the main bus, matching carstate.py. The PT bus carries a
    // speed message too, but which car bus lands on PT is harness-dependent and its
    // scaling differs per PT DBC, so both sides read the main bus instead.
    // DBC: SG_ SPEED : 6|15@0+ (1,0) - raw counts, scaled here
    if (msg->addr == VOLVO_SPEED) {
      uint16_t speed_raw = ((msg->data[0] & 0x7FU) << 8) | msg->data[1];
      float speed = speed_raw * VOLVO_SPEED_TO_MS;
      safety.vehicle_moving = speed > 0.1;
      UPDATE_VEHICLE_SPEED(speed);

      if (safety_setup.volvo_flexray_box) {
        volvo_flexray_check_stale();
      }
    }
  }

  // PT bus (bus 1) messages
  if (msg->bus == VOLVO_PT_BUS) {
    if (msg->addr == volvo_ecm_1_addr) {
      if (!safety_setup.volvo_spa) {
        // CMA: SG_ ACCELERATOR_PEDAL_POS : 31|8@0+ (1,0) [0|255]
        uint8_t gas_pedal_position = msg->data[3];
        safety.gas_pressed = gas_pedal_position > 21; // 20 baseline + 1 tolerance
      } else {
        // SPA: SG_ ACCELERATOR_PEDAL_POS : 6|15@0+ (0.00390625,0) [0|32767] "%"
        uint16_t gas_raw = ((msg->data[0] & 0x7FU) << 8) | msg->data[1];
        safety.gas_pressed = (gas_raw * 0.00390625) > 1.0; // > 1%
      }
    }

    if (msg->addr == volvo_bus1_cruise_control_addr) {
      bool cruise_enabled;
      if (!safety_setup.volvo_spa) {
        // CMA: SG_ CRUISE_CONTROL_ENABLED : 56|1@0+ and CRUISE_CONTROL_ENABLED_IDLE_TRAFFIC : 57|1@0+
        cruise_enabled = ((msg->data[7] & 1U) || (msg->data[7] & 2U));
      } else {
        // SPA: SG_ CRUISE_CONTROL_SPA_ENABLED : 1|1@0+ (-1,1) — byte 0 bit 1, active low
        cruise_enabled = !((msg->data[0] >> 1) & 1U);
      }
      pcm_cruise_check(cruise_enabled);
    }
  }

  // Party bus (bus 2) messages - BCM2, SAS, PSCM, EGSM
  if (msg->bus == VOLVO_PARTY_BUS) {

    // Update steering angle from SAS - Deprecated: Use PSCM instead
    /*if (msg->addr == VOLVO_SAS) {
      // DBC: SG_ SAS_ANGLE_SENSOR : 6|15@0- (-0.05596,0)
      // carstate.py uses SAS (not PSCM) for steering angle
      // Bit position 6, 15 bits, signed, little endian
      int angle_raw = ((msg->data[0] & 0x7FU) << 8) | msg->data[1];
      if (msg->data[0] & 0x80U) {
        angle_raw = -angle_raw;
      }
      update_sample(&angle_meas, angle_raw);
    }*/

    // Update driver steering input from PSCM
    if (msg->addr == VOLVO_PSCM) {
      // DBC: SG_ DRIVER_INPUT_DEVIATION : 47|8@0- (1,0)
      // carstate.py uses abs(DRIVER_INPUT_DEVIATION) for steering torque and pressed detection
      // Bit position 47, 8 bits, signed
      int driver_input = msg->data[5];
      update_sample(&safety.torque_driver, driver_input);
      // The following might not be right, probably needs to be re-made, tests don't catch any inconsistencies with CarState (no checks are made)
      /*uint8_t byte0_masked = msg->data[0] & 0x7F;   // keep only lower 7 bits
      uint16_t combined = ((uint16_t)byte0_masked << 8) | msg->data[1];
      update_sample(&angle_meas, -(int16_t)combined); // openpilot excepts a right turn to be negative*/
    }
  }
}

static bool volvo_tx_hook(const CANPacket_t *msg) {
  bool tx = true;

  // Very relaxed safety policy - only basic frame ID checks
  // NOTE: the wrong-bus rejections below are unreachable defense-in-depth:
  // safety_tx_hook() only calls this hook after the message passes the
  // VOLVO_TX_MSGS allowlist, which already pins each TX address to a single
  // bus (and VOLVO_DRIVER_INPUT/VOLVO_SAS are not TX'able on any bus).
  // Hence the GCOV_EXCL markers, following the defaults.h convention.
  // test_volvo.py's test_tx_hook_wrong_bus_blocked pins down the blocked
  // wrong-bus TX behavior at the safety_tx_hook() level.
  if (msg->addr == VOLVO_LCA_STEER) {
    // LCA message flows: VCU1 (main bus) -> PSCM (party bus)
    // We're acting as VCU1, so we send LCA message to party bus (bus 2)
    // GCOV_EXCL_START
    // Unreachable by design (allowlist pins VOLVO_LCA_STEER to the party bus)
    if (msg->bus != VOLVO_PARTY_BUS) {
      tx = false;  // Wrong bus
    }
    // GCOV_EXCL_STOP

    // an enabled LCA frame may not ask for a faster steering rate than openpilot's
    const bool lca_enabled = (msg->data[0] & 0x08U) == 0U;
    if (lca_enabled && (msg->data[4] > VOLVO_LCA_RATE_OF_CHANGE_MAX)) {
      tx = false;
    }
  }

  if (msg->addr == VOLVO_PSCM) {
    // PSCM message: we relay from party bus (bus 2) to main bus (bus 0)
    // So we TX on main bus (bus 0)
    // GCOV_EXCL_START
    // Unreachable by design (allowlist pins VOLVO_PSCM to the main bus)
    if (msg->bus != VOLVO_MAIN_BUS) {
      tx = false;  // Wrong bus
    }
    // GCOV_EXCL_STOP
  }

  if (msg->addr == VOLVO_DRIVER_INPUT) {
    // Driver input message: we relay from party bus (bus 2) to main bus (bus 0)
    // So we TX on main bus (bus 0)
    // GCOV_EXCL_START
    // Unreachable by design (VOLVO_DRIVER_INPUT is not in VOLVO_TX_MSGS)
    if (msg->bus != VOLVO_MAIN_BUS) {
      tx = false;  // Wrong bus
    }
  }
  // GCOV_EXCL_STOP

  if (msg->addr == VOLVO_SAS) {
    // SAS message: we relay from party bus (bus 2) to main bus (bus 0)
    // So we TX on main bus (bus 0)
    // GCOV_EXCL_START
    // Unreachable by design (VOLVO_SAS is not in VOLVO_TX_MSGS)
    if (msg->bus != VOLVO_MAIN_BUS) {
      tx = false;  // Wrong bus
    }
  }
  // GCOV_EXCL_STOP

  if (msg->addr == VOLVO_LCA_2) {
    // LCA_2 -> PSCM
    // GCOV_EXCL_START
    // Unreachable by design (allowlist pins VOLVO_LCA_2 to the party bus)
    if (msg->bus != VOLVO_PARTY_BUS) {
      tx = false;  // Wrong bus
    }
    // GCOV_EXCL_STOP
  }

  // only in the TX allowlist with the FlexRay box
  if ((msg->addr == FLEXRAY_BOX_CMD) && !flexray_box_cmd_allowed(msg) && !(volvo_headlight_lowering() && volvo_headlight_cmd_allowed(msg))) {
    tx = false;
  }
  if ((msg->addr >= VOLVO_HEADLIGHT_PAYLOAD_ID) && (msg->addr < (VOLVO_HEADLIGHT_PAYLOAD_ID + VOLVO_HEADLIGHT_PHASES)) &&
      !volvo_headlight_payload_allowed(msg)) {
    tx = false;
  }

  return tx;
}

static safety_config volvo_init(uint16_t param) {
  safety_setup.volvo_spa = GET_FLAG(param, VOLVO_FLAG_SPA);
  safety_setup.volvo_flexray_box = GET_FLAG(param, VOLVO_FLAG_FLEXRAY_BOX);
  safety_setup.volvo_flexray_record_only = GET_FLAG(param, VOLVO_FLAG_FLEXRAY_RECORD_ONLY);

  // Define allowed TX messages - very permissive
  static const CanMsg VOLVO_TX_MSGS[] = {
    {VOLVO_LCA_STEER, VOLVO_PARTY_BUS, 8, .check_relay = true},  // LCA steering command to party bus
    {VOLVO_PSCM, VOLVO_MAIN_BUS, 8, .check_relay = true},  // PSCM message sent to main bus (relay from party bus)
    {VOLVO_LCA_3, VOLVO_PARTY_BUS, 8, .check_relay = true},  // LCA_3 message sent to party bus
    {VOLVO_LCA_2, VOLVO_PARTY_BUS, 8, .check_relay = true},  // LCA_2 message sent to party bus (spoof PILOT_ASSIST_ENGAGED for PSCM)
    {VOLVO_LCA_4, VOLVO_PARTY_BUS, 8, .check_relay = true},  // LCA_4 message sent to party bus (spoof LCA_ENABLE for PA state)
    {VOLVO_LCA_5, VOLVO_PARTY_BUS, 8, .check_relay = true},  // LCA_5 message sent to party bus (wheel speeds + LCA signals)
    {VOLVO_LCA_6, VOLVO_PARTY_BUS, 8, .check_relay = true},  // LCA_6 message sent to party bus
    {VOLVO_LCA_7, VOLVO_PARTY_BUS, 8, .check_relay = true},  // LCA_7 message sent to party bus
    //{VOLVO_SPEED, VOLVO_PARTY_BUS, 8, .check_relay = true},  // SPEED message sent to main bus
    //{VOLVO_SPEED_2, VOLVO_PARTY_BUS, 8, .check_relay = true},  // SPEED_2 message sent to main bus
    //{VOLVO_0x1a, VOLVO_PARTY_BUS, 8, .check_relay = true},  // 0x1a message sent to main bus
    //{VOLVO_GEAR_POSITION, VOLVO_PARTY_BUS, 8, .check_relay = true},  // GEAR_POSITION message sent from main to party bus
    //{VOLVO_EGSM, VOLVO_MAIN_BUS, 8, .check_relay = true},  // EGSM message sent from party to main bus
    {VOLVO_PSCM_RELATED, VOLVO_MAIN_BUS, 8, .check_relay = true},  // PSCM_RELATED message sent to party bus
  };

  // the same, and the traffic to the FlexRay box
  static const CanMsg VOLVO_FLEXRAY_BOX_TX_MSGS[] = {
    {VOLVO_LCA_STEER, VOLVO_PARTY_BUS, 8, .check_relay = true},
    {VOLVO_PSCM, VOLVO_MAIN_BUS, 8, .check_relay = true},
    {VOLVO_LCA_3, VOLVO_PARTY_BUS, 8, .check_relay = true},
    {VOLVO_LCA_2, VOLVO_PARTY_BUS, 8, .check_relay = true},
    {VOLVO_LCA_4, VOLVO_PARTY_BUS, 8, .check_relay = true},
    {VOLVO_LCA_5, VOLVO_PARTY_BUS, 8, .check_relay = true},
    {VOLVO_LCA_6, VOLVO_PARTY_BUS, 8, .check_relay = true},
    {VOLVO_LCA_7, VOLVO_PARTY_BUS, 8, .check_relay = true},
    {VOLVO_PSCM_RELATED, VOLVO_MAIN_BUS, 8, .check_relay = true},
    {FLEXRAY_BOX_HOST_HEARTBEAT, VOLVO_PT_BUS, 12, .check_relay = false},
    {FLEXRAY_BOX_CMD, VOLVO_PT_BUS, 64, .check_relay = false},  // SUBSCRIBE only, see volvo_tx_hook
    // VolvoHeadlightLowering payloads, see volvo_headlight_payload_allowed
    {VOLVO_HEADLIGHT_PAYLOAD_ID, VOLVO_PT_BUS, 8, .check_relay = false},
    {VOLVO_HEADLIGHT_PAYLOAD_ID + 1U, VOLVO_PT_BUS, 8, .check_relay = false},
    {VOLVO_HEADLIGHT_PAYLOAD_ID + 2U, VOLVO_PT_BUS, 8, .check_relay = false},
    {VOLVO_HEADLIGHT_PAYLOAD_ID + 3U, VOLVO_PT_BUS, 8, .check_relay = false},
  };

  // Define RX checks - PT bus addresses depend on CMA vs SPA
  static const RxCheck volvo_rx_checks_cma[] = {
    {.msg = {{VOLVO_GEAR_POSITION, VOLVO_MAIN_BUS, 8, 40U, .ignore_checksum = true, .ignore_counter = true, .ignore_quality_flag = true}, { 0 }, { 0 }}},
    {.msg = {{VOLVO_LCA_2, VOLVO_MAIN_BUS, 8, 50U, .ignore_checksum = true, .ignore_counter = true, .ignore_quality_flag = true}, { 0 }, { 0 }}},
    {.msg = {{VOLVO_LCA_4, VOLVO_MAIN_BUS, 8, 29U, .ignore_checksum = true, .ignore_counter = true, .ignore_quality_flag = true}, { 0 }, { 0 }}},
    {.msg = {{VOLVO_LCA_6, VOLVO_MAIN_BUS, 8, 25U, .ignore_checksum = true, .ignore_counter = true, .ignore_quality_flag = true}, { 0 }, { 0 }}},
    {.msg = {{VOLVO_LCA_7, VOLVO_MAIN_BUS, 8, 29U, .ignore_checksum = true, .ignore_counter = true, .ignore_quality_flag = true}, { 0 }, { 0 }}},
    {.msg = {{VOLVO_SAS, VOLVO_PARTY_BUS, 8, 100U, .ignore_checksum = true, .ignore_counter = true, .ignore_quality_flag = true}, { 0 }, { 0 }}},
    {.msg = {{VOLVO_PSCM, VOLVO_PARTY_BUS, 8, 100U, .ignore_checksum = true, .ignore_counter = true, .ignore_quality_flag = true}, { 0 }, { 0 }}},
    {.msg = {{VOLVO_DRIVER_INPUT, VOLVO_PARTY_BUS, 8, 100U, .ignore_checksum = true, .ignore_counter = true, .ignore_quality_flag = true}, { 0 }, { 0 }}},
    {.msg = {{VOLVO_CMA_ECM_1, VOLVO_PT_BUS, 8, 17U, .ignore_checksum = true, .ignore_counter = true, .ignore_quality_flag = true}, { 0 }, { 0 }}},
    {.msg = {{VOLVO_LCA_STEER, VOLVO_MAIN_BUS, 8, 100U, .ignore_checksum = true, .ignore_counter = true, .ignore_quality_flag = true}, { 0 }, { 0 }}},
    {.msg = {{VOLVO_CMA_BUS1_CRUISE_CONTROL, VOLVO_PT_BUS, 8, 10U, .ignore_checksum = true, .ignore_counter = true, .ignore_quality_flag = true}, { 0 }, { 0 }}},
    {.msg = {{VOLVO_LCA_3, VOLVO_MAIN_BUS, 8, 67U, .ignore_checksum = true, .ignore_counter = true, .ignore_quality_flag = true}, { 0 }, { 0 }}},
    {.msg = {{VOLVO_LCA_5, VOLVO_MAIN_BUS, 8, 50U, .ignore_checksum = true, .ignore_counter = true, .ignore_quality_flag = true}, { 0 }, { 0 }}},
    {.msg = {{VOLVO_SPEED, VOLVO_MAIN_BUS, 8, 50U, .ignore_checksum = true, .ignore_counter = true, .ignore_quality_flag = true}, { 0 }, { 0 }}},
    {.msg = {{VOLVO_SPEED_2, VOLVO_MAIN_BUS, 8, 50U, .ignore_checksum = true, .ignore_counter = true, .ignore_quality_flag = true}, { 0 }, { 0 }}},
    {.msg = {{VOLVO_EGSM, VOLVO_PARTY_BUS, 8, 100U, .ignore_checksum = true, .ignore_counter = true, .ignore_quality_flag = true}, { 0 }, { 0 }}},
    {.msg = {{VOLVO_PSCM_RELATED, VOLVO_PARTY_BUS, 8, 100U, .ignore_checksum = true, .ignore_counter = true, .ignore_quality_flag = true}, { 0 }, { 0 }}},
  };

  static const RxCheck volvo_rx_checks_spa[] = {
    {.msg = {{VOLVO_GEAR_POSITION, VOLVO_MAIN_BUS, 8, 40U, .ignore_checksum = true, .ignore_counter = true, .ignore_quality_flag = true}, { 0 }, { 0 }}},
    {.msg = {{VOLVO_LCA_2, VOLVO_MAIN_BUS, 8, 50U, .ignore_checksum = true, .ignore_counter = true, .ignore_quality_flag = true}, { 0 }, { 0 }}},
    {.msg = {{VOLVO_LCA_4, VOLVO_MAIN_BUS, 8, 29U, .ignore_checksum = true, .ignore_counter = true, .ignore_quality_flag = true}, { 0 }, { 0 }}},
    {.msg = {{VOLVO_LCA_6, VOLVO_MAIN_BUS, 8, 25U, .ignore_checksum = true, .ignore_counter = true, .ignore_quality_flag = true}, { 0 }, { 0 }}},
    {.msg = {{VOLVO_LCA_7, VOLVO_MAIN_BUS, 8, 29U, .ignore_checksum = true, .ignore_counter = true, .ignore_quality_flag = true}, { 0 }, { 0 }}},
    {.msg = {{VOLVO_SAS, VOLVO_PARTY_BUS, 8, 100U, .ignore_checksum = true, .ignore_counter = true, .ignore_quality_flag = true}, { 0 }, { 0 }}},
    {.msg = {{VOLVO_PSCM, VOLVO_PARTY_BUS, 8, 100U, .ignore_checksum = true, .ignore_counter = true, .ignore_quality_flag = true}, { 0 }, { 0 }}},
    {.msg = {{VOLVO_DRIVER_INPUT, VOLVO_PARTY_BUS, 8, 100U, .ignore_checksum = true, .ignore_counter = true, .ignore_quality_flag = true}, { 0 }, { 0 }}},
    {.msg = {{VOLVO_SPA_ECM_1, VOLVO_PT_BUS, 8, 100U, .ignore_checksum = true, .ignore_counter = true, .ignore_quality_flag = true}, { 0 }, { 0 }}},
    {.msg = {{VOLVO_LCA_STEER, VOLVO_MAIN_BUS, 8, 100U, .ignore_checksum = true, .ignore_counter = true, .ignore_quality_flag = true}, { 0 }, { 0 }}},
    {.msg = {{VOLVO_SPA_BUS1_CRUISE_CONTROL, VOLVO_PT_BUS, 8, 10U, .ignore_checksum = true, .ignore_counter = true, .ignore_quality_flag = true}, { 0 }, { 0 }}},
    {.msg = {{VOLVO_LCA_3, VOLVO_MAIN_BUS, 8, 67U, .ignore_checksum = true, .ignore_counter = true, .ignore_quality_flag = true}, { 0 }, { 0 }}},
    {.msg = {{VOLVO_LCA_5, VOLVO_MAIN_BUS, 8, 50U, .ignore_checksum = true, .ignore_counter = true, .ignore_quality_flag = true}, { 0 }, { 0 }}},
    {.msg = {{VOLVO_SPEED, VOLVO_MAIN_BUS, 8, 50U, .ignore_checksum = true, .ignore_counter = true, .ignore_quality_flag = true}, { 0 }, { 0 }}},
    {.msg = {{VOLVO_SPEED_2, VOLVO_MAIN_BUS, 8, 50U, .ignore_checksum = true, .ignore_counter = true, .ignore_quality_flag = true}, { 0 }, { 0 }}},
    {.msg = {{VOLVO_EGSM, VOLVO_PARTY_BUS, 8, 100U, .ignore_checksum = true, .ignore_counter = true, .ignore_quality_flag = true}, { 0 }, { 0 }}},
    {.msg = {{VOLVO_PSCM_RELATED, VOLVO_PARTY_BUS, 8, 100U, .ignore_checksum = true, .ignore_counter = true, .ignore_quality_flag = true}, { 0 }, { 0 }}},
  };

  // neither platform's PT bus messages, see volvo_rx_unchecked_hook
  static const RxCheck volvo_rx_checks_flexray_box[] = {
    {.msg = {{VOLVO_GEAR_POSITION, VOLVO_MAIN_BUS, 8, 40U, .ignore_checksum = true, .ignore_counter = true, .ignore_quality_flag = true}, { 0 }, { 0 }}},
    {.msg = {{VOLVO_LCA_2, VOLVO_MAIN_BUS, 8, 50U, .ignore_checksum = true, .ignore_counter = true, .ignore_quality_flag = true}, { 0 }, { 0 }}},
    {.msg = {{VOLVO_LCA_4, VOLVO_MAIN_BUS, 8, 29U, .ignore_checksum = true, .ignore_counter = true, .ignore_quality_flag = true}, { 0 }, { 0 }}},
    {.msg = {{VOLVO_LCA_6, VOLVO_MAIN_BUS, 8, 25U, .ignore_checksum = true, .ignore_counter = true, .ignore_quality_flag = true}, { 0 }, { 0 }}},
    {.msg = {{VOLVO_LCA_7, VOLVO_MAIN_BUS, 8, 29U, .ignore_checksum = true, .ignore_counter = true, .ignore_quality_flag = true}, { 0 }, { 0 }}},
    {.msg = {{VOLVO_SAS, VOLVO_PARTY_BUS, 8, 100U, .ignore_checksum = true, .ignore_counter = true, .ignore_quality_flag = true}, { 0 }, { 0 }}},
    {.msg = {{VOLVO_PSCM, VOLVO_PARTY_BUS, 8, 100U, .ignore_checksum = true, .ignore_counter = true, .ignore_quality_flag = true}, { 0 }, { 0 }}},
    {.msg = {{VOLVO_DRIVER_INPUT, VOLVO_PARTY_BUS, 8, 100U, .ignore_checksum = true, .ignore_counter = true, .ignore_quality_flag = true}, { 0 }, { 0 }}},
    {.msg = {{VOLVO_LCA_STEER, VOLVO_MAIN_BUS, 8, 100U, .ignore_checksum = true, .ignore_counter = true, .ignore_quality_flag = true}, { 0 }, { 0 }}},
    {.msg = {{VOLVO_LCA_3, VOLVO_MAIN_BUS, 8, 67U, .ignore_checksum = true, .ignore_counter = true, .ignore_quality_flag = true}, { 0 }, { 0 }}},
    {.msg = {{VOLVO_LCA_5, VOLVO_MAIN_BUS, 8, 50U, .ignore_checksum = true, .ignore_counter = true, .ignore_quality_flag = true}, { 0 }, { 0 }}},
    {.msg = {{VOLVO_SPEED, VOLVO_MAIN_BUS, 8, 50U, .ignore_checksum = true, .ignore_counter = true, .ignore_quality_flag = true}, { 0 }, { 0 }}},
    {.msg = {{VOLVO_SPEED_2, VOLVO_MAIN_BUS, 8, 50U, .ignore_checksum = true, .ignore_counter = true, .ignore_quality_flag = true}, { 0 }, { 0 }}},
    {.msg = {{VOLVO_EGSM, VOLVO_PARTY_BUS, 8, 100U, .ignore_checksum = true, .ignore_counter = true, .ignore_quality_flag = true}, { 0 }, { 0 }}},
    {.msg = {{VOLVO_PSCM_RELATED, VOLVO_PARTY_BUS, 8, 100U, .ignore_checksum = true, .ignore_counter = true, .ignore_quality_flag = true}, { 0 }, { 0 }}},
  };

  safety_config ret;
  if (safety_setup.volvo_flexray_box) {
    ret = BUILD_SAFETY_CFG(volvo_rx_checks_flexray_box, VOLVO_FLEXRAY_BOX_TX_MSGS);
  } else if (safety_setup.volvo_spa) {
    ret = BUILD_SAFETY_CFG(volvo_rx_checks_spa, VOLVO_TX_MSGS);
  } else {
    ret = BUILD_SAFETY_CFG(volvo_rx_checks_cma, VOLVO_TX_MSGS);
  }
  return ret;
}

const safety_hooks volvo_hooks = {
  .init = volvo_init,
  .rx = volvo_rx_hook,
  .tx = volvo_tx_hook,
  .rx_unchecked = volvo_rx_unchecked_hook,
  // No custom fwd hook - stock LCA always blocked by .check_relay = true
};
