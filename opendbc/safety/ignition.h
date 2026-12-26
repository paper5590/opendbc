#ifndef SAFETY_IGNITION_H
#define SAFETY_IGNITION_H

#include <stdbool.h>
#include <stdint.h>

#include "opendbc/safety/can.h"
#include "opendbc/safety/helpers.h"

// read and reset by panda's firmware
extern bool ignition_can;
extern uint32_t ignition_can_cnt;
void ignition_can_reset(void);
void ignition_can_hook(const CANPacket_t *msg);

// the counters are at most 4 bits, so this marks that no previous counter was seen
#define IGNITION_NO_COUNTER 0xFFU

bool ignition_can = false;
uint32_t ignition_can_cnt = 0U;

// previous message counter per ignition message, IGNITION_NO_COUNTER if none was seen yet
static uint8_t prev_counter_rivian = IGNITION_NO_COUNTER;
static uint8_t prev_counter_tesla = IGNITION_NO_COUNTER;
static uint8_t prev_counter_vw_meb = IGNITION_NO_COUNTER;
static uint8_t prev_counter_psa[3] = {IGNITION_NO_COUNTER, IGNITION_NO_COUNTER, IGNITION_NO_COUNTER};

// Volvo: the last power state from 0x150 (VOLVO_POWER_UNKNOWN before the first frame), and whether the power steering
// is on (0x16), as in comfort mode kept on with nobody in the seat, which 0x150 reports as only awake
#define VOLVO_POWER_UNKNOWN 0xFFU
#define VOLVO_POWER_AWAKE 1U
#define VOLVO_POWER_ON 3U
#define VOLVO_ACTIVE_MAX_AGE 10U  // 0x150 frames (1 s) without a 0x16 frame before the steering counts as off
static uint8_t volvo_power = VOLVO_POWER_UNKNOWN;
static bool volvo_active = false;
static uint8_t volvo_active_age = 0U;

void ignition_can_reset(void) {
  ignition_can = false;
  ignition_can_cnt = 0U;
  prev_counter_rivian = IGNITION_NO_COUNTER;
  prev_counter_tesla = IGNITION_NO_COUNTER;
  prev_counter_vw_meb = IGNITION_NO_COUNTER;
  for (int i = 0; i < 3; i++) {
    prev_counter_psa[i] = IGNITION_NO_COUNTER;
  }
  volvo_power = VOLVO_POWER_UNKNOWN;
  volvo_active = false;
  volvo_active_age = 0U;
}

static bool volvo_ignition(void) {
  return (volvo_power == VOLVO_POWER_ON) || ((volvo_power == VOLVO_POWER_AWAKE) && volvo_active);
}

void ignition_can_hook(const CANPacket_t *msg) {
  // GM exception
  if (msg_matches(msg, 0x1F1U, 0U, 8U)) {
    // SystemPowerMode (2=Run, 3=Crank Request)
    ignition_can = GET_BIT(msg, 1U);
    ignition_can_cnt = 0U;
  }

  // Rivian R1S/T GEN1 exception
  if (msg_matches(msg, 0x152U, 0U, 8U)) {
    // 0x152 overlaps with Subaru pre-global which has this bit as the high beam
    uint8_t counter = msg->data[1] & 0xFU;  // max is only 14

    if ((prev_counter_rivian != IGNITION_NO_COUNTER) && (counter == ((prev_counter_rivian + 1U) % 15U))) {
      // VDM_OutputSignals->VDM_EpasPowerMode
      ignition_can = ((msg->data[7] >> 4U) & 0x3U) == 1U;  // VDM_EpasPowerMode_Drive_On=1
      ignition_can_cnt = 0U;
    }
    prev_counter_rivian = counter;
  }

  // Tesla Model 3/Y exception
  if (msg_matches(msg, 0x221U, 0U, 8U)) {
    // 0x221 overlaps with Rivian which has random data on byte 0
    uint8_t counter = msg->data[6] >> 4;

    if ((prev_counter_tesla != IGNITION_NO_COUNTER) && (counter == ((prev_counter_tesla + 1U) % 16U))) {
      // VCFRONT_LVPowerState->VCFRONT_vehiclePowerState
      uint8_t power_state = (msg->data[0] >> 5U) & 0x3U;
      ignition_can = power_state == 0x3U;  // VEHICLE_POWER_STATE_DRIVE=3
      ignition_can_cnt = 0U;
    }
    prev_counter_tesla = counter;
  }

  // Mazda exception
  if (msg_matches(msg, 0x9EU, 0U, 8U)) {
    ignition_can = (msg->data[0] >> 5) == 0x6U;
    ignition_can_cnt = 0U;
  }

  // Volkswagen MEB exception
  if (msg_matches(msg, 0x3C0U, 0U, 4U)) {
    uint8_t counter = msg->data[1] & 0xFU;

    if ((prev_counter_vw_meb != IGNITION_NO_COUNTER) && (counter == ((prev_counter_vw_meb + 1U) % 16U))) {
      // Klemmen_Status_01->ZAS_Kl_15
      ignition_can = GET_BIT(msg, 17U);
      ignition_can_cnt = 0U;
    }
    prev_counter_vw_meb = counter;
  }

  // PSA exception, the BSI is on bus 2 and only reaches bus 0 while the relay is open
  if (msg_matches(msg, 0x432U, 0U, 8U) || msg_matches(msg, 0x432U, 2U, 8U)) {
    uint8_t counter = msg->data[1] & 0xFU;

    if ((prev_counter_psa[msg->bus] != IGNITION_NO_COUNTER) && (counter == ((prev_counter_psa[msg->bus] + 1U) % 16U))) {
      // IS_DAT_BSI_432->ETAT_PRINCIP_SEV (0=stop, 1=ignition on, 2=cranking)
      ignition_can = (msg->data[6] & 0x3U) != 0U;
      ignition_can_cnt = 0U;
    }
    prev_counter_psa[msg->bus] = counter;
  }

  // Volvo exception: 0x150 carries the car's power state (IGN_DRAFT, byte 0 bits 5-4: 0=going to sleep,
  // 1=awake but not on, e.g. woken by a diagnostic interface, 3=on). It has no counter, and 0x150 is used by
  // other cars, so only the exact Volvo frames are read: one of three byte 0 values, the other bytes zero
  if (msg_matches(msg, 0x150U, 0U, 8U)) {
    const uint8_t b0 = msg->data[0];
    const bool volvo_frame = ((b0 == 0x94U) || (b0 == 0xB4U) || (b0 == 0xCCU)) &&
                             ((msg->data[1] | msg->data[2] | msg->data[3] | msg->data[4] |
                               msg->data[5] | msg->data[6] | msg->data[7]) == 0U);
    if (volvo_frame) {
      volvo_power = (b0 >> 4U) & 0x3U;
      if (volvo_active_age < VOLVO_ACTIVE_MAX_AGE) {
        volvo_active_age++;
      } else {
        volvo_active = false;
      }
      ignition_can = volvo_ignition();
      ignition_can_cnt = 0U;
    }
  }

  // Volvo: the power steering module's 0x16 byte 2 bit 0 is 1 while it's on, 0 while the car is only awake. In comfort
  // mode kept on with the key (lock, unlock, brake and hazard button) the car is on, power steering too, but 0x150
  // says awake, as with a diagnostic interface and the car off. Read only once 0x150 said the car is awake or on,
  // since other cars use 0x16 too. On bus 0 or 2: onroad the relay opens, and 0x16 is then only on bus 2
  const bool volvo_steering_msg = msg_matches(msg, 0x16U, 0U, 8U) || msg_matches(msg, 0x16U, 2U, 8U);
  if (volvo_steering_msg && ((volvo_power == VOLVO_POWER_AWAKE) || (volvo_power == VOLVO_POWER_ON))) {
    volvo_active = (msg->data[2] & 0x1U) != 0U;
    volvo_active_age = 0U;
    ignition_can = volvo_ignition();
    ignition_can_cnt = 0U;
  }
}

#endif  // SAFETY_IGNITION_H
