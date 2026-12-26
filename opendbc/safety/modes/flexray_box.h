#pragma once

#include "opendbc/safety/declarations.h"

// FlexRay box <-> comma CAN-FD link, read only except for opt-in injection in a car port. The comma side is
// opendbc/car/flexray_box.py

#define FLEXRAY_BOX_HEARTBEAT       0x1FFFF000U
#define FLEXRAY_BOX_CMD             0x1FFFF010U
#define FLEXRAY_BOX_HOST_HEARTBEAT  0x1FFFF012U
#define FLEXRAY_BOX_HEARTBEAT_LEN   8U
#define FLEXRAY_BOX_PROTO_MAJOR     1U
// 1 Hz once the box hears the comma, tolerate two missed beats
#define FLEXRAY_BOX_HEARTBEAT_MAX_AGE_US 2500000U

// Forwarded frame ID: tag << 19 | source << 17 | frame_id << 6 | cycle
#define FLEXRAY_BOX_FWD_TAG_SINGLE  1U
#define FLEXRAY_BOX_SRC_ECU         1U
#define FLEXRAY_BOX_SRC_INJECTED    2U
#define FLEXRAY_BOX_CYCLE_MASK      0x3U

// The only commands allowed: what to forward, two queries, and the link rate (2 or 5 Mbit/s). The others make the box transmit on
// FlexRay, or change its relay or firmware
#define FLEXRAY_BOX_CMD_GET_STATUS     0x01U
#define FLEXRAY_BOX_CMD_SUBSCRIBE      0x05U
#define FLEXRAY_BOX_CMD_GET_INVENTORY  0x0BU
#define FLEXRAY_BOX_CMD_SET_DATA_RATE  0x08U
#define FLEXRAY_BOX_DATA_RATE_MAX      1U  // 5 Mbit/s
// injection, which a car port allows only for its own frames: see VolvoHeadlightLowering in volvo.h
#define FLEXRAY_BOX_CMD_INJECTOR_ENABLE    0x02U
#define FLEXRAY_BOX_CMD_CHANNEL_CONFIGURE  0x03U

// CRC-8/SAE-J1850: poly 0x1D, init 0xFF, xorout 0xFF, not reflected
static uint8_t flexray_box_crc8(const uint8_t *dat, unsigned int len) {
  uint8_t crc = 0xFFU;
  for (unsigned int i = 0U; i < len; i++) {
    crc ^= dat[i];
    for (int bit = 0; bit < 8; bit++) {
      const uint8_t poly = ((crc & 0x80U) != 0U) ? 0x1DU : 0U;
      crc = (uint8_t)(crc << 1U) ^ poly;
    }
  }
  return crc ^ 0xFFU;
}

// Only a well-formed heartbeat of a box that speaks this protocol counts
static void flexray_box_heartbeat_rx(const CANPacket_t *msg) {
  if ((msg->addr == FLEXRAY_BOX_HEARTBEAT) && (GET_LEN(msg) == FLEXRAY_BOX_HEARTBEAT_LEN) &&
      ((msg->data[0] >> 4U) == FLEXRAY_BOX_PROTO_MAJOR) && (flexray_box_crc8(msg->data, 7U) == msg->data[7])) {
    safety.flexray_box_heartbeat_seen = true;
    safety.flexray_box_heartbeat_ts = safety_ts;
  }
}

static bool flexray_box_alive(void) {
  return safety.flexray_box_heartbeat_seen &&
         (safety_get_ts_elapsed(safety_ts, safety.flexray_box_heartbeat_ts) <= FLEXRAY_BOX_HEARTBEAT_MAX_AGE_US);
}

// A forwarded FlexRay frame as received on the bus, not the box's own injected copy. Only every 4th cycle, the one the
// comma routes: the other cycles are for the log, and a frame can carry other signals in them
static bool flexray_box_is_frame(const CANPacket_t *msg, uint32_t frame_id, uint32_t len) {
  const uint32_t addr = msg->addr;
  return ((addr >> 19U) == FLEXRAY_BOX_FWD_TAG_SINGLE) && (((addr >> 17U) & 0x3U) != FLEXRAY_BOX_SRC_INJECTED) &&
         (((addr >> 6U) & 0x7FFU) == frame_id) && ((addr & FLEXRAY_BOX_CYCLE_MASK) == 0U) && (GET_LEN(msg) == len);
}

// CMD: [protocol version][cmd][seq][len][args...]
static bool flexray_box_cmd_allowed(const CANPacket_t *msg) {
  const uint8_t cmd = msg->data[1];
  const bool data_rate = (cmd == FLEXRAY_BOX_CMD_SET_DATA_RATE) && (msg->data[3] >= 1U) && (msg->data[4] <= FLEXRAY_BOX_DATA_RATE_MAX);
  return ((msg->data[0] >> 4U) == FLEXRAY_BOX_PROTO_MAJOR) &&
         ((cmd == FLEXRAY_BOX_CMD_GET_STATUS) || (cmd == FLEXRAY_BOX_CMD_SUBSCRIBE) || (cmd == FLEXRAY_BOX_CMD_GET_INVENTORY) || data_rate);
}
