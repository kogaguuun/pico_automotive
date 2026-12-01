#pragma once
#include <stdint.h>

/*
 * Steering node BLE packet (sender: XIAO nRF52840 Sense -> receiver: Pico 2 W).
 * Shared communication format: both projects include this header from
 * firmware/common/ (see docs/steering-node-design.md).
 * Fixed 12-byte binary payload, sent by Notify.
 */
struct SteerPacket {          /* 12 bytes */
  int32_t  angle_cdeg;        /* steering angle x100 (centre = 0, right turn +) */
  int16_t  rate_cdeg_s;       /* angular rate x100 */
  uint16_t seq;               /* sequence number for loss detection */
  uint8_t  battery_pct;       /* LiPo charge % */
  uint8_t  flags;             /* see STEER_FLAG_* below */
  uint8_t  reserved[2];
};

#define STEER_FLAG_AXIS_CALIBRATED  0x01  /* bit0: steering axis calibrated */
#define STEER_FLAG_STILL            0x02  /* bit1: node is still */
#define STEER_FLAG_CENTRE_LEARNED   0x04  /* bit2: centre learned */

/* Commands written by the receiver to the command characteristic. */
#define STEER_CMD_CENTRE_ZERO       0x01  /* set current angle as centre */
#define STEER_CMD_AXIS_CALIBRATION  0x02  /* start axis calibration */
