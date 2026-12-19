/*
 * Non-blocking DJI FPV RC3 GFSK frame reader (/dev/slave_nrf52810_rx).
 * Protocol decoded from 20-byte 0x96 0x14 frames (see Riebart/dji-fpv-rc-3).
 *
 * SPDX-License-Identifier: GPL-2.0-or-later
 */
#ifndef RC3_INPUT_H
#define RC3_INPUT_H

#include <stdint.h>

#define RC3_CENTER       1024
#define RC3_STICK_SPAN   660
#define RC3_DEADZONE     120
#define RC3_YAW_DEADZONE 80
#define RC3_WHEEL_THRESH 180
#define RC3_WHEEL_REARM  80
#define RC3_TIMEOUT_MS   250

typedef struct {
    int      valid;
    uint64_t seq;
    int64_t  last_rx_ms;
    uint32_t roll;
    uint32_t pitch;
    uint32_t throttle;
    uint32_t yaw;
    uint32_t wheel;
    uint8_t  r_3pos_raw;
    uint8_t  r_shoulder;
    uint8_t  l_3pos;
    uint8_t  l_shoulder;
} rc3_state_t;

/* Open /dev/slave_nrf52810_rx non-blocking. Returns 0 on success, -1 if unavailable. */
int rc3_open(void);

/* Close the device and free internal buffers. */
void rc3_close(void);

/* Drain pending frames and update *out. Returns 1 if state is fresh, 0 if timed out/closed. */
int rc3_poll(rc3_state_t *out, int64_t now_ms);

#endif
