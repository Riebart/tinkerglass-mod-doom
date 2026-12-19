/*
 * Non-blocking DJI FPV RC3 GFSK frame reader and Doom input mapper.
 * Protocol decoded from 20-byte 0x96 0x14 frames (see Riebart/dji-fpv-rc-3).
 *
 * SPDX-License-Identifier: GPL-2.0-or-later
 */
#ifndef RC3_INPUT_H
#define RC3_INPUT_H

#include <stdint.h>

#define RC3_CENTER           1024
#define RC3_STICK_SPAN       660
#define RC3_DEADZONE         120
#define RC3_YAW_DEADZONE     80
#define RC3_WHEEL_THRESH     180
#define RC3_WHEEL_REARM      80
#define RC3_WHEEL_REPEAT_MS  280
#define RC3_LSHOULDER_DBL_MS 350
#define RC3_TIMEOUT_MS       250
#define RC3_YAW_RATE_DPS     140.0f

typedef void (*rc3_key_cb_t)(int down, unsigned char key);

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

typedef struct {
    unsigned char up;
    unsigned char down;
    unsigned char strafe_l;
    unsigned char strafe_r;
    unsigned char fire;
    unsigned char use;
    unsigned char prev_weapon;
    unsigned char next_weapon;
} rc3_keymap_t;

/* Monotonic timestamp in milliseconds for rc3_poll() / rc3_step(). */
int64_t rc3_now_ms(void);

/* Open /dev/slave_nrf52810_rx non-blocking. Returns 0 on success, -1 if unavailable. */
int rc3_open(void);

/* Close the device and free internal buffers. */
void rc3_close(void);

/* Drain pending frames and update *out. Returns 1 if state is fresh, 0 if timed out/closed. */
int rc3_poll(rc3_state_t *out, int64_t now_ms);

/* Release any Doom keys currently held by RC3 (call on pause or exit). */
void rc3_release_all(rc3_key_cb_t emit_key);

/* Reset integrated yaw angle (call on recenter or mode switch). */
void rc3_reset_yaw(void);

/*
 * Poll RC3 and emit Doom movement/action keys + optional yaw-look integration.
 * - yaw_mode: 1 when LOOK_RC3 is active (integrates yaw into *yaw_delta_out).
 * - sens_scale: sensitivity multiplier (e.g. g_sens / 5.0f).
 * - jump_req: set to 1 on double-tap of left shoulder.
 */
void rc3_step(
    int64_t now_ms,
    int yaw_mode,
    float sens_scale,
    const rc3_keymap_t *km,
    rc3_key_cb_t emit_key,
    float *yaw_delta_out,
    int *jump_req
);

#endif
