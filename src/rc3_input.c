/*
 * Non-blocking DJI FPV RC3 GFSK frame reader and Doom input mapper.
 *
 * SPDX-License-Identifier: GPL-2.0-or-later
 */
#include "rc3_input.h"

#include <errno.h>
#include <fcntl.h>
#include <stdlib.h>
#include <string.h>
#include <time.h>
#include <unistd.h>

#define RC3_DEV_PATH  "/dev/slave_nrf52810_rx"
#define RC3_SLOT_SIZE 4096u
#define RC3_FRAME_LEN 20u
#define RC3_FRAME_SOF 0x96u
#define RC3_BUF_CAP   (RC3_SLOT_SIZE * 4u)

enum {
    RC3_K_UP = 0,
    RC3_K_DOWN,
    RC3_K_STRAFE_L,
    RC3_K_STRAFE_R,
    RC3_K_FIRE,
    RC3_K_USE,
    RC3_K_COUNT
};

static int           g_rc3_fd = -1;
static uint8_t      *g_rc3_buf = NULL;
static size_t        g_rc3_len = 0;
static rc3_state_t   g_rc3_state;

static int           g_rc3_held[RC3_K_COUNT];
static unsigned char g_rc3_held_code[RC3_K_COUNT];
static int           g_rc3_wheel_dir = 0;
static int64_t       g_rc3_wheel_at = 0;
static int           g_rc3_lsh_prev = 0;
static int64_t       g_rc3_lsh_last_at = 0;
static float         g_rc3_yaw_accum = 0.0f;
static int64_t       g_rc3_last_step_ms = 0;

int64_t rc3_now_ms(void) {
    struct timespec ts;
    clock_gettime(CLOCK_MONOTONIC, &ts);
    return (int64_t)ts.tv_sec * 1000 + ts.tv_nsec / 1000000;
}

static uint32_t rc3_bits_lsb(const uint8_t *buf, unsigned start, unsigned width) {
    uint32_t val = 0;
    for (unsigned i = 0; i < width; i++) {
        unsigned pos = start + i;
        if ((buf[pos >> 3] >> (pos & 7)) & 1u) {
            val |= 1u << i;
        }
    }
    return val;
}

static uint8_t rc3_calc_checksum(const uint8_t *frame) {
    uint32_t sum = 0;
    for (size_t i = 4; i < RC3_FRAME_LEN; i++) {
        sum += frame[i];
    }
    return (uint8_t)(sum & 0xFFu);
}

static void rc3_process_buffer(int64_t now_ms) {
    size_t i = 0;
    while (i + RC3_FRAME_LEN <= g_rc3_len) {
        if (g_rc3_buf[i] != RC3_FRAME_SOF || g_rc3_buf[i + 1] != RC3_FRAME_LEN) {
            i++;
            continue;
        }

        const uint8_t *fr = g_rc3_buf + i;
        if (rc3_calc_checksum(fr) != fr[3]) {
            i++;
            continue;
        }

        const uint8_t *payload = fr + 4;
        uint8_t sw = fr[19];

        g_rc3_state.valid      = 1;
        g_rc3_state.seq++;
        g_rc3_state.last_rx_ms = now_ms;
        g_rc3_state.roll       = rc3_bits_lsb(payload, 32, 11);
        g_rc3_state.pitch      = rc3_bits_lsb(payload, 43, 11);
        g_rc3_state.throttle   = rc3_bits_lsb(payload, 54, 11);
        g_rc3_state.yaw        = rc3_bits_lsb(payload, 65, 11);
        g_rc3_state.wheel      = rc3_bits_lsb(payload, 76, 11);
        g_rc3_state.r_3pos_raw = (uint8_t)(fr[18] & 0x0Cu);
        g_rc3_state.r_shoulder = (uint8_t)((sw & 0x01u) ? 1u : 0u);
        g_rc3_state.l_3pos     = (uint8_t)((sw & 0x0Cu) >> 2);
        g_rc3_state.l_shoulder = (uint8_t)((sw & 0x10u) ? 1u : 0u);

        i += RC3_FRAME_LEN;
    }

    if (i > 0 && i < g_rc3_len) {
        memmove(g_rc3_buf, g_rc3_buf + i, g_rc3_len - i);
        g_rc3_len -= i;
    } else if (i == g_rc3_len) {
        g_rc3_len = 0;
    }
}

static void rc3_set_key(int slot, unsigned char code, int want_down, rc3_key_cb_t emit_key) {
    if (g_rc3_held[slot] == want_down) return;
    g_rc3_held[slot] = want_down;
    g_rc3_held_code[slot] = code;
    if (emit_key) emit_key(want_down, code);
}

int rc3_open(void) {
    if (g_rc3_fd >= 0) return 0;

    int fd = open(RC3_DEV_PATH, O_RDONLY | O_NONBLOCK);
    if (fd < 0) return -1;

    uint8_t *buf = (uint8_t *)malloc(RC3_BUF_CAP);
    if (!buf) {
        close(fd);
        return -1;
    }

    g_rc3_fd = fd;
    g_rc3_buf = buf;
    g_rc3_len = 0;
    memset(&g_rc3_state, 0, sizeof g_rc3_state);
    memset(g_rc3_held, 0, sizeof g_rc3_held);
    g_rc3_wheel_dir = 0;
    g_rc3_lsh_prev = 0;
    g_rc3_yaw_accum = 0.0f;
    g_rc3_last_step_ms = 0;
    return 0;
}

void rc3_close(void) {
    if (g_rc3_fd >= 0) {
        close(g_rc3_fd);
        g_rc3_fd = -1;
    }
    free(g_rc3_buf);
    g_rc3_buf = NULL;
    g_rc3_len = 0;
    memset(&g_rc3_state, 0, sizeof g_rc3_state);
}

int rc3_poll(rc3_state_t *out, int64_t now_ms) {
    if (g_rc3_fd < 0 || !g_rc3_buf) {
        if (out) memset(out, 0, sizeof *out);
        return 0;
    }

    for (int iter = 0; iter < 8; iter++) {
        if (g_rc3_len == RC3_BUF_CAP) {
            memmove(g_rc3_buf, g_rc3_buf + (RC3_BUF_CAP - RC3_FRAME_LEN), RC3_FRAME_LEN);
            g_rc3_len = RC3_FRAME_LEN;
        }
        ssize_t n = read(g_rc3_fd, g_rc3_buf + g_rc3_len, RC3_BUF_CAP - g_rc3_len);
        if (n > 0) {
            g_rc3_len += (size_t)n;
            rc3_process_buffer(now_ms);
        } else if (n == 0) {
            break;
        } else {
            if (errno == EINTR) continue;
            if (errno == EAGAIN || errno == EWOULDBLOCK) break;
            rc3_close();
            if (out) memset(out, 0, sizeof *out);
            return 0;
        }
    }

    if (!g_rc3_state.valid || (now_ms - g_rc3_state.last_rx_ms) > RC3_TIMEOUT_MS) {
        if (out) memset(out, 0, sizeof *out);
        return 0;
    }

    if (out) *out = g_rc3_state;
    return 1;
}

void rc3_release_all(rc3_key_cb_t emit_key) {
    for (int i = 0; i < RC3_K_COUNT; i++) {
        if (g_rc3_held[i]) {
            g_rc3_held[i] = 0;
            if (emit_key) emit_key(0, g_rc3_held_code[i]);
        }
    }
    g_rc3_wheel_dir = 0;
    g_rc3_lsh_prev = 0;
}

void rc3_reset_yaw(void) {
    g_rc3_yaw_accum = 0.0f;
    g_rc3_last_step_ms = 0;
}

void rc3_step(
    int64_t now_ms,
    int yaw_mode,
    float sens_scale,
    const rc3_keymap_t *km,
    rc3_key_cb_t emit_key,
    float *yaw_delta_out,
    int *jump_req
) {
    rc3_state_t st;
    if (!rc3_poll(&st, now_ms)) {
        rc3_release_all(emit_key);
        g_rc3_last_step_ms = now_ms;
        return;
    }

    int roll_d  = (int)st.roll - RC3_CENTER;
    int pitch_d = (int)st.pitch - RC3_CENTER;
    int yaw_d   = (int)st.yaw - RC3_CENTER;
    int wheel_d = (int)st.wheel - RC3_CENTER;

    /* Movement: Roll = strafe left/right, Pitch = forward/back, Throttle = ignored */
    rc3_set_key(RC3_K_STRAFE_L, km->strafe_l, roll_d < -RC3_DEADZONE, emit_key);
    rc3_set_key(RC3_K_STRAFE_R, km->strafe_r, roll_d >  RC3_DEADZONE, emit_key);
    rc3_set_key(RC3_K_UP,       km->up,       pitch_d >  RC3_DEADZONE, emit_key);
    rc3_set_key(RC3_K_DOWN,     km->down,     pitch_d < -RC3_DEADZONE, emit_key);

    /* Right shoulder = Fire */
    rc3_set_key(RC3_K_FIRE, km->fire, st.r_shoulder != 0, emit_key);

    /* Left shoulder = Use (tap/hold), double-tap = Jump */
    int lsh = st.l_shoulder != 0;
    rc3_set_key(RC3_K_USE, km->use, lsh, emit_key);
    if (lsh && !g_rc3_lsh_prev) {
        if (jump_req && g_rc3_lsh_last_at > 0 && (now_ms - g_rc3_lsh_last_at) <= RC3_LSHOULDER_DBL_MS) {
            *jump_req = 1;
            g_rc3_lsh_last_at = 0;
        } else {
            g_rc3_lsh_last_at = now_ms;
        }
    }
    g_rc3_lsh_prev = lsh;

    /* Wheel = Prev / Next weapon with hysteresis + repeat cooldown */
    int wdir = 0;
    if (wheel_d > RC3_WHEEL_THRESH) wdir = 1;
    else if (wheel_d < -RC3_WHEEL_THRESH) wdir = -1;
    else if (wheel_d > -RC3_WHEEL_REARM && wheel_d < RC3_WHEEL_REARM) g_rc3_wheel_dir = 0;

    if (wdir != 0 && (wdir != g_rc3_wheel_dir || (now_ms - g_rc3_wheel_at) >= RC3_WHEEL_REPEAT_MS)) {
        unsigned char wkey = (wdir > 0) ? km->next_weapon : km->prev_weapon;
        if (emit_key) {
            emit_key(1, wkey);
            emit_key(0, wkey);
        }
        g_rc3_wheel_dir = wdir;
        g_rc3_wheel_at = now_ms;
    }

    /* Yaw look mode: integrate proportional turn rate into dg_yaw_delta */
    if (yaw_mode && yaw_delta_out) {
        float dt = 0.0f;
        if (g_rc3_last_step_ms > 0 && now_ms > g_rc3_last_step_ms) {
            dt = (float)(now_ms - g_rc3_last_step_ms) / 1000.0f;
            if (dt > 0.1f) dt = 0.1f;
        }
        int eff = 0;
        if (yaw_d > RC3_YAW_DEADZONE) eff = yaw_d - RC3_YAW_DEADZONE;
        else if (yaw_d < -RC3_YAW_DEADZONE) eff = yaw_d + RC3_YAW_DEADZONE;

        float norm = (float)eff / (float)(RC3_STICK_SPAN - RC3_YAW_DEADZONE);
        if (norm > 1.0f) norm = 1.0f;
        if (norm < -1.0f) norm = -1.0f;

        g_rc3_yaw_accum += norm * RC3_YAW_RATE_DPS * sens_scale * dt;
        *yaw_delta_out = g_rc3_yaw_accum;
    }

    g_rc3_last_step_ms = now_ms;
}
