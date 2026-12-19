/*
 * Non-blocking DJI FPV RC3 GFSK frame reader (/dev/slave_nrf52810_rx).
 *
 * SPDX-License-Identifier: GPL-2.0-or-later
 */
#include "rc3_input.h"

#include <errno.h>
#include <fcntl.h>
#include <stdlib.h>
#include <string.h>
#include <unistd.h>

#define RC3_DEV_PATH  "/dev/slave_nrf52810_rx"
#define RC3_SLOT_SIZE 4096u
#define RC3_FRAME_LEN 20u
#define RC3_FRAME_SOF 0x96u
#define RC3_BUF_CAP   (RC3_SLOT_SIZE * 4u)

static int         g_rc3_fd = -1;
static uint8_t    *g_rc3_buf = NULL;
static size_t      g_rc3_len = 0;
static rc3_state_t g_rc3_state;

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
