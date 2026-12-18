// Copyright 2026, Patrick Carey
// SPDX-License-Identifier: BSL-1.0
//
// The RayNeo Air glasses' USB HID protocol; see include/devices/rayneo_oss_proto.h.
// Part of PenguinLens's RayNeo core, under BSL-1.0 (LICENSE).
#include "devices/rayneo_oss_proto.h"


#include <string.h>

static float rd_f32(const uint8_t *b, size_t off) {
    float f;
    memcpy(&f, b + off, sizeof f);
    return f;
}

static uint32_t rd_u32(const uint8_t *b, size_t off) {
    return (uint32_t)b[off] | ((uint32_t)b[off + 1] << 8) | ((uint32_t)b[off + 2] << 16) | ((uint32_t)b[off + 3] << 24);
}

ro_frame_kind ro_parse(const uint8_t *buf, size_t len, ro_frame *out) {
    memset(out, 0, sizeof *out);
    out->kind = RO_FRAME_OTHER;
    if (!buf || len < RO_FRAME_LEN || buf[0] != RO_IN_MAGIC) return RO_FRAME_OTHER;
    if (buf[1] == RO_TYPE_SAMPLE) {
        ro_sample *s = &out->sample;
        for (int i = 0; i < 3; i++) {
            s->acc[i] = rd_f32(buf, 4 + 4 * (size_t)i);
            s->gyro_dps[i] = rd_f32(buf, 16 + 4 * (size_t)i);
        }
        s->temperature = rd_f32(buf, 28);
        s->mag[0] = rd_f32(buf, 32);
        s->mag[1] = rd_f32(buf, 36);
        s->mag[2] = rd_f32(buf, 52);
        s->tick = rd_u32(buf, 40);
        out->kind = RO_FRAME_SAMPLE;
    } else if (buf[1] == RO_TYPE_ANSWER) {
        const uint8_t value = buf[8];
        if (value == RO_CMD_DEVICE_INFO) {
            ro_info *d = &out->info;
            d->tick = rd_u32(buf, 4);
            d->board_id = buf[21];
            memcpy(d->date, buf + 24, 12);
            d->date[12] = '\0';
            d->fps = buf[40];
            d->side_by_side = buf[43];
            out->kind = RO_FRAME_INFO;
        } else {
            out->notice = value;
            out->kind = RO_FRAME_NOTICE;
        }
    }
    return out->kind;
}

void ro_build_command(uint8_t command, uint8_t value, uint8_t out[RO_FRAME_LEN]) {
    memset(out, 0, RO_FRAME_LEN);
    out[0] = RO_OUT_MAGIC;
    out[1] = command;
    out[2] = value;
}

void ro_gyro_rad(const float dps[3], float rad[3]) {
    for (int i = 0; i < 3; i++) {
        rad[i] = dps[i] * 0.017453292519943295f;
    }
}

uint64_t ro_clock_ns(ro_clock *c, uint32_t tick) {
    if (!c->started) {
        c->started = true;
        c->last_tick = tick;
        c->wraps = 0;
        c->last_ns = (uint64_t)tick * RO_TICK_NS;
        return c->last_ns;
    }
    // more than half the range below the last tick: the counter wrapped
    if (tick < c->last_tick && c->last_tick - tick > 0x80000000u) c->wraps++;
    c->last_tick = tick;
    const uint64_t ns = ((c->wraps << 32) + tick) * RO_TICK_NS;
    if (ns > c->last_ns) c->last_ns = ns;
    return c->last_ns;
}
