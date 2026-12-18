// Copyright 2026, Patrick Carey
// SPDX-License-Identifier: BSL-1.0
//
// The RayNeo Air glasses' USB HID protocol, for the open-source RayNeo backend (src/devices/rayneo_oss.c).
//
// Frames are 64 bytes, little-endian.
//   to the glasses:   [0] 0x66, [1] command, [2] value, payload from [3]
//   from the glasses: [0] 0x99, [1] type
//     type 0x65, a sensor sample (500 per second on the Air 3s):
//       accelerometer f32[3] at 4 (m/s^2), gyroscope f32[3] at 16 (deg/s), temperature f32 at 28,
//       magnetometer x f32 at 32, y f32 at 36, z f32 at 52, device tick u32 at 40 (100 us steps)
//     type 0xC8, a command answer: tick u32 at 4, value u8 at 8. Value 0 answers the device-info request:
//       board id u8 at 21, build date char[12] at 24, display rate u8 at 40 (fps), side by side u8 at 43 (1 = 3D);
//       any other value is a notice (a button, sleep, wake, a command taken)
// The sample's axes: x right, y up, z back (EUS).
#pragma once

#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>

#define RO_FRAME_LEN 64
#define RO_IN_MAGIC 0x99
#define RO_OUT_MAGIC 0x66
#define RO_TYPE_SAMPLE 0x65
#define RO_TYPE_ANSWER 0xC8

#define RO_CMD_DEVICE_INFO 0x00
#define RO_CMD_SENSORS_ON 0x01
#define RO_CMD_SENSORS_OFF 0x02
#define RO_CMD_DISPLAY_3D 0x06
#define RO_CMD_DISPLAY_2D 0x07

// one device tick, in ns
#define RO_TICK_NS 100000ull

typedef enum { RO_FRAME_OTHER = 0, RO_FRAME_SAMPLE, RO_FRAME_INFO, RO_FRAME_NOTICE } ro_frame_kind;

typedef struct {
    float acc[3];      // m/s^2
    float gyro_dps[3]; // deg/s
    float mag[3];
    float temperature;
    uint32_t tick;
} ro_sample;

typedef struct {
    uint32_t tick;
    uint8_t board_id;
    char date[13];
    uint8_t fps;
    uint8_t side_by_side;
} ro_info;

typedef struct {
    ro_frame_kind kind;
    ro_sample sample; // RO_FRAME_SAMPLE
    ro_info info;     // RO_FRAME_INFO
    uint8_t notice;   // RO_FRAME_NOTICE: the answer's value
} ro_frame;

// what a frame from the glasses holds; RO_FRAME_OTHER for anything short, foreign or unknown
ro_frame_kind ro_parse(const uint8_t *buf, size_t len, ro_frame *out);

// a command frame to the glasses
void ro_build_command(uint8_t command, uint8_t value, uint8_t out[RO_FRAME_LEN]);

// deg/s to rad/s, the unit the filter takes
void ro_gyro_rad(const float dps[3], float rad[3]);

// The device tick (32 bits, wraps after about 5 days) as a 64-bit monotonic time in ns. A tick far below the last
// one is a wrap; a tick a little below it (reordering) keeps the last time, so time never goes back.
typedef struct {
    bool started;
    uint32_t last_tick;
    uint64_t wraps;
    uint64_t last_ns;
} ro_clock;
uint64_t ro_clock_ns(ro_clock *clock, uint32_t tick);

