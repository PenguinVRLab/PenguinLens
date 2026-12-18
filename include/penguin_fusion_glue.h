// Copyright 2026, Patrick Carey
// SPDX-License-Identifier: BSL-1.0
//
// Where the orientation filter (include/penguin_fusion.h) meets its host: the pose that is published, and the
// full-rate log.
//
// Our filter's pose is always the one published.
//
// What the glasses do to their own gyroscope is undone before the filter sees it (include/penguin_selfzero.h), once it is
// seen that they do it. The environment PENGUIN_RAYNEO_DRIFT_FIX=off (or 0, no, false) switches that off: then the
// gyroscope is used as the glasses send it.
//
// The heading is held by the glasses' compass once it is seen to follow the gyroscope (include/penguin_compass.h);
// PENGUIN_RAYNEO_COMPASS=off switches that off: then the heading is the gyroscope's alone.
//
// Full-rate log, off unless enabled: environment PENGUIN_IMU_FULL=<file>, or the file <state dir>/imu_full.enable
// exists (then the log is <state dir>/imu_full.bin). Each connection starts a new log; the previous connection's
// is kept as <log>.<N>, N rising, the oldest dropped past 1 GiB or 32 files. One fixed record per IMU sample (500 Hz,
// about 3 MB per minute), little-endian:
//
//   header, 64 bytes:  "PLIMU1\0\0", u32 version (1), u32 header size, u32 record size, u32 kind (2),
//                      u64 start CLOCK_REALTIME ns, u64 start CLOCK_MONOTONIC ns, u32 pid, zero padding
//   record, 100 bytes: u64 host CLOCK_MONOTONIC ns, u64 device ns, f32 acc[3] m/s^2, f32 gyro[3] rad/s, f32 mag[3],
//                      f32 passed-in quaternion xyzw, f32 our quaternion xyzw, f32 our bias[3] rad/s,
//                      u8 resting, u8 kind (2), u16 flags (bit 0: the published pose is ours; bit 1: the glasses' own zeroing
//                      is being undone, include/penguin_selfzero.h; bit 2: the compass holds the heading)
// The gyroscope is logged as the glasses sent it, before that is undone: the log can be worked through again.
// The kind is 2 and bit 0 is set in every record; the "passed-in quaternion" holds the pose the backend passed in
// (the identity: the RayNeo backend has none).
//
// It stops at 256 MB (about 85 minutes) rather than truncate a log.
#pragma once

#include <stdbool.h>
#include <stdint.h>

// the kind field of the full-rate log's header and records
#define PFG_LOG_KIND 2u

#define PFG_LOG_MAGIC "PLIMU1\0"
#define PFG_LOG_VERSION 1u
#define PFG_LOG_HEADER_SIZE 64u
#define PFG_LOG_RECORD_SIZE 100u

// true while the pose being published is our filter's (from the first sample of a connection to its end)
bool pfg_own_active(void);
// One IMU sample. rotation_xyzw holds the backend's pose on entry (logged only) and our filter's on return.
void pfg_process(const float acc[3], const float gyro[3], const float mag[3], uint64_t device_ts_ns,
                 float rotation_xyzw[4]);
// the temperature the glasses sent with the sample, for the minute report (the gyroscope's zero moves as it warms up)
void pfg_note_temperature(float celsius);
// when the next sample came in, on any steady clock, where it is not now (a replay)
void pfg_note_arrival(uint64_t ns);
// which glasses these are, from their own answer (board -1: not known yet); for the drift fix (penguin_selfzero.h)
void pfg_note_glasses(int board_id, const char *firmware_date);
// device connected or gone: the filter starts over, the log is closed
void pfg_reset(void);
