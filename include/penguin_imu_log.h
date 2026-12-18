// Copyright 2026, Patrick Carey
// SPDX-License-Identifier: BSL-1.0
//
// Raw IMU log.
//
// Off unless enabled: environment PENGUIN_IMU_LOG=<file>, or the file <state dir>/imu_raw.enable exists (then the log
// is <state dir>/imu_raw.csv). One line per 100 ms of device time, values in the sensor's own axes and units (no
// conversion here):
//   host_ms, dev_ms, n, gyro xyz (mean), acc xyz (mean), mag xyz (mean), the passed-in quaternion xyzw (latest),
//   the raw gyro integrated at full rate from identity, twice: as rad/s (ir_*) and as deg/s (id_*).
#pragma once

#include <stdint.h>

void pg_imu_log_ingest(const float acc[3], const float gyro[3], const float mag[3], uint64_t device_ts_ns,
                       const float pose_in_xyzw[4]);
void pg_imu_log_close(void);
