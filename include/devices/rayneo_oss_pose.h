// Copyright 2026, Patrick Carey
// SPDX-License-Identifier: BSL-1.0
//
// One sample of the open-source RayNeo backend turned into the core's pose. The backend calls this for every sample.
//
// What it does, in order:
//   - the gyroscope from deg/s to rad/s;
//   - the accelerometer into the level horizon's gravity estimate (include/penguin_gravity.h), in NWU axes, by the
//     same axis map as the pose (pl_eus_to_nwu_vec3);
//   - the IMU logs (off unless enabled);
//   - our orientation filter (include/penguin_fusion_glue.h);
//   - the filter's EUS quaternion to the NWU frame.
#pragma once

#include "devices/rayneo_oss_proto.h"
#include "penguin_core_types.h"

#include <stdint.h>

// ts_ns is the device clock (ro_clock_ns()).
pl_quat ro_sample_to_pose(const ro_sample *s, uint64_t ts_ns);
