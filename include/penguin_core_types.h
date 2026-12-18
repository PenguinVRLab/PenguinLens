// Copyright 2026, Patrick Carey
// SPDX-License-Identifier: BSL-1.0
//
// The RayNeo core's own value types (LICENSE): a rotation, a vector and a pose, as the core hands them to
// whatever hosts it (include/penguin_rayneo_host.h).
//
// A rotation is a unit quaternion stored x, y, z, w (Hamilton convention: i*j = k), rotating vectors of the body into
// the reference frame. The frame is given where each value is made: the filter works in EUS (x right, y up, z back),
// the pose the core publishes is in NWU (x forward, y left, z up).
#pragma once

#include <stdbool.h>
#include <stdint.h>

typedef struct {
    float x, y, z, w;
} pl_quat;

typedef struct {
    float x, y, z;
} pl_vec3;

// one head pose: the orientation (when known) and the device time of the sample it came from, in ms
typedef struct {
    pl_quat orientation;
    bool has_orientation;
    uint32_t timestamp_ms;
} pl_pose;

#define PL_QUAT_IDENTITY ((pl_quat){0.0f, 0.0f, 0.0f, 1.0f})
