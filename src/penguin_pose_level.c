// Copyright 2026, Patrick Carey
// SPDX-License-Identifier: BSL-1.0
//
// The level-horizon transform for the penguin pose record; see include/penguin_pose_level.h.
// Part of PenguinLens's RayNeo core, under BSL-1.0 (LICENSE).

#include "penguin_pose_level.h"

#include "penguin_core_math.h"

#include <math.h>

pl_quat pp_yaw_only(pl_quat q) {
    const pl_vec3 fwd = pl_qrotate(q, (pl_vec3){1.0f, 0.0f, 0.0f});
    if (fwd.x * fwd.x + fwd.y * fwd.y < 1e-6f) {
        return PL_QUAT_IDENTITY;
    }
    const float half = 0.5f * atan2f(fwd.y, fwd.x);
    return (pl_quat){0.0f, 0.0f, sinf(half), cosf(half)};
}

pl_quat pp_gravity_correction(pl_quat device_at_centre, pl_vec3 up_device, bool *flipped) {
    if (flipped) *flipped = false;
    const float n = sqrtf(up_device.x * up_device.x + up_device.y * up_device.y + up_device.z * up_device.z);
    if (!(n > 1e-6f)) return PL_QUAT_IDENTITY;
    pl_vec3 u = pl_qrotate(device_at_centre, (pl_vec3){up_device.x / n, up_device.y / n, up_device.z / n});
    if (u.z < 0.0f) {  // more than 90 deg from up: the other sign convention
        u = (pl_vec3){-u.x, -u.y, -u.z};
        if (flipped) *flipped = true;
    }
    // shortest rotation taking u onto +Z: axis u x Z = (u.y, -u.x, 0), angle acos(u.z)
    const float s = sqrtf(u.x * u.x + u.y * u.y);
    if (s < 1e-7f) return PL_QUAT_IDENTITY;
    const float angle = atan2f(s, u.z);
    const float h = 0.5f * angle;
    return pl_qnorm((pl_quat){u.y / s * sinf(h), -u.x / s * sinf(h), 0.0f, cosf(h)});
}

pl_quat pp_level_pose(pl_quat published, pl_quat reference, pl_quat correction, float adjust_pitch_deg,
                      float trim_pitch_deg) {
    const pl_quat raw = pl_qmul(correction, pl_qmul(reference, published));
    const pl_quat head_ref = pl_qmul(correction, pl_qmul(reference, pl_qconj(pl_pitch_quat(adjust_pitch_deg))));
    pl_quat out = pl_qmul(pl_qconj(pp_yaw_only(head_ref)), raw);
    if (trim_pitch_deg != 0.0f) {
        out = pl_qmul(out, pl_pitch_quat(trim_pitch_deg));
    }
    return out;
}
