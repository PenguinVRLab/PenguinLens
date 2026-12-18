// Copyright 2026, Patrick Carey
// SPDX-License-Identifier: BSL-1.0
//
// The rotation maths of the RayNeo core; see include/penguin_core_math.h.
#include "penguin_core_math.h"

#include <math.h>

pl_quat pl_qnorm(pl_quat q) {
    const float len = sqrtf(q.x * q.x + q.y * q.y + q.z * q.z + q.w * q.w);
    if (!(len > 0.0f) || isinf(len)) return PL_QUAT_IDENTITY; // also NaN: the comparison is false
    return (pl_quat){q.x / len, q.y / len, q.z / len, q.w / len};
}

pl_quat pl_qconj(pl_quat q) { return (pl_quat){-q.x, -q.y, -q.z, q.w}; }

pl_quat pl_qmul(pl_quat a, pl_quat b) {
    // (s1, v1)(s2, v2) = (s1 s2 - v1.v2, s1 v2 + s2 v1 + v1 x v2)
    const float dot = a.x * b.x + a.y * b.y + a.z * b.z;
    const pl_vec3 cross = {a.y * b.z - a.z * b.y, a.z * b.x - a.x * b.z, a.x * b.y - a.y * b.x};
    const pl_quat r = {
        a.w * b.x + b.w * a.x + cross.x,
        a.w * b.y + b.w * a.y + cross.y,
        a.w * b.z + b.w * a.z + cross.z,
        a.w * b.w - dot,
    };
    return pl_qnorm(r);
}

pl_vec3 pl_qrotate(pl_quat q, pl_vec3 v) {
    // the rotation matrix of a unit quaternion, applied to v
    const pl_quat u = pl_qnorm(q);
    const float xx = u.x * u.x, yy = u.y * u.y, zz = u.z * u.z;
    const float xy = u.x * u.y, xz = u.x * u.z, yz = u.y * u.z;
    const float wx = u.w * u.x, wy = u.w * u.y, wz = u.w * u.z;
    return (pl_vec3){
        (1.0f - 2.0f * (yy + zz)) * v.x + 2.0f * (xy - wz) * v.y + 2.0f * (xz + wy) * v.z,
        2.0f * (xy + wz) * v.x + (1.0f - 2.0f * (xx + zz)) * v.y + 2.0f * (yz - wx) * v.z,
        2.0f * (xz - wy) * v.x + 2.0f * (yz + wx) * v.y + (1.0f - 2.0f * (xx + yy)) * v.z,
    };
}

pl_vec3 pl_eus_to_nwu_vec3(pl_vec3 v) {
    // north (forward) = -z (back), west (left) = -x (right), up = y
    return (pl_vec3){-v.z, -v.x, v.y};
}

pl_quat pl_eus_to_nwu(pl_quat q) {
    // the axis map is a proper rotation, so the quaternion's vector part maps as a vector and its scalar part stays
    const pl_vec3 axis = pl_eus_to_nwu_vec3((pl_vec3){q.x, q.y, q.z});
    return (pl_quat){axis.x, axis.y, axis.z, q.w};
}

pl_quat pl_pitch_quat(float degrees) {
    const float half_rad = (float)(degrees * (M_PI / 360.0));
    return (pl_quat){0.0f, sinf(half_rad), 0.0f, cosf(half_rad)};
}
