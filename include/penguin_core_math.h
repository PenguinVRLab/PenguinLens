// Copyright 2026, Patrick Carey
// SPDX-License-Identifier: BSL-1.0
//
// The rotation maths of the RayNeo core (src/penguin_core_math.c).
// Quaternions as in include/penguin_core_types.h: x, y, z, w, Hamilton product.
#pragma once

#include "penguin_core_types.h"

// q scaled to unit length; the identity when q has no length or is not finite
pl_quat pl_qnorm(pl_quat q);

// the inverse rotation of a unit quaternion: the vector part negated
pl_quat pl_qconj(pl_quat q);

// a * b (b applied first, then a), scaled to unit length
pl_quat pl_qmul(pl_quat a, pl_quat b);

// v turned by the rotation q (q is scaled to unit length first)
pl_vec3 pl_qrotate(pl_quat q, pl_vec3 v);

// A rotation expressed in the sensor's EUS axes (x right, y up, z back) re-expressed in NWU axes (x forward, y left,
// z up): forward is -back, left is -right, up is up. The same axis map as a vector: pl_eus_to_nwu_vec3.
pl_quat pl_eus_to_nwu(pl_quat q);
pl_vec3 pl_eus_to_nwu_vec3(pl_vec3 v);

// the display's pitch adjustment: a turn of `degrees` about the NWU y axis (left), positive tipping the nose down
pl_quat pl_pitch_quat(float degrees);
