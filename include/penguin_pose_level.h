// Copyright 2026, Patrick Carey
// SPDX-License-Identifier: BSL-1.0
//
// The level-horizon transform for the penguin pose record: pitch and roll against gravity, only the heading re-based.
//
// What: rebuild raw = reference * published, then re-base the heading alone: out = conj(yaw(reference)) * raw * trim.
// The device pitch adjustment stays where the chain put it (right-multiplied, the head's own axes), so it still
// levels the display without coupling axes. `trim` is an optional extra body-frame pitch (0 by default).
//
// The filter's orientation is relative to its start pose, not to gravity: pp_gravity_correction() brings it onto
// gravity from the accelerometer (src/penguin_gravity.c).
//
// Frame: NWU (+X forward, +Y left, +Z up), Hamilton x,y,z,w.
#pragma once

#include "penguin_core_types.h"

#include <stdbool.h>

// The heading part of q: rotation about +Z that takes +X to q's forward axis projected on the horizontal plane.
// Identity when q looks (almost) straight up or down, where the heading is undefined.
pl_quat pp_yaw_only(pl_quat q);

// The rotation that brings the filter's world frame onto gravity: device_at_centre is the orientation (pitch adjustment
// removed) at the moment `up_device` was taken; up_device is the accelerometer at rest (specific force, device NWU
// axes). The world "up" is device_at_centre applied to up_device; the result rotates that onto +Z. If that needs more
// than 90 deg the accelerometer's sign convention is the opposite one and up_device is negated first (*flipped says
// so). Identity for a zero vector.
pl_quat pp_gravity_correction(pl_quat device_at_centre, pl_vec3 up_device, bool *flipped);

// published = conj(reference) * raw; reference = the reference in effect for that sample; adjust_pitch_deg = the
// device pitch adjustment applied (right-multiplied into raw and reference), so the heading is read from the head's own
// forward axis, not the adjusted one (which a rolled head tips sideways).
// correction = pp_gravity_correction() at the last centring (identity: the filter's frame taken as level).
pl_quat pp_level_pose(pl_quat published, pl_quat reference, pl_quat correction, float adjust_pitch_deg,
                      float trim_pitch_deg);
