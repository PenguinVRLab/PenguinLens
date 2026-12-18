// Copyright 2026, Patrick Carey
// SPDX-License-Identifier: BSL-1.0
//
// The RayNeo core's pose chain, from a parsed sample to the pose record's orientation.
//
// What pc_feed() does, per sample (pc_feed_nwu() is the same from the second step on):
//   - the device clock (ro_clock_ns) and the backend's own pose (ro_sample_to_pose, the function
//     src/devices/rayneo_oss.c calls: gravity estimate, our filter, the NWU frame);
//   - the display's pitch adjustment, right-multiplied on the sensor's side of the pose;
//   - the centring: once cfg.calibration_s has passed, the pose at that moment becomes the reference, and from then on
//     each pose is given relative to it; the level horizon's gravity correction is taken at the same moment, from the
//     pose with the pitch adjustment taken out (pg_gravity_get, then pp_gravity_correction);
//   - the level horizon (pp_level_pose): pitch and roll against gravity, only the heading re-based.
// The result is in the record's NWU frame (+X forward, +Y left, +Z up), Hamilton x,y,z,w. The conversion to OpenXR's
// axes is the Monado driver's (its record header), not the core's.
//
// The chain keeps its own state in a pc_chain; the gravity estimate and the filter it drives are the core's single
// instances (penguin_gravity.c, penguin_fusion_glue.c), so one chain runs at a time.
#pragma once

#include "devices/rayneo_oss_proto.h"
#include "penguin_core_types.h"

#include <stdbool.h>

// What a host fixes for its glasses: the display's pitch adjustment (0: none) and when the pose becomes the reference.
typedef struct {
    float pitch_adjust_deg; // the display's pitch adjustment, degrees, about the head's own right axis
    double calibration_s;   // seconds after the connection's first sample when the pose becomes the reference
} pc_settings;

typedef struct {
    pc_settings set;
    pl_quat adj; // pl_pitch_quat(set.pitch_adjust_deg)
    ro_clock clk;
    bool centred;
    pl_quat ref, correction;
} pc_chain;

// A new connection: the gravity estimate, our filter, the device clock and the centring start over, with
// the settings in *set.
void pc_reset(pc_chain *c, const pc_settings *set);
// One sample, t_s seconds after the connection's first: the record's orientation, NWU (identity before the centring).
// It runs the device clock and the backend's own pose (ro_sample_to_pose), then pc_feed_nwu(). For a host that has
// the parsed sample (a replay).
pl_quat pc_feed(pc_chain *c, const ro_sample *s, double t_s);
// The chain from the backend's own pose (ro_sample_to_pose's NWU result) onwards: the pitch adjustment, the centring
// at set.calibration_s, the level horizon. For a host whose device code has already run ro_sample_to_pose (the Monado
// driver: src/devices/rayneo_oss.c hands it that pose through plh_pose_out); calling pc_feed() there would run the
// filter twice per sample.
pl_quat pc_feed_nwu(pc_chain *c, pl_quat backend_nwu, double t_s);
// True once the centring has happened (the reference and the gravity correction are set).
bool pc_centred(const pc_chain *c);
