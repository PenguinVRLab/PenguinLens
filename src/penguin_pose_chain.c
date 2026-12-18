// Copyright 2026, Patrick Carey
// SPDX-License-Identifier: BSL-1.0
//
// The RayNeo core's pose chain (include/penguin_pose_chain.h).
#include "penguin_pose_chain.h"

#include "devices/rayneo_oss_pose.h"
#include "penguin_core_math.h"
#include "penguin_fusion_glue.h"
#include "penguin_gravity.h"
#include "penguin_pose_level.h"

#include <stdbool.h>
#include <stdint.h>

void pc_reset(pc_chain *c, const pc_settings *set) {
    pg_gravity_reset();
    pfg_reset();
    c->set = *set;
    c->adj = pl_pitch_quat(set->pitch_adjust_deg);
    c->clk = (ro_clock){0};
    c->centred = false;
    c->ref = c->correction = PL_QUAT_IDENTITY;
}

pl_quat pc_feed(pc_chain *c, const ro_sample *s, double t_s) {
    const uint64_t ts = ro_clock_ns(&c->clk, s->tick);
    pfg_note_arrival((uint64_t)(t_s > 0 ? t_s * 1e9 : 0) + 1);
    return pc_feed_nwu(c, ro_sample_to_pose(s, ts), t_s);
}

pl_quat pc_feed_nwu(pc_chain *c, pl_quat backend_nwu, double t_s) {
    // the display's pitch adjustment, applied on the sensor's side of the pose
    const pl_quat adj = c->adj;
    const pl_quat q = pl_qmul(backend_nwu, adj);

    // the centring: once the calibration time has passed, the pose at that moment becomes the reference, and from
    // then on each pose is given relative to it; the level horizon is taken from gravity at the same moment
    if (!c->centred && t_s >= c->set.calibration_s) {
        c->ref = q;
        c->centred = true;
        pl_vec3 up;
        if (pg_gravity_get(&up)) {
            bool flipped = false;
            c->correction = pp_gravity_correction(pl_qmul(c->ref, pl_qconj(adj)), up, &flipped);
        }
    }
    pl_quat out = PL_QUAT_IDENTITY;
    if (c->centred)
        out = pp_level_pose(pl_qmul(pl_qconj(c->ref), q), c->ref, c->correction, c->set.pitch_adjust_deg, 0.0f);
    return out;
}

bool pc_centred(const pc_chain *c) { return c->centred; }
