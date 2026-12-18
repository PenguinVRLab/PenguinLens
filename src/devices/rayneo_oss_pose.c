// Copyright 2026, Patrick Carey
// SPDX-License-Identifier: BSL-1.0
//
// One sample of the open-source RayNeo backend turned into the core's pose: include/devices/rayneo_oss_pose.h.
#include "devices/rayneo_oss_pose.h"

#include "penguin_core_math.h"
#include "penguin_fusion_glue.h"
#include "penguin_gravity.h"
#include "penguin_imu_log.h"

pl_quat ro_sample_to_pose(const ro_sample *s, uint64_t ts_ns) {
    float gyro[3];
    ro_gyro_rad(s->gyro_dps, gyro);
    // EUS (the sensor's axes) to NWU
    pg_gravity_ingest(-s->acc[2], -s->acc[0], s->acc[1]);
    float rotation[4] = {0, 0, 0, 1}; // no backend pose; our filter's replaces it
    pg_imu_log_ingest(s->acc, gyro, s->mag, ts_ns, rotation);
    pfg_note_temperature(s->temperature);
    pfg_process(s->acc, gyro, s->mag, ts_ns, rotation);

    return pl_eus_to_nwu((pl_quat){rotation[0], rotation[1], rotation[2], rotation[3]});
}
