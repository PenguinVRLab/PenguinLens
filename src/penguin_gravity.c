// Copyright 2026, Patrick Carey
// SPDX-License-Identifier: BSL-1.0
//
// Gravity for the level horizon; see include/penguin_gravity.h.
// Part of PenguinLens's RayNeo core, under BSL-1.0 (LICENSE).

#include "penguin_gravity.h"

#include <pthread.h>

// the low-pass: about a 0.2 s time constant at 500 samples a second
#define PG_GRAVITY_ALPHA 0.01f
#define PG_GRAVITY_MIN_SAMPLES 100

static pthread_mutex_t gravity_mutex = PTHREAD_MUTEX_INITIALIZER;
static pl_vec3 gravity = {0.0f, 0.0f, 0.0f};
static unsigned gravity_samples = 0;

void pg_gravity_ingest(float x, float y, float z) {
    pthread_mutex_lock(&gravity_mutex);
    if (gravity_samples == 0) {
        gravity = (pl_vec3){x, y, z};
    } else {
        gravity.x += PG_GRAVITY_ALPHA * (x - gravity.x);
        gravity.y += PG_GRAVITY_ALPHA * (y - gravity.y);
        gravity.z += PG_GRAVITY_ALPHA * (z - gravity.z);
    }
    if (gravity_samples < PG_GRAVITY_MIN_SAMPLES) gravity_samples++;
    pthread_mutex_unlock(&gravity_mutex);
}

bool pg_gravity_get(pl_vec3 *out) {
    pthread_mutex_lock(&gravity_mutex);
    const bool ok = gravity_samples >= PG_GRAVITY_MIN_SAMPLES;
    if (ok) *out = gravity;
    pthread_mutex_unlock(&gravity_mutex);
    return ok;
}

void pg_gravity_reset(void) {
    pthread_mutex_lock(&gravity_mutex);
    gravity = (pl_vec3){0.0f, 0.0f, 0.0f};
    gravity_samples = 0;
    pthread_mutex_unlock(&gravity_mutex);
}
