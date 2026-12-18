// Copyright 2026, Patrick Carey
// SPDX-License-Identifier: BSL-1.0
//
// Gravity for the level horizon: the filter's orientation is relative to the glasses' pose at its start, not to
// gravity, so the record's pitch and roll need the accelerometer.
//
// The device driver feeds every accelerometer sample here, already in NWU device axes; a low-pass keeps a gravity
// estimate (specific force at rest = "up" in the device frame) that the pose chain reads at the centring.
#pragma once

#include "penguin_core_types.h"

#include <stdbool.h>

void pg_gravity_ingest(float x, float y, float z);
// The low-passed accelerometer (device NWU axes, not normalised). False until enough samples arrived.
bool pg_gravity_get(pl_vec3 *out);
void pg_gravity_reset(void);
