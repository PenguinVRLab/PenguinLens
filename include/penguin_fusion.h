// Copyright 2026, Patrick Carey
// SPDX-License-Identifier: BSL-1.0
//
// PenguinLens orientation filter.
//
//   1. Heading comes from the gyro alone. Nothing else may move it.
//   2. Pitch and roll come from gravity: the accelerometer corrects tilt, about horizontal axes only.
//   3. Gyro bias is learned only at rest (see pf_config), slowly and in limited steps, as an average over a long rest.
//   4. No magnetometer.
//
// Method: the basic six-axis update of VQF (D. Laidig, T. Seel, "VQF: Highly Accurate IMU Orientation Estimation with
// Bias Estimation and Magnetic Disturbance Rejection", Information Fusion 91, 2023): a strapdown gyro quaternion, the
// accelerometer low-passed in the gyro's frame, and a tilt-only correction. VQF's own rest bias learner is not
// used.
//
// Frames: the body frame is the sensor's, EUS (x right, y up, z back). The world frame has +y up along gravity and an
// arbitrary heading, zero at start. Quaternions are x, y, z, w and rotate body vectors into the world.
//
// Pure C, no device code, no allocation, no globals: every call takes the state. Units: rad/s, m/s^2, nanoseconds.
#pragma once

#include <stdbool.h>
#include <stdint.h>

#define PF_MAX_BLOCKS 64

typedef struct {
    double block_s;        // length of one averaging block, s
    int window_blocks;     // blocks in the rest window; at most PF_MAX_BLOCKS
    double gyro_range_max; // rad/s: largest minus smallest block mean, per axis, over the window
    double acc_range_max;  // m/s^2: same, accelerometer
    double mean_gate;      // rad/s: a window's mean rate may differ from the bias by this much
    double long_rest_s;    // after this much unbroken stillness the wider gate applies
    double long_gate;      // rad/s: the wider gate
    double bias_tau_s;     // the bias follows the window means with this time constant (rest time, not wall time)
    double step_max;       // rad/s: the bias moves at most this much per window, per axis
    double bias_max;       // rad/s: the bias never exceeds this, per axis
    double tau_acc_s;      // accelerometer low-pass time constant
    double gap_max_s;      // a timestamp step above this is a gap: nothing is integrated across it
    double tilt_window_s;  // the tilt correction is measured over this long (tilt_rate below)
} pf_config;

typedef struct {
    bool resting;              // the last full window met the spread conditions
    double still_s;            // unbroken stillness so far
    double bias[3];            // rad/s, body axes
    unsigned long samples;
    unsigned long gaps;        // timestamp gaps and backward steps
    unsigned long rest_entries;
    unsigned long updates;     // bias updates accepted
    unsigned long rejected;    // windows that were still but failed the mean gate
    double last_step[3];       // rad/s: the last accepted update
    double tilt_rate;          // rad/s: how fast the accelerometer had to turn the gyroscope's level back, over the last
                               // tilt_window_s; a gyroscope that reads a turn that is not there shows here
} pf_status;

typedef struct {
    pf_config cfg;
    bool have_ts;
    uint64_t last_ts;
    double gq[4];      // gyro quaternion: body -> the gyro's own frame
    double aq[4];      // tilt correction: gyro frame -> world
    double lp1[3], lp2[3];
    double lp_time;    // seconds of accelerometer seen (warm-up of the low-pass)
    bool have_acc;
    double bias[3];
    // rest detector
    uint64_t block_start;
    bool block_open;
    bool block_broken; // a gap fell inside the open block
    double sum_g[3], sum_a[3];
    long block_n;
    double ring_g[PF_MAX_BLOCKS][3], ring_a[PF_MAX_BLOCKS][3];
    int ring_n, ring_head;
    int still_blocks;
    int since_update;
    double tilt_from[2][4]; // the tilt correction one window and half a window ago
    double tilt_time[2];    // s since then
    pf_status st;
} pf_state;

// The default configuration.
pf_config pf_default_config(void);

void pf_init(pf_state *s, const pf_config *cfg); // cfg NULL = the defaults
void pf_reset(pf_state *s);                      // keeps the configuration
void pf_ingest(pf_state *s, const float acc[3], const float gyro[3], uint64_t device_ts_ns);
void pf_get(const pf_state *s, float quat_xyzw[4]);
void pf_get_status(const pf_state *s, pf_status *out);
