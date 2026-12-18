// Copyright 2026, Patrick Carey
// SPDX-License-Identifier: BSL-1.0
//
// The glasses' compass holds the heading.
//
// The orientation filter (include/penguin_fusion.h) takes its heading from the gyroscope alone. The gyroscope's zero
// moves as it warms up, and nothing else in it can see a turn about the vertical, so the heading creeps: 0.04 to 0.07
// degrees a second on one pair of RayNeo Air 3s after ten to twenty minutes of wear. The
// compass's own zero does not move: with the glasses lying still it reads the same to about 0.1 uT, cold or warm.
//
// What this does: it compares the compass with what the filter's pose says it should read, estimates how far the heading
// has crept and how fast, and gives back a turn about the vertical that the caller adds to the pose. Nothing else of the
// pose changes, and the turn is added slowly, so that the view never jumps.
//
// What it must not do: turn the view after a compass that is not there, is mounted another way, or stands beside a
// magnet. So it acts only once the compass has been seen to follow the gyroscope's turns (pmg_status.proven), it leaves
// out readings that do not fit, and it holds still when they stop fitting.
//
// The estimate is an extended Kalman filter with 8 states: the heading's error (deg) and its rate (deg/s), the field's
// direction (deg) and its level and downward parts (uT), and the compass's own offset (uT, three axes: the magnets in the
// glasses). The offset is learned while worn; it need not be known well, because only a CHANGE of heading matters.
//
// Pure C, no allocation, no globals. Units as said; the pose is x, y, z, w, sensor to room, +y up.
#pragma once

#include <stdbool.h>
#include <stdint.h>

#define PMG_STATES 8
#define PMG_HISTORY 8 // readings kept for the proof, one each 0.2 s

typedef struct {
    double offset[3];      // uT: where the search for the offset starts
    double offset_sigma;   // uT: how far off it may be
    // How fast the heading follows the compass: [0] with the gyroscope as the glasses send it, [1] with their own zeroing undone
    // (pmg_steady), when it can be trusted for longer and the room's bends are averaged for longer.
    double noise[2];       // uT: how far one reading (each 0.2 s) may be off; large, because the room bends the field and
                           // readings close in time are off alike
    double creep_walk[2];  // deg/s per root second: how fast the creep's rate may change
    double turn_walk[2];   // deg per root second: heading error that comes without a rate
    double give_back_rate[2]; // deg/s: the added turn moves no faster than this; [0] has the false turns to keep up with
} pmg_config;

typedef struct {
    pmg_config cfg;
    bool started, proven, dead, steady;
    bool believed;         // was proven at least once: what is known of the creep is worth keeping
    double x[PMG_STATES], p[PMG_STATES][PMG_STATES];
    uint64_t last_ts, last_use;
    double given;          // deg: the turn being added
    double follow, total;  // the proof: squared changes not explained, and all of them
    int guesses;           // how often the estimate was started before the compass was believed
    int changes;           // how many changes of the compass the proof rests on
    struct { double q[4], m[3]; } past[PMG_HISTORY];
    int past_n;
    float last_mag[3];
    uint64_t changed;      // when the compass last sent something new
    unsigned long used, odd;
    int odd_run;           // readings in a row that did not fit
    int fits;              // for the proof: readings that fitted, less four for each that did not
} pmg_state;

typedef struct {
    bool present;          // the compass sends something
    bool proven;           // it follows the gyroscope's turns: the heading is held
    double unexplained;    // share of the compass's changes the gyroscope does not explain
    double turn;           // deg: the turn being added now
    double error, rate;    // deg, deg/s: the heading's error and its rate as estimated
    double sigma;          // deg: how well the error is known
    double offset[3];      // uT
    double level, down;    // uT
    unsigned long used, odd; // readings used, and those that did not fit
} pmg_status;

// cfg NULL: the numbers for the RayNeo Air 3s
void pmg_default_config(pmg_config *cfg);
void pmg_init(pmg_state *s, const pmg_config *cfg);
// One sample: the filter's pose, the compass as sent (uT), the turn rate's size (rad/s) and the device clock. Returns the
// turn about +y, in radians, to add to the pose.
double pmg_feed(pmg_state *s, const float pose[4], const float mag[3], double speed, uint64_t ts_ns);
// samples were lost or the gyroscope's correction changed hands: the heading may be off by this much (deg), its rate by
// that much (deg/s)
void pmg_doubt(pmg_state *s, double turn_deg, double rate_dps);
// whether the glasses' own zeroing is being undone, so that the gyroscope can be trusted for longer (false at first)
void pmg_steady(pmg_state *s, bool steady);
void pmg_get_status(const pmg_state *s, pmg_status *out);
