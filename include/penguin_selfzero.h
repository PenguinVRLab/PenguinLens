// Copyright 2026, Patrick Carey
// SPDX-License-Identifier: BSL-1.0
//
// Undoes what the RayNeo Air 3s does to its own gyroscope.
//
// Whenever the glasses find themselves still, their firmware takes the average of the last two seconds off every later
// gyroscope reading. It judges "still" by the accelerometer alone, and a head turning slowly about the vertical does not
// move the accelerometer. So a slow turn is hidden while it lasts, and afterwards every reading carries a turn that is
// not there, until the glasses zero themselves again: the view creeps.
//
// The firmware's rule, sample by sample (500 a second):
//   - a BUMP is an accelerometer change of more than 16 of its steps (1/16384 g) from one sample to the next, on any axis;
//   - the average starts 200 samples after the last bump;
//   - a turn rate above 8.25 deg/s about any one of the sensor's axes starts the average over, without a new wait;
//   - at 1000 samples the average comes off every later reading, on the three axes at once, and the next average starts;
//   - now and then the sensor stands still for some samples' time and the last reading is sent again and again, with its
//     old time. The glasses then take one reading that is never sent, and go on from it: it feels the whole change.
//
// That is the behaviour of one pair of RayNeo Air 3s. It is not known for any other pair, model or firmware
// version. That firmware is known by its board and date (psz_found_on). On any other the rule has to
// prove itself before anything is changed (below), and the driver's user can switch it off: PENGUIN_RAYNEO_DRIFT_FIX=off (penguin_fusion_glue.h).
//
// This module follows that rule on the samples as they arrive and adds back what was taken off. It does so only when two
// things are known, and passes the readings through unchanged until then:
//   - where to start: the glasses were seen truly still (psz_still), so their own zero was right at that moment;
//   - that these glasses do this at all: every zeroing it expects must show as a step of a known size on all three axes
//     at one sample, and enough of them have. Where they stop showing, it stops.
// Where a missing sample leaves it open what the glasses did (whether they counted it, whether there was a bump in it), it
// follows both readings of the past. Those steps decide, or gravity does: each reading carries a level along, and a wrong one leans. Until then their weighted mean is used.
// The accelerometer also watches over the whole (psz_tilt): a wrong correction turns the view's level too.
// Units are the caller's (rad/s, m/s^2); one thread at a time per state.
#pragma once

#include <stdbool.h>
#include <stdint.h>

#define PSZ_TRACKS 8   // readings of the past followed at once
#define PSZ_HISTORY 64 // samples kept for the step check; a power of two

typedef struct {
    double bump;         // m/s^2: a larger change from one sample to the next is a bump
    double fast;         // rad/s: a higher turn rate about one axis starts the average over
    double possible;     // rad/s: no reading of the sensor can be higher: one that is counts as lost
    int wait;            // samples after a bump before the average starts
    int window;          // samples in the average
    double sample_s;     // s between two samples
    int lost_max;        // missing samples after which the glasses' state is not known any more
    double noise[3];     // rad/s: the gyroscope's own noise per sample, per axis
    double rough;        // a step is looked for only where the signal is calmer than this many times the noise
    int shift;           // after a gap: at most this many samples off its place a step is accepted
    double evidence_max; // the most one step can add to or take from a reading's score
    double doubt;        // a reading of the past this far behind the best one is dropped
    double same;         // rad/s: two in the same place whose zeros are closer than this are one
    double settle_s;     // the level a reading carries along follows the accelerometer with this time constant
    double lean_s;       // ... and what the sensor's own zero does to it with this one
    double level_weight; // 1/(rad^2 s): what a level that is off takes from the score of its reading
    double level_band;   // m/s^2: the accelerometer is a witness only where it reads gravity to within this
    double arrival;      // how much the arrival times say about a missing sample: skipped, or lost on the way
    double hidden;       // how much less likely a bump than none is in a lost sample, where the change leaves room for one
    double long_gap;     // ... and in a gap of two or more
    double fits;         // the most that one step of the right size adds to the evidence that these glasses follow the rule
    double misfits;      // ... and the most that one takes from it which is not there, or of another size
    double sure;         // that evidence stays within this of zero: glasses that change their ways are found out in a few
                         // steps, and ones that follow another rule do not pass by a little luck
    double proof;        // the evidence that proves the rule: three steps that fit
    double no_proof;     // ... and at which the proof is taken back
    double settled;      // rad/s: at rest, a correction this close to right is left alone: one average's noise is not followed,
                         // and what it is off by is the caller's to learn over the whole rest
    double drift;        // rad/s: the sensor's own zero moves less than this between two rests
    double long_still_s; // a stillness in which the sensor seems to have moved more must last this long
    double tilt_max;     // rad/s: a correction that tilts the view faster than this is wrong
    double tilt_settle_s; // ... asked only this long after the correction began: the rate looks back on what was before
} psz_config;

// one reading of the past
typedef struct {
    double zero[3]; // rad/s: what the glasses have taken off since they were last truly still
    double sum[3];
    int samples; // delivered samples in the running average
    int count;   // the glasses' own count of it
    int calm;    // the glasses' own count since the last bump
    int early, late; // gaps since then: the glasses may have counted this many samples more, or fewer
    uint64_t zeroed; // device time of the last zeroing, 0 = none
    double up[3];   // where the corrected gyroscope says the accelerometer should point, a unit vector; all 0: not yet
    double lean[3]; // rad/s: what it is off by for long, whatever the reading: the sensor's own zero
    double score;
    bool expecting; // a zeroing was due at sample `step_at`, its step not yet looked for
    bool told;      // that step has been looked for and was strong enough to tell: `fit` says how well it fits the rule
    double fit;
    uint64_t step_at;
    double step[3]; // what came off
} psz_track;

typedef struct {
    bool known;   // the glasses were seen still: the correction's starting point is right
    bool proven;  // the steps of the glasses' zeroing were seen in the signal
    bool active;  // both: the readings are being corrected now
    double zero[3];
    double lean;     // rad/s: what gravity finds wrong with the corrected level for long: the sensor's own zero, or a wrong correction
    double moved[3]; // rad/s: how far the sensor's own zero has moved since the first rest (it warms up), as of the last one
    double score; // the evidence that these glasses follow the rule (psz_config.sure)
    unsigned long zeroings, seen, absent, unclear; // expected; found; not there or of another size; too small or too rough to tell
    unsigned long forks, lost, anchors, stopped;
} psz_status;

typedef struct {
    psz_config cfg;
    psz_track track[PSZ_TRACKS]; // track[0] is the best reading
    int tracks;
    bool have_last;
    bool stalled; // the last reading has been sent more than once
    float last_acc[3];
    uint64_t last_ts, last_arrived;
    double last_wait; // s between the arrivals of the last two samples, 0 = not known
    uint64_t index; // samples so far
    double history[PSZ_HISTORY][3];
    uint64_t active_since; // device time at which the correction began
    uint64_t booked; // the sample of the last zeroing that was counted as evidence for or against the rule
    psz_status st;
} psz_state;

psz_config psz_default_config(void);

void psz_init(psz_state *s, const psz_config *cfg); // cfg NULL = the defaults
void psz_reset(psz_state *s);                       // keeps the configuration
// Is this the firmware the rule is known to match? What the glasses answer to the device-info request: their board and the date
// of their firmware.
bool psz_found_on(int board_id, const char *firmware_date);
// It is: no proof is asked for first. It is still taken back when the steps stop fitting, and then it has to be earned
// like any other's. After psz_init or psz_reset.
void psz_trust(psz_state *s);
// One sample as the glasses sent it; `out` is the gyroscope with the glasses' zeroing undone. `arrived_ns`: when it came in
// on the host's clock, 0 = not known. It tells what became of a missing sample: where the reading before the gap came late
// and this one on time, the glasses were late themselves and never took it; else it was lost on the way.
void psz_feed(psz_state *s, const float acc[3], const float gyro[3], uint64_t device_ts_ns, uint64_t arrived_ns, float out[3]);
// The caller finds the glasses lying truly still (stiller than a head can be) for `still_s` seconds up to this sample. If
// they have zeroed themselves within that time, their zero is right and the correction starts from nothing. Where the
// corrected readings still show a turn, it may be a very smooth one: then the stillness must last longer.
void psz_still(psz_state *s, double still_s);
// How fast the accelerometer has to turn the corrected gyroscope's level back (pf_status.tilt_rate). Too fast: the
// correction is wrong, and stops until the glasses lie still again and their zeroing is seen again.
void psz_tilt(psz_state *s, double rate);
void psz_get_status(const psz_state *s, psz_status *out);
