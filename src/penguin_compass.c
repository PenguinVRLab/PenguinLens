// Copyright 2026, Patrick Carey
// SPDX-License-Identifier: BSL-1.0
//
// The compass holds the heading; see include/penguin_compass.h.
// Part of PenguinLens's RayNeo core, under BSL-1.0 (LICENSE).
#include "penguin_compass.h"

#include <math.h>
#include <string.h>

#define RAD (M_PI / 180.0)
#define USE_NS 200000000ull       // one reading each 0.2 s goes into the estimate
#define SETTLE_USES 25            // 5 s: the filter's own level has settled
#define MAX_UT 400.0              // the glasses send +-3200 before their first reading
#define MAX_SPEED 2.0             // rad/s: faster turns are passed over, the compass lags the gyroscope
#define STUCK_NS 250000000ull     // without any change for so long: not a reading (its last digit never rests)
#define CHANGE_UT 2.0             // a change over 1 s that says something
#define PROOF_CHANGES 60          // ... and as many again for each guess that was dropped: a compass mounted otherwise drops many
#define PROOF_SHARE 0.10
#define LOST_SHARE 0.3
#define PROOF_FITS 100            // 20 s of readings that fit, each one that does not taking back four
#define PROOF_KEEP 0.995          // per change: the proof forgets over about 200 changes
// A misfit beyond this, and beyond what the estimate itself leaves open, is left out. Wide on purpose: a smaller change of the room's field
// turns the view by no more than it bends the field, and back when it goes. Left out at 4 uT, changes that came and went taught a
// false creep each time and were locked in by the fresh start: 3 uT to and fro turned the view by 82 deg.
#define ODD_UT 8.0
#define ODD_USES 600              // 2 minutes of nothing else: the glasses' own offset changed; look for it anew
#define ODD_USES_EARLY 25         // ... and 5 s while the compass is not believed yet, when nothing hangs on it

enum { ERR, RATE, DIR, OX, OY, OZ, LEVEL, DOWN };

// The compass's own axes, seen from the sensor's (right, up, back): x is up, y is left, z is forward; in uT as they come.
// The axes are taken as straight, and only the offset is left to find.
static void to_compass(const double b[3], double m[3]) { m[0] = b[1], m[1] = -b[0], m[2] = -b[2]; }
static void from_compass(const double m[3], double b[3]) { b[0] = -m[1], b[1] = m[0], b[2] = -m[2]; }

void pmg_default_config(pmg_config *c) {
    memset(c, 0, sizeof *c);
    c->offset[0] = -42, c->offset[1] = 6, c->offset[2] = -56;
    c->offset_sigma = 8;
    c->noise[0] = 7.5, c->noise[1] = 12;
    c->creep_walk[0] = 0.006, c->creep_walk[1] = 0.0015;
    c->turn_walk[0] = 0.6, c->turn_walk[1] = 0.15;
    c->give_back_rate[0] = 1.0, c->give_back_rate[1] = 0.5;
}

void pmg_init(pmg_state *s, const pmg_config *cfg) {
    memset(s, 0, sizeof *s);
    if (cfg) s->cfg = *cfg;
    else pmg_default_config(&s->cfg);
}

// the sensor's axes in the room: r[i][j] is room axis i of sensor axis j
static bool to_matrix(const double q[4], double r[3][3]) {
    const double n = sqrt(q[0] * q[0] + q[1] * q[1] + q[2] * q[2] + q[3] * q[3]);
    if (!(n > 0.5 && n < 2)) return false;
    const double x = q[0] / n, y = q[1] / n, z = q[2] / n, w = q[3] / n;
    r[0][0] = 1 - 2 * (y * y + z * z), r[0][1] = 2 * (x * y - w * z), r[0][2] = 2 * (x * z + w * y);
    r[1][0] = 2 * (x * y + w * z), r[1][1] = 1 - 2 * (x * x + z * z), r[1][2] = 2 * (y * z - w * x);
    r[2][0] = 2 * (x * z - w * y), r[2][1] = 2 * (y * z + w * x), r[2][2] = 1 - 2 * (x * x + y * y);
    return true;
}

// a room vector as the compass reads it, without its offset
static void read_room(double r[3][3], const double v[3], double m[3]) {
    double b[3];
    for (int j = 0; j < 3; j++) b[j] = r[0][j] * v[0] + r[1][j] * v[1] + r[2][j] * v[2];
    to_compass(b, m);
}

static void room_field(const pmg_state *s, double v[3]) {
    const double a = (s->x[DIR] + s->x[ERR]) * RAD;
    v[0] = s->x[LEVEL] * cos(a), v[1] = -s->x[DOWN], v[2] = s->x[LEVEL] * sin(a);
}

static void start(pmg_state *s, double r[3][3], const double m[3]) {
    const pmg_config *c = &s->cfg;
    double g[3][3], v[3] = {0, 0, 0}; // g: compass axes to the room
    for (int j = 0; j < 3; j++) {
        double e[3] = {j == 0, j == 1, j == 2}, axis[3];
        from_compass(e, axis);
        for (int i = 0; i < 3; i++) {
            g[i][j] = r[i][0] * axis[0] + r[i][1] * axis[1] + r[i][2] * axis[2];
            v[i] += g[i][j] * (m[j] - c->offset[j]);
        }
    }
    // The first reading less the guessed offset is the field, wherever on the earth that is; an offset that is wrong is in all
    // three of its numbers with it.
    memset(s->x, 0, sizeof s->x);
    memset(s->p, 0, sizeof s->p);
    const double level = hypot(v[0], v[2]), lv = fmax(level, 5);
    s->x[ERR] = s->given; // a fresh start leaves the view where it is
    s->x[DIR] = atan2(v[2], v[0]) / RAD - s->given;
    s->x[LEVEL] = level, s->x[DOWN] = -v[1];
    for (int i = 0; i < 3; i++) s->x[OX + i] = c->offset[i];
    s->p[ERR][ERR] = 1e-8;
    s->p[RATE][RATE] = 0.1 * 0.1;
    static const int field[3] = {DIR, LEVEL, DOWN};
    const double so = c->offset_sigma * c->offset_sigma, own[3] = {25, 4, 4}; // own: the reading's share
    double by[3][3]; // how each of the three moves with each axis of the offset
    for (int j = 0; j < 3; j++) {
        by[0][j] = (v[2] * g[0][j] - v[0] * g[2][j]) / (lv * lv) / RAD;
        by[1][j] = -(v[0] * g[0][j] + v[2] * g[2][j]) / lv;
        by[2][j] = g[1][j];
    }
    for (int a = 0; a < 3; a++) {
        s->p[OX + a][OX + a] = so;
        for (int j = 0; j < 3; j++) s->p[field[a]][OX + j] = s->p[OX + j][field[a]] = by[a][j] * so;
        for (int b = 0; b < 3; b++)
            for (int j = 0; j < 3; j++) s->p[field[a]][field[b]] += by[a][j] * by[b][j] * so;
        s->p[field[a]][field[a]] += own[a];
    }
    s->odd_run = s->fits = 0;
    if (!s->proven) { // what spoke against the old guess does not speak against this one
        s->total = s->follow = 0;
        s->changes = s->past_n = 0;
        if (s->guesses < 1000) s->guesses++;
    }
    s->started = true;
}

static void predict(pmg_state *s, double dt) {
    double (*p)[PMG_STATES] = s->p;
    s->x[ERR] += s->x[RATE] * dt;
    for (int j = 0; j < PMG_STATES; j++) p[ERR][j] += dt * p[RATE][j];
    for (int j = 0; j < PMG_STATES; j++) p[j][ERR] += dt * p[j][RATE];
    const double walk = s->cfg.turn_walk[s->steady], creep = s->cfg.creep_walk[s->steady];
    p[ERR][ERR] += walk * walk * dt;
    p[RATE][RATE] += creep * creep * dt;
    p[LEVEL][LEVEL] += 0.05 * 0.05 * dt;
    p[DOWN][DOWN] += 0.05 * 0.05 * dt;
}

static void correct(pmg_state *s, double r[3][3], const double m[3]) {
    const double a = (s->x[DIR] + s->x[ERR]) * RAD, c = cos(a), sn = sin(a), lv = s->x[LEVEL];
    double v[3], e[3], turn[3], level[3], down[3], miss = 0;
    room_field(s, v);
    read_room(r, v, e);
    read_room(r, (const double[3]){-lv * sn * RAD, 0, lv * c * RAD}, turn);
    read_room(r, (const double[3]){c, 0, sn}, level);
    read_room(r, (const double[3]){0, -1, 0}, down);
    for (int i = 0; i < 3; i++) {
        e[i] = m[i] - e[i] - s->x[OX + i];
        miss += e[i] * e[i];
    }
    miss = sqrt(miss);
    double open = 0; // open: how far the estimate itself may be off here
    for (int i = 0; i < 3; i++) {
        double h[PMG_STATES] = {0};
        h[ERR] = h[DIR] = turn[i], h[OX + i] = 1, h[LEVEL] = level[i], h[DOWN] = down[i];
        for (int j = 0; j < PMG_STATES; j++)
            for (int k = 0; k < PMG_STATES; k++) open += h[j] * s->p[j][k] * h[k];
    }
    const double odd = ODD_UT + sqrt(fmax(open, 0));
    if (miss > odd) {
        s->odd++;
        s->odd_run++;
        s->fits = s->fits > 4 ? s->fits - 4 : 0;
        return;
    }
    s->odd_run = 0;
    s->fits++;
    s->used++;
    const double noise = s->cfg.noise[s->steady];
    // one compass axis after the other; e is against the state before any of them
    double dx[PMG_STATES] = {0};
    for (int i = 0; i < 3; i++) {
        double h[PMG_STATES] = {0}, ph[PMG_STATES], sum = noise * noise, left = e[i];
        h[ERR] = h[DIR] = turn[i], h[OX + i] = 1, h[LEVEL] = level[i], h[DOWN] = down[i];
        for (int j = 0; j < PMG_STATES; j++) {
            ph[j] = 0;
            for (int k = 0; k < PMG_STATES; k++) ph[j] += s->p[j][k] * h[k];
        }
        for (int j = 0; j < PMG_STATES; j++) sum += h[j] * ph[j], left -= h[j] * dx[j];
        for (int j = 0; j < PMG_STATES; j++) dx[j] += ph[j] / sum * left;
        for (int j = 0; j < PMG_STATES; j++)
            for (int k = 0; k < PMG_STATES; k++) s->p[j][k] -= ph[j] * ph[k] / sum;
    }
    for (int j = 0; j < PMG_STATES; j++) s->x[j] += dx[j];
}

// Believed from here on: the view starts where it is. What the estimate made of the time before (a guess still settling, the
// table's own magnets) goes into the field's direction, not into the view, and the first time no creep is
// taken over from it either.
static void begin(pmg_state *s) {
    double (*p)[PMG_STATES] = s->p;
    s->x[DIR] += s->x[ERR] - s->given;
    s->x[ERR] = s->given;
    for (int j = 0; j < PMG_STATES; j++) p[DIR][j] += p[ERR][j];
    for (int j = 0; j < PMG_STATES; j++) p[j][DIR] += p[j][ERR];
    const double rate = p[RATE][RATE];
    for (int j = 0; j < PMG_STATES; j++) p[ERR][j] = p[j][ERR] = p[RATE][j] = p[j][RATE] = 0;
    p[ERR][ERR] = 1e-8;
    p[RATE][RATE] = rate;
    if (!s->believed) s->x[RATE] = 0, p[RATE][RATE] = 0.1 * 0.1;
    s->believed = true;
    s->proven = true;
}

// Does the compass follow the gyroscope? Over one second the heading's creep does not count: the pose says how the field
// must have turned in the glasses, and the compass says how it did.
static void prove(pmg_state *s, const double q[4], double r[3][3], const double m[3]) {
    const int step = 5;
    if (s->past_n >= step) {
        const int at = (s->past_n - step) % PMG_HISTORY;
        double r0[3][3], v[3], a[3], b[3], all = 0, miss = 0;
        if (to_matrix(s->past[at].q, r0)) {
            room_field(s, v);
            read_room(r0, v, a);
            read_room(r, v, b);
            for (int i = 0; i < 3; i++) {
                const double is = m[i] - s->past[at].m[i], should = b[i] - a[i];
                all += is * is;
                miss += (is - should) * (is - should);
            }
            // a turn the compass does not show counts as well as one it shows
            double say = 0;
            for (int i = 0; i < 3; i++) say += (b[i] - a[i]) * (b[i] - a[i]);
            if (fmax(all, say) > CHANGE_UT * CHANGE_UT) {
                s->total = s->total * PROOF_KEEP + fmax(all, say);
                s->follow = s->follow * PROOF_KEEP + miss;
                s->changes++;
            }
        }
    }
    memcpy(s->past[s->past_n % PMG_HISTORY].q, q, 4 * sizeof *q);
    memcpy(s->past[s->past_n % PMG_HISTORY].m, m, 3 * sizeof *m);
    s->past_n++;
    const double share = s->total > 0 ? s->follow / s->total : 1;
    if (!s->proven && s->changes >= PROOF_CHANGES * s->guesses && share < PROOF_SHARE && s->fits >= PROOF_FITS) begin(s);
    else if (s->proven && share > LOST_SHARE) s->proven = false;
}

void pmg_steady(pmg_state *s, bool steady) { s->steady = steady; }

void pmg_doubt(pmg_state *s, double turn_deg, double rate_dps) {
    if (!s->started) return;
    s->p[ERR][ERR] += turn_deg * turn_deg;
    s->p[RATE][RATE] += rate_dps * rate_dps;
    s->past_n = 0;
}

double pmg_feed(pmg_state *s, const float pose[4], const float mag[3], double speed, uint64_t ts) {
    double q[4], m[3], r[3][3], size = 0;
    for (int i = 0; i < 4; i++) q[i] = pose[i];
    for (int i = 0; i < 3; i++) m[i] = mag[i], size = fmax(size, fabs(m[i]));
    bool good = true;
    for (int i = 0; i < 3; i++) good = good && isfinite(mag[i]);
    if (memcmp(mag, s->last_mag, sizeof s->last_mag) != 0 || ts < s->changed) s->changed = ts;
    memcpy(s->last_mag, mag, sizeof s->last_mag);
    good = good && size > 0 && size < MAX_UT && ts - s->changed < STUCK_NS;
    s->dead = !good;

    if (ts < s->last_ts) { // the glasses' clock started over
        s->last_use = ts;
        s->past_n = 0;
    }
    const double dt = s->last_ts && ts > s->last_ts ? fmin((double)(ts - s->last_ts) * 1e-9, 1) : 0;
    s->last_ts = ts;
    if (s->started) {
        // between readings only the estimate moves; its doubt is brought up to date with the next reading
        const double want = s->proven ? s->x[ERR] + s->x[RATE] * (double)(ts - s->last_use) * 1e-9 : s->given;
        const double most = s->cfg.give_back_rate[s->steady] * dt;
        s->given += fmax(-most, fmin(most, want - s->given));
    }
    if (ts - s->last_use < USE_NS) return s->given * RAD;
    const double since = s->last_use ? fmin((double)(ts - s->last_use) * 1e-9, 5) : 0;
    s->last_use = ts;
    if (s->started) predict(s, since);
    if (!good || !(speed < MAX_SPEED) || !to_matrix(q, r)) return s->given * RAD;
    if (!s->started) {
        if (++s->past_n > SETTLE_USES) {
            s->past_n = 0;
            start(s, r, m);
        }
        return s->given * RAD;
    }
    correct(s, r, m);
    if (s->odd_run >= (s->proven ? ODD_USES : ODD_USES_EARLY)) { // the view stays where it is, and goes on creeping back as before
        // ... and what is known of the gyroscope's creep stays known: the room changed, not the gyroscope
        const double rate = s->x[RATE], sure = s->p[RATE][RATE];
        const bool late = s->believed;
        start(s, r, m);
        s->x[RATE] = rate;
        if (late) s->p[RATE][RATE] = sure;
    }
    prove(s, q, r, m);
    bool ok = true;
    for (int i = 0; i < PMG_STATES; i++) ok = ok && isfinite(s->x[i]) && isfinite(s->p[i][i]);
    if (!ok) { // a state that is no number starts over; the view stays where it is
        const pmg_config c = s->cfg;
        const double given = isfinite(s->given) ? s->given : 0;
        pmg_init(s, &c);
        s->given = given;
    }
    return s->given * RAD;
}

void pmg_get_status(const pmg_state *s, pmg_status *o) {
    memset(o, 0, sizeof *o);
    o->present = !s->dead;
    o->proven = s->proven;
    o->unexplained = s->total > 0 ? s->follow / s->total : 1;
    o->turn = s->given;
    o->error = s->x[ERR], o->rate = s->x[RATE];
    o->sigma = sqrt(fmax(s->p[ERR][ERR], 0));
    for (int i = 0; i < 3; i++) o->offset[i] = s->x[OX + i];
    o->level = s->x[LEVEL], o->down = s->x[DOWN];
    o->used = s->used, o->odd = s->odd;
}
