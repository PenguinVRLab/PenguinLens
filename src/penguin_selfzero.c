// Copyright 2026, Patrick Carey
// SPDX-License-Identifier: BSL-1.0
//
// Undoes the glasses' own gyroscope zeroing; see include/penguin_selfzero.h.
// Part of PenguinLens's RayNeo core, under BSL-1.0 (LICENSE).

#include "penguin_selfzero.h"

#include <math.h>
#include <string.h>

#define PSZ_DEG (M_PI / 180.0)
#define PSZ_HALF 12      // samples on each side of a step in the check
#define PSZ_TELLING 6.0  // a step this strong stands out from the noise; a weaker one proves nothing and moves nothing

psz_config psz_default_config(void) {
    psz_config c;
    c.bump = 16.5 * 9.80665 / 16384.0; // between 16 and 17 steps of the accelerometer
    c.fast = 8.25 * PSZ_DEG; // between 235 and 236 steps of the gyroscope (0.035 deg/s each)
    c.possible = 25.0; // 16 bits in steps of 0.035 deg/s end at 1147 deg/s, or 20 rad/s
    c.wait = 200;
    c.window = 1000;
    c.sample_s = 0.002;
    c.lost_max = 125;
    c.noise[0] = 0.10 * PSZ_DEG;
    c.noise[1] = 0.11 * PSZ_DEG;
    c.noise[2] = 0.05 * PSZ_DEG;
    c.rough = 1.6;
    c.shift = 6;
    c.evidence_max = 12.0;
    c.doubt = 14.0;
    c.same = 0.02 * PSZ_DEG;
    c.settle_s = 6.0;
    c.lean_s = 100.0;
    c.level_weight = 1.5 / (PSZ_DEG * PSZ_DEG);
    c.level_band = 0.5;
    c.arrival = 3.5;
    c.hidden = 2.0;
    c.long_gap = 4.0;
    c.fits = 3.0;
    c.misfits = 6.0;
    c.sure = 12.0;
    c.proof = 8.0;
    c.no_proof = -3.0;
    c.settled = 0.015 * PSZ_DEG;
    c.drift = 0.1 * PSZ_DEG;
    c.long_still_s = 10.0;
    c.tilt_max = 0.3 * PSZ_DEG;
    c.tilt_settle_s = 20.0;
    return c;
}

static void one_empty_track(psz_state *s) {
    memset(s->track, 0, sizeof s->track);
    s->tracks = 1;
}

void psz_reset(psz_state *s) {
    const psz_config cfg = s->cfg;
    memset(s, 0, sizeof *s);
    s->cfg = cfg;
    one_empty_track(s);
}

void psz_init(psz_state *s, const psz_config *cfg) {
    memset(s, 0, sizeof *s);
    s->cfg = cfg ? *cfg : psz_default_config();
    if (s->cfg.shift > PSZ_HISTORY / 2 - PSZ_HALF - 2) s->cfg.shift = PSZ_HISTORY / 2 - PSZ_HALF - 2;
    if (s->cfg.shift < 0) s->cfg.shift = 0;
    one_empty_track(s);
}

static double clampd(double v, double lim) { return v > lim ? lim : (v < -lim ? -lim : v); }

static const double *past(const psz_state *s, uint64_t index) { return s->history[index & (PSZ_HISTORY - 1)]; }

// How strongly the signal shows a step of `step` whose first sample is `at`, against no step there: a straight line with
// and without the step, over PSZ_HALF samples on each side. `expected` is what a step that is there gives on average, and
// `misfit` how far the step found is from the right size (chi square, three axes). False where the head moves too much to
// tell.
static bool step_evidence(const psz_state *s, uint64_t at, const double step[3], double *evidence, double *expected, double *misfit) {
    const int n = 2 * PSZ_HALF;
    // the line's and the step's shapes, and the step's estimator with the line taken out
    double tt = 0, tu = 0;
    for (int i = 0; i < n; i++) {
        const double t = (i + 0.5 - PSZ_HALF) / PSZ_HALF, u = i < PSZ_HALF ? -0.5 : 0.5;
        tt += t * t;
        tu += t * u;
    }
    const double slope = tu / tt;
    double hh = 0;
    for (int i = 0; i < n; i++) {
        const double h = (i < PSZ_HALF ? -0.5 : 0.5) - slope * (i + 0.5 - PSZ_HALF) / PSZ_HALF;
        hh += h * h;
    }
    double sum = 0, due = 0, chi = 0;
    for (int ax = 0; ax < 3; ax++) {
        double mean = 0, along = 0, size = 0;
        for (int i = 0; i < n; i++) {
            const double v = past(s, at - PSZ_HALF + (uint64_t)i)[ax], t = (i + 0.5 - PSZ_HALF) / PSZ_HALF;
            mean += v;
            along += v * t;
            size += v * ((i < PSZ_HALF ? -0.5 : 0.5) - slope * t);
        }
        mean /= n;
        size /= hh;
        along = (along - size * tu) / tt;
        double left = 0;
        for (int i = 0; i < n; i++) {
            const double v = past(s, at - PSZ_HALF + (uint64_t)i)[ax], t = (i + 0.5 - PSZ_HALF) / PSZ_HALF;
            const double r = v - mean - along * t - size * (i < PSZ_HALF ? -0.5 : 0.5);
            left += r * r;
        }
        double sd = sqrt(left / (n - 3));
        if (sd > s->cfg.rough * s->cfg.noise[ax]) return false;
        if (sd < 0.7 * s->cfg.noise[ax]) sd = 0.7 * s->cfg.noise[ax];
        const double var = sd * sd / hh, miss = size - step[ax];
        sum += (size * size - miss * miss) / (2.0 * var);
        due += step[ax] * step[ax] / (2.0 * var);
        chi += miss * miss / (var + 0.01 * step[ax] * step[ax]); // the step itself is known to a tenth
    }
    *evidence = sum;
    *expected = due;
    *misfit = chi;
    return true;
}

// What was added up is not to be trusted any more: from here on as delivered, until the next true rest and a new proof.
static void stop(psz_state *s) {
    s->st.proven = s->st.known = s->st.active = false;
    s->st.score = 0;
    s->st.stopped++;
}

// The step of track `t` that was due: looked for at its sample, and where a gap leaves the glasses' count open by a few
// samples, around it; seen off its place, the track's count moves with it.
static void check_step(const psz_state *s, psz_track *t) {
    t->expecting = false;
    const double *z = t->step;
    const double step[3] = {-z[0], -z[1], -z[2]}; // what comes off shows as its opposite
    double here = 0, best = 0, due = 0, chi = 0;
    int where = 0;
    const bool clear = step_evidence(s, t->step_at, step, &here, &due, &chi);
    const bool telling = clear && due >= PSZ_TELLING;
    best = here;
    const int from = t->early < s->cfg.shift ? -t->early : -s->cfg.shift;
    const int to = t->late < s->cfg.shift ? t->late : s->cfg.shift;
    for (int d = from; telling && d <= to; d++) {
        double e, unused, chi_there;
        if (d == 0 || !step_evidence(s, t->step_at + (uint64_t)(int64_t)d, step, &e, &unused, &chi_there)) continue;
        e -= 1.5; // the price of looking in more than one place
        if (e > best + 2.0) {
            best = e;
            where = d;
            chi = chi_there;
        }
    }
    if (clear) t->score += clampd(best, s->cfg.evidence_max);
    if (where != 0 && best > 0 && t->count > where) {
        t->count -= where;
        t->early += where;
        t->late -= where;
    }
    t->told = telling;
    if (!telling) return;
    // Do these glasses follow the rule at all? Against it: no step here, or a step of some other size. (4: a size that is
    // right by chance is about this unlikely, as a logarithm.)
    const double size = 4.0 - chi / 2.0;
    t->fit = -log((exp(-clampd(best, 50)) + exp(-clampd(size, 50))) / 2.0);
    if (t->fit > s->cfg.fits) t->fit = s->cfg.fits;
    if (t->fit < -s->cfg.misfits) t->fit = -s->cfg.misfits;
}

// The best reading's last zeroing as evidence for or against the rule, once every reading has had time to look for its own.
static void book(psz_state *s, const psz_track *t) {
    s->booked = t->step_at;
    if (!t->told) {
        s->st.unclear++;
        return;
    }
    if (t->fit > 0) s->st.seen++;
    else s->st.absent++;
    s->st.score = clampd(s->st.score + t->fit, s->cfg.sure);
    if (s->st.score >= s->cfg.proof) s->st.proven = true;
    if (s->st.score <= s->cfg.no_proof && s->st.proven) stop(s);
}

// What the glasses did since the last reading that arrived, as far as the readings tell.
typedef struct {
    int counted;     // readings they took, this one included
    int early, late; // ... or up to this many more, or this many fewer
    bool bump;       // the accelerometer jumped,
    int since;       // ... and they took this many readings after the jump
    bool fast;       // this reading is over the limit on the turn rate
} arrival;

// One reading of the past takes in what arrived: the glasses' rule. True when a zeroing fell due; `past_it` says whether
// this reading came after it and already shows it (else the next one is the first that does).
static bool step_track(const psz_config *c, psz_track *t, const double g[3], const arrival *a, bool *past_it) {
    if (a->bump) {
        t->calm = a->since;
        t->early = a->early;
        t->late = a->late;
        t->count = t->samples = 0;
        memset(t->sum, 0, sizeof t->sum);
        return false;
    }
    t->early += a->early;
    t->late += a->late;
    int averaged = a->counted; // how many of the readings go into the average
    if (t->calm < c->wait) {
        t->calm += a->counted;
        averaged = t->calm - c->wait + 1; // the one that completes the wait does
        if (averaged <= 0) return false;
    }
    if (a->fast) {
        t->count = t->samples = 0;
        memset(t->sum, 0, sizeof t->sum);
        averaged = 1;
    }
    t->count += averaged;
    const int over = t->count - c->window; // readings past the end of the average
    if (over <= 0 || t->samples == 0) {
        for (int i = 0; i < 3; i++) t->sum[i] += g[i];
        t->samples++;
    }
    if (over < 0) return false;
    for (int i = 0; i < 3; i++) {
        t->step[i] = t->sum[i] / t->samples;
        t->zero[i] += t->step[i];
        t->sum[i] = over > 0 ? g[i] : 0;
    }
    t->count = over;
    t->samples = over > 0 ? 1 : 0;
    *past_it = over > 0;
    return true;
}

static void cross(const double a[3], const double b[3], double out[3]) {
    out[0] = a[1] * b[2] - a[2] * b[1];
    out[1] = a[2] * b[0] - a[0] * b[2];
    out[2] = a[0] * b[1] - a[1] * b[0];
}

// What one reading of the past has to add to this sample. The zeroing due with this one shows from the next one on.
static void zero_now(const psz_state *s, const psz_track *t, double zero[3]) {
    const bool next = t->expecting && t->step_at == s->index;
    for (int i = 0; i < 3; i++) zero[i] = t->zero[i] - (next ? t->step[i] : 0.0);
}

// Gravity as a witness: each reading carries a level along with its own corrected gyroscope, and the accelerometer says
// how far it is off. Where two readings differ by a turn rate, the wrong one leans by it.
static void weigh_level(const psz_state *s, psz_track *t, const double g[3], const float acc[3], double dt) {
    const psz_config *c = &s->cfg;
    const double size = sqrt((double)acc[0] * acc[0] + (double)acc[1] * acc[1] + (double)acc[2] * acc[2]);
    const bool calm = fabs(size - 9.80665) < c->level_band;
    double *up = t->up;
    if (up[0] == 0 && up[1] == 0 && up[2] == 0) {
        for (int i = 0; calm && i < 3; i++) up[i] = acc[i] / size;
        return;
    }
    double turn[3], move[3], off[3], along = 0;
    zero_now(s, t, turn);
    for (int i = 0; i < 3; i++) turn[i] += g[i] + t->lean[i];
    cross(up, turn, move); // a direction that stands still in the room, seen from the turning glasses
    for (int i = 0; i < 3; i++) up[i] += move[i] * dt;
    if (calm) {
        for (int i = 0; i < 3; i++) along += (acc[i] / size - up[i]) * up[i];
        for (int i = 0; i < 3; i++) off[i] = acc[i] / size - up[i] - along * up[i];
        cross(off, up, move); // the turn that would explain it
        for (int i = 0; i < 3; i++) {
            up[i] += off[i] * dt / c->settle_s;
            t->lean[i] += move[i] * dt / (c->settle_s * c->lean_s);
            t->score -= c->level_weight * off[i] * off[i] * dt;
        }
    }
    const double n = sqrt(up[0] * up[0] + up[1] * up[1] + up[2] * up[2]);
    for (int i = 0; i < 3; i++) up[i] /= n;
}

// Two readings in the same place have the same future. Where their zeros are alike as well they become one, weighted by
// how likely each is.
static bool alike(const psz_config *c, const psz_track *a, const psz_track *b) {
    if (a->calm != b->calm || a->count != b->count || a->expecting || b->expecting) return false;
    double apart = 0;
    for (int i = 0; i < 3; i++) apart += (a->zero[i] - b->zero[i]) * (a->zero[i] - b->zero[i]);
    return apart < c->same * c->same;
}

static void join(psz_track *into, const psz_track *from) {
    const double other = 1.0 / (1.0 + exp(into->score - from->score));
    for (int i = 0; i < 3; i++) into->zero[i] += other * (from->zero[i] - into->zero[i]);
    into->score -= log(1.0 - other);
}

// Keeps the readings worth following, the best one first: `all` holds `n` of them.
static void settle(psz_state *s, psz_track *all, int n) {
    for (int i = 1; i < n; i++) // best first
        for (int k = i; k > 0 && all[k].score > all[k - 1].score; k--) {
            const psz_track t = all[k];
            all[k] = all[k - 1];
            all[k - 1] = t;
        }
    int kept = 0;
    for (int i = 0; i < n; i++) {
        bool keep = all[i].score > all[0].score - s->cfg.doubt;
        for (int k = 0; keep && k < kept; k++)
            if (alike(&s->cfg, &s->track[k], &all[i])) {
                join(&s->track[k], &all[i]);
                keep = false;
            }
        if (keep && kept < PSZ_TRACKS) s->track[kept++] = all[i];
    }
    s->tracks = kept;
    if (kept == 0 || !isfinite(all[0].score)) { // nothing to follow is left: start over at the next rest
        one_empty_track(s);
        s->st.known = false;
        s->st.lost++;
        return;
    }
    // the score is relative: keep the best one's at zero
    double top = s->track[0].score;
    for (int i = 1; i < kept; i++) top = fmax(top, s->track[i].score);
    for (int i = 0; i < kept; i++) s->track[i].score -= top;
}

// What the glasses have taken off, as far as it is known: the mean of the readings, each with its likelihood.
static void mean_zero(const psz_state *s, double zero[3]) {
    double sum = 0;
    memset(zero, 0, 3 * sizeof *zero);
    for (int k = 0; k < s->tracks; k++) {
        const double w = exp(s->track[k].score);
        double z[3];
        zero_now(s, &s->track[k], z);
        for (int i = 0; i < 3; i++) zero[i] += w * z[i];
        sum += w;
    }
    for (int i = 0; i < 3; i++) zero[i] /= sum;
}

// The newest reading with the glasses' zeroing undone, while the correction is on.
static void give_back(const psz_state *s, const double g[3], float out[3]) {
    if (!s->st.active) return;
    double zero[3];
    mean_zero(s, zero);
    for (int i = 0; i < 3; i++) out[i] = (float)(g[i] + zero[i]);
}

void psz_feed(psz_state *s, const float acc[3], const float gyro[3], uint64_t ts, uint64_t arrived, float out[3]) {
    const psz_config *c = &s->cfg;
    memcpy(out, gyro, 3 * sizeof *out);
    for (int i = 0; i < 3; i++)
        if (!isfinite(acc[i]) || !isfinite(gyro[i])) return;
    for (int i = 0; i < 3; i++)
        if (fabs((double)gyro[i]) > c->possible) return;
    const double g[3] = {gyro[0], gyro[1], gyro[2]};

    const double wait = arrived > s->last_arrived && s->last_arrived ? (double)(arrived - s->last_arrived) * 1e-9 : 0.0;
    const double wait_before = s->last_wait;
    s->last_arrived = arrived;
    s->last_wait = wait;
    if (s->have_last && ts == s->last_ts) { // the same reading once more: the glasses' sensor stands still
        s->stalled = true;
        give_back(s, g, out);
        return;
    }
    int steps = 1; // of the glasses' sampling since the last reading that arrived
    double change = 0;
    if (s->have_last) {
        // a clock that went back: anything may have happened
        const double k = ts >= s->last_ts ? (double)(ts - s->last_ts) * 1e-9 / c->sample_s : 1e6;
        steps = k < 1.6 ? 1 : (k > 1e6 ? 1000000 : (int)(k + 0.5));
        for (int i = 0; i < 3; i++) {
            const double d = fabs((double)acc[i] - (double)s->last_acc[i]);
            if (d > change) change = d;
        }
    }
    const bool stall = s->stalled && steps > 1;
    s->stalled = false;
    s->have_last = true;
    s->last_ts = ts;
    memcpy(s->last_acc, acc, sizeof s->last_acc);

    if (steps > c->lost_max) { // what the glasses did meanwhile is not known
        one_empty_track(s);
        s->st.known = false;
        s->st.lost++;
        steps = 1;
    }

    // What the glasses did meanwhile: `a`, and where it is open `b` instead.
    arrival a = {.counted = steps}, b = {0};
    bool open = false;
    double cost_a = 0, cost_b = 0;
    if (stall && steps > 1) {
        // No reading was taken. The one the glasses take at its end is not sent, and it feels the whole change.
        a.bump = change > c->bump;
        a.counted = 2;
        a.since = 1;
        a.early = a.bump ? 1 : steps - 2;
        a.late = 1;
    } else if (change > c->bump * steps) {
        a.bump = true;
        a.early = steps - 1; // in any of the samples that were lost
    } else if (steps == 2) {
        // One sample missing. The glasses had it (a), and it was lost on the way; or they never took it (b), and the change
        // came at one go. The second kind shows in the arrivals: the glasses were late with the reading before it.
        const double late = 1.3 * c->sample_s;
        open = true;
        b.counted = 1;
        b.bump = change > c->bump;
        if (wait_before > late && wait > 0 && wait < late) {
            cost_a = c->arrival;
        } else if (wait > 0 && wait_before > 0) {
            cost_b = b.bump ? c->hidden : c->arrival; // a bump in the lost one, or right after it, looks like (b)
            b.early = b.bump ? 1 : 0;
        }
    } else if (steps > 2) {
        // Two or more missing: lost on the way, the glasses had them. There may have been a bump among them.
        a.late = steps - 1;
        open = change > c->bump;
        b.bump = true;
        b.early = steps - 1;
        cost_b = c->long_gap;
    }
    a.fast = b.fast = fmax(fabs(g[0]), fmax(fabs(g[1]), fabs(g[2]))) > c->fast;

    memcpy(s->history[s->index & (PSZ_HISTORY - 1)], g, sizeof g);
    psz_track all[2 * PSZ_TRACKS];
    int n = 0;
    for (int i = 0; i < s->tracks; i++) {
        const int ways = open ? 2 : 1;
        for (int way = 0; way < ways; way++) {
            psz_track *t = &all[n++];
            bool past_it = false;
            *t = s->track[i];
            t->score -= way ? cost_b : cost_a;
            if (step_track(c, t, g, way ? &b : &a, &past_it)) {
                t->expecting = true;
                t->told = false;
                t->step_at = s->index + (past_it ? 0 : 1);
                t->zeroed = ts;
                if (n == 1) s->st.zeroings++;
            }
        }
    }
    if (open) s->st.forks++;
    s->index++;
    for (int i = 0; i < n; i++) {
        psz_track *t = &all[i];
        if (t->expecting && s->index >= t->step_at + (uint64_t)(PSZ_HALF + c->shift)) check_step(s, t);
        weigh_level(s, t, g, acc, steps * c->sample_s);
    }
    settle(s, all, n);
    const psz_track *t = &s->track[0];
    if (t->zeroed && !t->expecting && t->step_at > s->booked && s->index >= t->step_at + PSZ_HISTORY) book(s, t);

    const bool was = s->st.active;
    s->st.active = s->st.known && s->st.proven;
    if (s->st.active && !was) s->active_since = ts;
    mean_zero(s, s->st.zero);
    const double *lean = s->track[0].lean;
    s->st.lean = sqrt(lean[0] * lean[0] + lean[1] * lean[1] + lean[2] * lean[2]);
    give_back(s, g, out);
}

bool psz_found_on(int board_id, const char *firmware_date) {
    static const char date[] = "May 16 2025";
    return board_id == 0x35 && firmware_date && strncmp(firmware_date, date, sizeof date - 1) == 0;
}

void psz_trust(psz_state *s) {
    s->st.proven = true;
    s->st.score = s->cfg.proof;
}

void psz_still(psz_state *s, double still_s) {
    if (!s->track[0].zeroed) return;
    const double since = (double)(s->last_ts - s->track[0].zeroed) * 1e-9;
    // the whole average, not only its end, lies within the stillness
    if (since + s->cfg.window * s->cfg.sample_s > still_s) return;
    const double *z = s->track[0].zero; // after a zeroing: the corrected reading's average, so what the sensor's zero did
    const double off = sqrt(z[0] * z[0] + z[1] * z[1] + z[2] * z[2]);
    if (s->st.known && off < s->cfg.settled) return;
    if (s->st.known && still_s < s->cfg.long_still_s && off > s->cfg.drift) return;
    for (int i = 0; i < 3 && s->st.known; i++) s->st.moved[i] += z[i];
    for (int i = 0; i < s->tracks; i++) memset(s->track[i].zero, 0, sizeof s->track[i].zero);
    if (!s->st.known) s->st.anchors++;
    s->st.known = true;
}

void psz_tilt(psz_state *s, double rate) {
    if ((double)(s->last_ts - s->active_since) * 1e-9 < s->cfg.tilt_settle_s) return;
    if (s->st.active && rate > s->cfg.tilt_max) stop(s);
}

void psz_get_status(const psz_state *s, psz_status *out) { *out = s->st; }
