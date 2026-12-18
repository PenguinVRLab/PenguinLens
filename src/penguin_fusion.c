// Copyright 2026, Patrick Carey
// SPDX-License-Identifier: BSL-1.0
//
// PenguinLens orientation filter; see include/penguin_fusion.h.
// Part of PenguinLens's RayNeo core, under BSL-1.0 (LICENSE).

#include "penguin_fusion.h"

#include <math.h>
#include <string.h>

#define PF_DEG (M_PI / 180.0)

pf_config pf_default_config(void) {
    pf_config c;
    c.block_s = 0.1;
    c.window_blocks = 30;
    c.gyro_range_max = 0.42 * PF_DEG;
    c.acc_range_max = 0.015;
    c.mean_gate = 0.02 * PF_DEG;
    c.long_rest_s = 10.0;
    c.long_gate = 0.1 * PF_DEG;
    c.bias_tau_s = 60.0;
    c.step_max = 0.01 * PF_DEG;
    c.bias_max = 0.3 * PF_DEG;
    c.tau_acc_s = 3.0;
    c.gap_max_s = 0.05;
    c.tilt_window_s = 10.0;
    return c;
}

static void q_mul(const double a[4], const double b[4], double out[4]) {
    const double x = a[3] * b[0] + a[0] * b[3] + a[1] * b[2] - a[2] * b[1];
    const double y = a[3] * b[1] - a[0] * b[2] + a[1] * b[3] + a[2] * b[0];
    const double z = a[3] * b[2] + a[0] * b[1] - a[1] * b[0] + a[2] * b[3];
    const double w = a[3] * b[3] - a[0] * b[0] - a[1] * b[1] - a[2] * b[2];
    out[0] = x;
    out[1] = y;
    out[2] = z;
    out[3] = w;
}

static void q_norm(double q[4]) {
    const double n = sqrt(q[0] * q[0] + q[1] * q[1] + q[2] * q[2] + q[3] * q[3]);
    if (n < 1e-12) {
        q[0] = q[1] = q[2] = 0;
        q[3] = 1;
        return;
    }
    for (int i = 0; i < 4; i++) q[i] /= n;
}

// v' = q v q*
static void q_rot(const double q[4], const double v[3], double out[3]) {
    const double x = q[0], y = q[1], z = q[2], w = q[3];
    const double tx = 2 * (y * v[2] - z * v[1]);
    const double ty = 2 * (z * v[0] - x * v[2]);
    const double tz = 2 * (x * v[1] - y * v[0]);
    out[0] = v[0] + w * tx + (y * tz - z * ty);
    out[1] = v[1] + w * ty + (z * tx - x * tz);
    out[2] = v[2] + w * tz + (x * ty - y * tx);
}

static void clear_rest(pf_state *s) {
    s->block_open = false;
    s->block_broken = false;
    s->block_n = 0;
    memset(s->sum_g, 0, sizeof s->sum_g);
    memset(s->sum_a, 0, sizeof s->sum_a);
    s->ring_n = 0;
    s->ring_head = 0;
    s->still_blocks = 0;
    s->since_update = 0;
    s->st.resting = false;
    s->st.still_s = 0;
}

void pf_reset(pf_state *s) {
    const pf_config cfg = s->cfg;
    memset(s, 0, sizeof *s);
    s->cfg = cfg;
    s->gq[3] = 1;
    s->aq[3] = 1;
    s->tilt_time[0] = 1e9; // nothing to measure from yet
}

void pf_init(pf_state *s, const pf_config *cfg) {
    memset(s, 0, sizeof *s);
    s->cfg = cfg ? *cfg : pf_default_config();
    if (s->cfg.window_blocks < 2) s->cfg.window_blocks = 2;
    if (s->cfg.window_blocks > PF_MAX_BLOCKS) s->cfg.window_blocks = PF_MAX_BLOCKS;
    s->gq[3] = 1;
    s->aq[3] = 1;
    s->tilt_time[0] = 1e9; // nothing to measure from yet
}

static __attribute__((unused)) double clampd(double v, double lim) { return v > lim ? lim : (v < -lim ? -lim : v); }

// How fast the tilt correction turned over the last window, taken afresh every half window.
static void tilt_rate(pf_state *s, double dt) {
    for (int k = 0; k < 2; k++) s->tilt_time[k] += dt;
    if (s->tilt_time[1] < 0.5 * s->cfg.tilt_window_s) return;
    if (s->tilt_time[0] < 2.0 * s->cfg.tilt_window_s) { // not before a whole window has passed
        const double *f = s->tilt_from[0], back[4] = {-f[0], -f[1], -f[2], f[3]};
        double d[4];
        q_mul(s->aq, back, d);
        const double v = sqrt(d[0] * d[0] + d[1] * d[1] + d[2] * d[2]);
        s->st.tilt_rate = 2.0 * atan2(v, fabs(d[3])) / s->tilt_time[0];
    }
    memcpy(s->tilt_from[0], s->tilt_from[1], sizeof s->tilt_from[0]);
    s->tilt_time[0] = s->tilt_time[1];
    memcpy(s->tilt_from[1], s->aq, sizeof s->tilt_from[1]);
    s->tilt_time[1] = 0;
}

// One finished block of means enters the window; the window decides rest and, at most once per window length,
// one limited bias update.
static void push_block(pf_state *s, const double g[3], const double a[3]) {
    const pf_config *c = &s->cfg;
    const int n = c->window_blocks;
    memcpy(s->ring_g[s->ring_head], g, sizeof(double) * 3);
    memcpy(s->ring_a[s->ring_head], a, sizeof(double) * 3);
    s->ring_head = (s->ring_head + 1) % n;
    if (s->ring_n < n) s->ring_n++;
    if (s->ring_n < n) return;

    bool still = true;
    double mean[3] = {0, 0, 0};
    for (int ax = 0; ax < 3 && still; ax++) {
        double gmin = s->ring_g[0][ax], gmax = gmin, amin = s->ring_a[0][ax], amax = amin, sum = 0;
        for (int i = 0; i < n; i++) {
            const double gv = s->ring_g[i][ax], av = s->ring_a[i][ax];
            if (gv < gmin) gmin = gv;
            if (gv > gmax) gmax = gv;
            if (av < amin) amin = av;
            if (av > amax) amax = av;
            sum += gv;
        }
        mean[ax] = sum / n;
        if (gmax - gmin > c->gyro_range_max || amax - amin > c->acc_range_max) still = false;
    }

    if (!still) {
        s->still_blocks = 0;
        s->since_update = 0;
        s->st.resting = false;
        s->st.still_s = 0;
        return;
    }
    if (!s->st.resting) s->st.rest_entries++;
    s->st.resting = true;
    s->still_blocks++;
    s->st.still_s = (s->still_blocks + n - 1) * c->block_s;

    // non-overlapping windows: the first full still window, then every window length after it
    if (s->still_blocks != 1 && ++s->since_update < n) return;
    s->since_update = 0;

    double worst = 0;
    for (int ax = 0; ax < 3; ax++) {
        const double d = fabs(mean[ax] - s->bias[ax]);
        if (d > worst) worst = d;
    }
    const bool long_rest = s->st.still_s >= c->long_rest_s;
    if (!(worst <= c->mean_gate || (long_rest && worst <= c->long_gate))) {
        s->st.rejected++;
        return;
    }
    double gain = n * c->block_s / c->bias_tau_s;
    if (gain > 1.0) gain = 1.0;
    for (int ax = 0; ax < 3; ax++) {
        double step = mean[ax] - s->bias[ax];
        step = clampd(step * gain, c->step_max);
        s->bias[ax] += step;
        s->bias[ax] = clampd(s->bias[ax], c->bias_max);
        s->st.last_step[ax] = step;
    }
    s->st.updates++;
}

void pf_ingest(pf_state *s, const float acc_f[3], const float gyro_f[3], uint64_t ts) {
    const pf_config *c = &s->cfg;
    double acc[3] = {acc_f[0], acc_f[1], acc_f[2]};
    double gyro[3] = {gyro_f[0], gyro_f[1], gyro_f[2]};
    for (int i = 0; i < 3; i++) {
        if (!isfinite(acc[i]) || !isfinite(gyro[i])) return;
    }
    s->st.samples++;

    double dt = 0;
    bool gap = false;
    if (s->have_ts) {
        if (ts <= s->last_ts) {
            gap = true; // a repeated or backward timestamp: nothing to integrate
        } else {
            dt = (double)(ts - s->last_ts) * 1e-9;
            if (dt > c->gap_max_s) {
                gap = true; // what the head did meanwhile is unknown; do not invent it
                dt = 0;
            }
        }
        if (gap) s->st.gaps++;
    }
    s->have_ts = true;
    s->last_ts = ts; // also after a backward step: a device clock that restarted costs one sample

    // 1. strapdown integration of the gyro, bias removed
    if (dt > 0) {
        const double w[3] = {gyro[0] - s->bias[0], gyro[1] - s->bias[1], gyro[2] - s->bias[2]};
        const double rate = sqrt(w[0] * w[0] + w[1] * w[1] + w[2] * w[2]);
        const double ang = rate * dt;
        if (ang > 1e-14) {
            const double sh = sin(ang * 0.5) / rate;
            const double dq[4] = {w[0] * sh, w[1] * sh, w[2] * sh, cos(ang * 0.5)};
            q_mul(s->gq, dq, s->gq);
            q_norm(s->gq);
        }
    }

    // 2. the accelerometer, low-passed in the gyro's frame (where a resting reading is constant while the head turns)
    const double an = sqrt(acc[0] * acc[0] + acc[1] * acc[1] + acc[2] * acc[2]);
    if (an > 1e-6) {
        double ai[3];
        q_rot(s->gq, acc, ai);
        if (!s->have_acc) {
            memcpy(s->lp1, ai, sizeof ai);
            memcpy(s->lp2, ai, sizeof ai);
            s->have_acc = true;
        } else if (dt > 0) {
            // warm-up: a running mean until one time constant has passed, then two one-pole stages
            s->lp_time += dt;
            const double tau = s->lp_time < c->tau_acc_s ? s->lp_time : c->tau_acc_s;
            const double k = dt / (0.5 * tau + dt);
            for (int i = 0; i < 3; i++) {
                s->lp1[i] += k * (ai[i] - s->lp1[i]);
                s->lp2[i] += k * (s->lp1[i] - s->lp2[i]);
            }
        }

        // 3. tilt-only correction: turn the filtered "up" onto +y about a horizontal axis
        double ae[3];
        q_rot(s->aq, s->lp2, ae);
        const double n = sqrt(ae[0] * ae[0] + ae[1] * ae[1] + ae[2] * ae[2]);
        if (n > 1e-9) {
            ae[0] /= n;
            ae[1] /= n;
            ae[2] /= n;
            double corr[4];
            const double w = sqrt((ae[1] + 1.0) * 0.5);
            if (w > 1e-6) {
                corr[0] = -0.5 * ae[2] / w;
                corr[1] = 0.0;
                corr[2] = 0.5 * ae[0] / w;
                corr[3] = w;
            } else {
                corr[0] = 1.0; // upside down: half a turn about a horizontal axis
                corr[1] = corr[2] = corr[3] = 0.0;
            }
            q_mul(corr, s->aq, s->aq);
            q_norm(s->aq);
        }
    }

    tilt_rate(s, dt);

    // 4. the rest detector, on block means
    if (gap) {
        clear_rest(s);
        return;
    }
    if (!s->block_open) {
        s->block_open = true;
        s->block_start = ts;
        s->block_n = 0;
        memset(s->sum_g, 0, sizeof s->sum_g);
        memset(s->sum_a, 0, sizeof s->sum_a);
    }
    for (int i = 0; i < 3; i++) {
        s->sum_g[i] += gyro[i];
        s->sum_a[i] += acc[i];
    }
    s->block_n++;
    if ((double)(ts - s->block_start) * 1e-9 >= c->block_s && s->block_n > 0) {
        double g[3], a[3];
        for (int i = 0; i < 3; i++) {
            g[i] = s->sum_g[i] / (double)s->block_n;
            a[i] = s->sum_a[i] / (double)s->block_n;
        }
        s->block_open = false;
        push_block(s, g, a);
    }
}

void pf_get(const pf_state *s, float out[4]) {
    double q[4];
    q_mul(s->aq, s->gq, q);
    q_norm(q);
    for (int i = 0; i < 4; i++) out[i] = (float)q[i];
}

void pf_get_status(const pf_state *s, pf_status *out) {
    *out = s->st;
    memcpy(out->bias, s->bias, sizeof s->bias);
}
