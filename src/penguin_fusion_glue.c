// Copyright 2026, Patrick Carey
// SPDX-License-Identifier: BSL-1.0
//
// The orientation filter's place in the core; see include/penguin_fusion_glue.h.
// Part of PenguinLens's RayNeo core, under BSL-1.0 (LICENSE).

#include "penguin_fusion_glue.h"

#include "penguin_compass.h"
#include "penguin_fusion.h"
#include "penguin_rayneo_host.h"
#include "penguin_selfzero.h"

#include <ctype.h>
#include <dirent.h>
#include <libgen.h>
#include <math.h>
#include <stdatomic.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <sys/stat.h>
#include <time.h>
#include <unistd.h>

#define PFG_LOG_MAX_BYTES (256l * 1024 * 1024)
// kept logs of earlier connections: the oldest go once these are passed (the current log is not counted)
#define PFG_LOG_KEEP_BYTES (1024l * 1024 * 1024)
#define PFG_LOG_KEEP_FILES 32
#ifndef PFG_REPORT_NS // a test's build reports more often
#define PFG_REPORT_NS 60000000000ull
#endif

typedef struct __attribute__((packed)) {
    uint64_t host_ns;
    uint64_t dev_ns;
    float acc[3], gyro[3], mag[3];
    float in_q[4], own_q[4];
    float bias[3];
    uint8_t resting;
    uint8_t kind;
    uint16_t flags;
} pfg_record;
_Static_assert(sizeof(pfg_record) == PFG_LOG_RECORD_SIZE, "the full-rate record is 100 bytes");

static int decided = 0; // 0 = not yet, 1 = yes
static atomic_int own_active = 0; // read by other threads (pfg_own_active)
static pf_state filter;
static psz_state selfzero; // undoes what the glasses do to their own gyroscope, before the filter sees it
static bool undo = true;  // PENGUIN_RAYNEO_DRIFT_FIX=off: the gyroscope as the glasses send it
static bool was_active = false, was_proven = false;
static pmg_state compass; // holds the heading, once the compass is seen to follow the gyroscope
static bool use_compass = true; // PENGUIN_RAYNEO_COMPASS=off: the heading is the gyroscope's alone
static bool compass_held = false;
static unsigned long gaps_seen = 0;
static uint64_t last_ts = 0;
#define GAP_DPS 30.0 // how fast a head may turn unseen
static float temperature = 0;
static uint64_t arrival = 0;         // of the next sample, 0 = now
static atomic_int glasses_known = 0; // they say they run the firmware the rule is known to match
static bool trusted = false;         // ... and this connection's correction has been told
static FILE *out = NULL;
static long written = 0;
static int log_state = 0; // 0 = not decided, 1 = logging, -1 = off
static uint64_t last_report = 0;
static unsigned long since_flush = 0;

static uint64_t mono_ns(void) {
    struct timespec t;
    clock_gettime(CLOCK_MONOTONIC, &t);
    return (uint64_t)t.tv_sec * 1000000000ull + (uint64_t)t.tv_nsec;
}

static bool says_off(const char *value) {
    static const char *const words[] = {"off", "0", "no", "false"};
    for (size_t i = 0; value && i < sizeof words / sizeof words[0]; i++) {
        const char *v = value, *w = words[i];
        while (*w && tolower((unsigned char)*v) == *w) v++, w++;
        if (!*w && !*v) return true;
    }
    return false;
}

static void start_filter(void) {
    plh_log_info("penguin_fusion: the filter starts\n");
    pf_init(&filter, NULL);
    psz_init(&selfzero, NULL);
    undo = !says_off(getenv("PENGUIN_RAYNEO_DRIFT_FIX"));
    if (undo)
        plh_log_info("penguin_selfzero: on: waiting until the glasses have lain still for 3 s and their own zeroing is "
                     "seen; PENGUIN_RAYNEO_DRIFT_FIX=off switches it off\n");
    else
        plh_log_info("penguin_selfzero: off (PENGUIN_RAYNEO_DRIFT_FIX): the gyroscope is used as the glasses send it\n");
    pmg_init(&compass, NULL);
    use_compass = !says_off(getenv("PENGUIN_RAYNEO_COMPASS"));
    if (use_compass)
        plh_log_info("penguin_compass: on: the glasses' compass holds the heading once it is seen to follow the gyroscope; "
                     "PENGUIN_RAYNEO_COMPASS=off switches it off\n");
    else
        plh_log_info("penguin_compass: off (PENGUIN_RAYNEO_COMPASS): the heading is the gyroscope's alone\n");
    compass_held = false;
    gaps_seen = 0;
    last_ts = 0;
    was_active = was_proven = trusted = false;
    decided = 1;
}

// Every connection's log is kept, because one run can span several connections (a USB drop, the recovery's
// steps): <path> becomes <path>.<N>, N one above the highest kept, so the numbers run in time order. The oldest go
// once the kept ones pass PFG_LOG_KEEP_BYTES or PFG_LOG_KEEP_FILES.
static void keep_previous_log(const char *path) {
    char dcopy[1024], bcopy[1024];
    snprintf(dcopy, sizeof dcopy, "%s", path);
    snprintf(bcopy, sizeof bcopy, "%s", path);
    const char *dir = dirname(dcopy), *base = basename(bcopy);
    const size_t bl = strlen(base);
    long idx[PFG_LOG_KEEP_FILES * 4];
    long size[PFG_LOG_KEEP_FILES * 4];
    int n = 0;
    long top = 0;
    DIR *d = opendir(dir);
    if (d) {
        struct dirent *e;
        while ((e = readdir(d)) != NULL) {
            if (strncmp(e->d_name, base, bl) != 0 || e->d_name[bl] != '.') continue;
            char *end = NULL;
            const long k = strtol(e->d_name + bl + 1, &end, 10);
            if (k <= 0 || !end || *end != '\0') continue;
            if (k > top) top = k;
            if (n < (int)(sizeof idx / sizeof idx[0])) {
                char p[1300];
                struct stat ks;
                snprintf(p, sizeof p, "%s/%s", dir, e->d_name);
                idx[n] = k;
                size[n] = stat(p, &ks) == 0 ? (long)ks.st_size : 0;
                n++;
            }
        }
        closedir(d);
    }
    char next[1100];
    snprintf(next, sizeof next, "%s.%ld", path, top + 1);
    struct stat cur;
    const long cur_size = stat(path, &cur) == 0 ? (long)cur.st_size : 0;
    if (rename(path, next) != 0) {
        plh_log_error("penguin_fusion: cannot keep the previous full-rate log as %s\n", next);
        return;
    }
    // prune, newest first: the just-kept log counts, then the others by falling number
    long total = cur_size;
    int files = 1;
    for (;;) {
        int best = -1;
        for (int i = 0; i < n; i++)
            if (idx[i] > 0 && (best < 0 || idx[i] > idx[best])) best = i;
        if (best < 0) break;
        total += size[best];
        files++;
        if (total > PFG_LOG_KEEP_BYTES || files > PFG_LOG_KEEP_FILES) {
            char p[1100];
            snprintf(p, sizeof p, "%s.%ld", path, idx[best]);
            unlink(p);
        }
        idx[best] = 0;
    }
}

static void decide_log(void) {
    char path[1024] = "";
    const char *env = getenv("PENGUIN_IMU_FULL");
    if (env && *env) {
        snprintf(path, sizeof path, "%s", env);
    } else {
        char *flag = plh_state_path("imu_full.enable");
        if (flag && access(flag, F_OK) == 0) {
            char *p = plh_state_path("imu_full.bin");
            if (p) snprintf(path, sizeof path, "%s", p);
            free(p);
        }
        free(flag);
    }
    log_state = -1;
    if (!path[0]) return;

    struct stat st;
    if (stat(path, &st) == 0 && st.st_size > 0) {
        keep_previous_log(path);
    }
    out = fopen(path, "wb");
    if (!out) {
        plh_log_error("penguin_fusion: cannot write the full-rate log %s\n", path);
        return;
    }
    setvbuf(out, NULL, _IOFBF, 1 << 16);
    unsigned char h[PFG_LOG_HEADER_SIZE];
    memset(h, 0, sizeof h);
    memcpy(h, PFG_LOG_MAGIC, 8);
    const uint32_t version = PFG_LOG_VERSION, hs = PFG_LOG_HEADER_SIZE, rs = PFG_LOG_RECORD_SIZE, m = PFG_LOG_KIND;
    struct timespec rt;
    clock_gettime(CLOCK_REALTIME, &rt);
    const uint64_t real = (uint64_t)rt.tv_sec * 1000000000ull + (uint64_t)rt.tv_nsec, mono = mono_ns();
    const uint32_t pid = (uint32_t)getpid();
    memcpy(h + 8, &version, 4);
    memcpy(h + 12, &hs, 4);
    memcpy(h + 16, &rs, 4);
    memcpy(h + 20, &m, 4);
    memcpy(h + 24, &real, 8);
    memcpy(h + 32, &mono, 8);
    memcpy(h + 40, &pid, 4);
    fwrite(h, 1, sizeof h, out);
    fflush(out);
    written = (long)sizeof h;
    log_state = 1;
    plh_log_info("penguin_fusion: full-rate log %s\n", path);
}

bool pfg_own_active(void) { return own_active != 0; }

// Called from the connection thread while the IMU thread may be inside pfg_process(): only flags are touched here,
// the filter and the log are reset by the IMU thread itself at its next sample.
static atomic_int reset_pending = 0;

void pfg_reset(void) {
    own_active = 0;
    reset_pending = 1;
}

static void do_reset(void) {
    decided = 0;
    if (out) fclose(out);
    out = NULL;
    log_state = 0;
    written = 0;
    last_report = 0;
    since_flush = 0;
}

void pfg_note_temperature(float celsius) { temperature = celsius; }

void pfg_note_arrival(uint64_t ns) { arrival = ns; }

void pfg_note_glasses(int board_id, const char *firmware_date) { glasses_known = psz_found_on(board_id, firmware_date); }

// said when the correction starts or stops
static void note_selfzero(const psz_status *sz) {
    if (sz->active && !was_active)
        plh_log_info("penguin_selfzero: the glasses' own zeroing is undone from here on (%lu of its steps seen so far)\n", sz->seen);
    else if (!sz->active && was_active)
        plh_log_info("penguin_selfzero: stopped (%s): the gyroscope is used as it comes until the glasses lie still again\n",
                     was_proven && !sz->proven ? "it does not fit the signal any more" : "samples were lost for too long");
    was_active = sz->active;
    was_proven = sz->proven;
}

// the compass's turn about the vertical, added to the filter's pose (include/penguin_compass.h)
static void hold_heading(float own[4], const float turn[3], const float mag[3], const pf_status *st, bool undo_changed, uint64_t ts) {
    const double x = own[0], y = own[1], z = own[2], w = own[3];
    // the filter passes over a gap: whatever the head turned in it is missing from the heading
    if (st->gaps != gaps_seen && last_ts && ts > last_ts) pmg_doubt(&compass, fmin(GAP_DPS * (double)(ts - last_ts) * 1e-9, 90), 0);
    gaps_seen = st->gaps;
    last_ts = ts;
    if (undo_changed) pmg_doubt(&compass, 0, 0.1);
    pmg_steady(&compass, was_active);
    const double speed = sqrt((double)turn[0] * turn[0] + (double)turn[1] * turn[1] + (double)turn[2] * turn[2]);
    const double way = 0.5;
    const double a = pmg_feed(&compass, own, mag, speed, ts) * way, s = sin(a), c = cos(a);
    own[0] = (float)(c * x + s * z);
    own[1] = (float)(c * y + s * w);
    own[2] = (float)(c * z - s * x);
    own[3] = (float)(c * w - s * y);
    if (compass.proven != compass_held) {
        compass_held = compass.proven;
        plh_log_info(compass_held ? "penguin_compass: the compass follows the gyroscope: it holds the heading from here on\n"
                                  : "penguin_compass: the compass does not fit any more: the heading is the gyroscope's alone\n");
    }
}

void pfg_process(const float acc[3], const float gyro[3], const float mag[3], uint64_t ts, float rotation[4]) {
    if (atomic_exchange(&reset_pending, 0)) do_reset();
    if (!decided) start_filter();
    if (log_state == 0) decide_log();

    float own[4] = {0, 0, 0, 1};
    pf_status st;
    memset(&st, 0, sizeof st);
    float turn[3]; // the gyroscope with the glasses' own zeroing undone
    memcpy(turn, gyro, sizeof turn);
    if (undo && glasses_known && !trusted) {
        psz_trust(&selfzero);
        trusted = true;
        plh_log_info("penguin_selfzero: these glasses run the firmware the drift fix is known to match: no proof is asked for first\n");
    }
    if (undo) psz_feed(&selfzero, acc, gyro, ts, arrival ? arrival : mono_ns(), turn);
    pf_ingest(&filter, acc, turn, ts);
    pf_get(&filter, own);
    pf_get_status(&filter, &st);
    if (undo && st.resting) psz_still(&selfzero, st.still_s);
    if (undo) psz_tilt(&selfzero, st.tilt_rate);
    psz_status sz;
    psz_get_status(&selfzero, &sz);
    const bool undo_changed = sz.active != was_active;
    note_selfzero(&sz);
    if (use_compass) hold_heading(own, turn, mag, &st, undo_changed, ts);

    const uint64_t now = mono_ns();
    arrival = 0;
    if (log_state == 1) {
        pfg_record r;
        r.host_ns = now;
        r.dev_ns = ts;
        memcpy(r.acc, acc, sizeof r.acc);
        memcpy(r.gyro, gyro, sizeof r.gyro);
        memcpy(r.mag, mag, sizeof r.mag);
        memcpy(r.in_q, rotation, sizeof r.in_q);
        memcpy(r.own_q, own, sizeof r.own_q);
        for (int i = 0; i < 3; i++) r.bias[i] = (float)st.bias[i];
        r.resting = st.resting ? 1 : 0;
        r.kind = (uint8_t)PFG_LOG_KIND;
        // the published pose is ours; the glasses' zeroing is undone; the compass holds the heading
        r.flags = (uint16_t)(1 | (sz.active ? 2 : 0) | (use_compass && compass_held ? 4 : 0));
        if (fwrite(&r, sizeof r, 1, out) == 1) written += (long)sizeof r;
        if (++since_flush >= 250) {
            fflush(out);
            since_flush = 0;
        }
        if (written > PFG_LOG_MAX_BYTES) {
            plh_log_info("penguin_fusion: the full-rate log reached its limit and is closed\n");
            fclose(out);
            out = NULL;
            log_state = -1;
        }
    }

    if (now - last_report >= PFG_REPORT_NS) {
        if (last_report != 0) {
            const double d = 180.0 / M_PI;
            plh_log_info("penguin_fusion: bias %.4f %.4f %.4f deg/s; rests %lu, updates %lu, refused %lu, "
                         "gaps %lu; %s\n",
                         st.bias[0] * d, st.bias[1] * d, st.bias[2] * d, st.rest_entries, st.updates,
                         st.rejected, st.gaps, st.resting ? "resting" : "moving");
            if (undo) plh_log_info("penguin_selfzero: %s; the glasses zeroed themselves %lu times (%lu seen in the signal, %lu not "
                         "there, %lu too small or too rough to tell); off their gyroscope now %.3f %.3f %.3f deg/s; the sensor's own "
                         "zero moved %.3f %.3f %.3f deg/s between rests; %.1f C\n",
                         sz.active ? "undone" : (!sz.known ? "waiting for the glasses to lie still" : "not seen in the signal yet"),
                         sz.zeroings, sz.seen, sz.absent, sz.unclear, sz.zero[0] * d, sz.zero[1] * d, sz.zero[2] * d,
                         sz.moved[0] * d, sz.moved[1] * d, sz.moved[2] * d, (double)temperature);
            pmg_status pm;
            pmg_get_status(&compass, &pm);
            if (use_compass) plh_log_info("penguin_compass: %s; turned the heading by %.2f deg so far; it creeps at %.4f deg/s (known to "
                         "%.1f deg); the gyroscope does not explain %.0f%% of the compass's changes; offset %.1f %.1f %.1f uT, field "
                         "%.1f level and %.1f down; %lu readings used, %lu did not fit; %.1f C\n",
                         !pm.present ? "no compass" : (pm.proven ? "holding the heading" : "not seen to follow the gyroscope yet"),
                         pm.turn, pm.rate, pm.sigma, 100 * pm.unexplained, pm.offset[0], pm.offset[1], pm.offset[2], pm.level, pm.down,
                         pm.used, pm.odd, (double)temperature);
        }
        last_report = now;
    }

    memcpy(rotation, own, sizeof own);
    own_active = 1;
}
