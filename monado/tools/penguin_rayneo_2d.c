// Copyright 2026, Patrick Carey
// SPDX-License-Identifier: BSL-1.0
//
// penguin_rayneo_2d: put the RayNeo glasses back in 2D after a service that died. A Monado service that crashes or is
// killed runs no destroy, so the glasses stay in 3D with their sensors on; the launcher runs this after the service
// has gone.
//
//   penguin_rayneo_2d [--if-status FILE] [--verbose]
//   penguin_rayneo_2d --self-test
//   penguin_rayneo_2d --version
//
// Its lines start with the name it was run by (the basename of argv[0]: penguinlens-2d where it is installed under
// that name), and --version prints that name too.
//
// It is a minimal host of the same core (src/, include/): the 14 functions of include/penguin_rayneo_host.h below, no
// USB code of its own, so the glasses' protocol stays in one place (src/devices/rayneo_oss.c). It connects, runs the
// core's read loop on a thread, reads the glasses' state from their own answer, asks for 2D only when they are in 3D,
// waits at most 1 s for their own "side by side off" answer, disconnects (the core then sends "sensors off" and gives
// the interface back), and says what happened in one line on standard output. The core's error lines go to standard
// error; --verbose adds its other lines.
//
// It never fights a live driver: glasses another program holds (their interface refuses a second claim) or that it
// may not open are reported busy and left alone. The core makes no USB reset then (a failed open is never counted as
// a failed connection, rayneo_oss.c), and this host refuses every restart in place it is asked for.
//
// --if-status FILE: run only when the status record in FILE (monado/src/xrt/drivers/penguin_glasses/
// penguin_glasses_record.h) says the last service left 3D on (SBS_ENABLED) or died without a clean release (CONNECTED
// with the record older than 2 s), or when FILE is there but cannot be read as a record (too short, not a record, or
// a torn write: a service that died while writing it); the line says which. Otherwise (a clean release; a record a
// live service wrote in the last 2 s; no file) it exits 0 without touching USB and says so. This is the contract the
// launcher uses.
//
// --version: the name it was run by, the PenguinLens release number (P2D_VERSION) and the PenguinLens commit the build
// passed in (-DP2D_COMMIT="..."; else "unknown"); exit 0, no USB device opened.
//
// Exit: 0 the glasses end in 2D (made 2D, already in 2D, not on USB, or --if-status found nothing to do), or
// --version; 1 it could not make them 2D or could not confirm it (the line says why); 2 a usage error; 3 busy (left
// alone).
//
// The state, from the glasses' own answer: the core asks them for their device info when it connects,
// rayneo_oss_device_mode_answer_seen() turns true when their answer has come, and rayneo_oss_device_is_sbs_mode()
// then says what it said. The tool waits up to STATE_WAIT_MS for that answer: 3D if it says side by side on, 2D
// otherwise. No answer within STATE_WAIT_MS: the state is unknown, 2D is sent anyway, and the exit is 1 (the line says
// no answer came).
//
// Built with RO_HOST_RUNS_STALL_CHECK: the core starts no watchdog thread; this tool's waits are all bounded, and a
// read that never ends is reported after JOIN_WAIT_MS and left behind as the process exits.
#ifndef _GNU_SOURCE
#define _GNU_SOURCE
#endif
#include "devices/rayneo_oss.h"
#include "penguin_glasses_record.h"
#include "penguin_rayneo_host.h"

#include <errno.h>
#include <fcntl.h>
#include <pthread.h>
#include <stdarg.h>
#include <stdbool.h>
#include <stdint.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <time.h>
#include <unistd.h>

#define STATE_WAIT_MS 3000 // the glasses' answer: past the core's resend of "sensors on" at 2 s, and a second more
#define ANSWER_WAIT_MS 1000 // after asking for 2D: their own "side by side off" (the core asks 600 ms after a switch)
#define JOIN_WAIT_MS 2000  // the read loop ends within one 200 ms read once asked; a stuck USB call does not
#define LIVE_NS (2 * 1000000000ll) // a status record this fresh was written by a live service

#define P2D_VERSION "1.0.0" // the PenguinLens release this source is for; set with each release
#ifndef P2D_COMMIT
#define P2D_COMMIT "unknown"
#endif

enum { P2D_OK = 0, P2D_FAILED = 1, P2D_USAGE = 2, P2D_BUSY = 3 };

// ---------------------------------------------------------------------------------------------------------------
// the host: include/penguin_rayneo_host.h
static bool verbose = false;
static const char *me = "penguin_rayneo_2d"; // the name it was run by (p2d_main sets it from argv[0])
static int samples = 0; // the core's read thread counts, the main thread reads: atomics
#define SAMPLES_ADD() __atomic_add_fetch(&samples, 1, __ATOMIC_RELAXED)
#define SAMPLES() __atomic_load_n(&samples, __ATOMIC_RELAXED)
static bool recovering = false;
static pthread_mutex_t log_mu = PTHREAD_MUTEX_INITIALIZER;
static char last_error[300];
static int errors_logged = 0;

static void core_line(bool error, const char *f, va_list ap) {
    char line[300];
    vsnprintf(line, sizeof line, f, ap);
    const size_t n = strlen(line);
    if (n > 0 && line[n - 1] == '\n') line[n - 1] = '\0';
    pthread_mutex_lock(&log_mu);
    if (error) {
        snprintf(last_error, sizeof last_error, "%s", line);
        errors_logged++;
    }
    pthread_mutex_unlock(&log_mu);
    if (error || verbose) fprintf(stderr, "%s\n", line);
}
void plh_log_info(const char *f, ...) { va_list ap; va_start(ap, f); core_line(false, f, ap); va_end(ap); }
void plh_log_debug(const char *f, ...) { va_list ap; va_start(ap, f); core_line(false, f, ap); va_end(ap); }
void plh_log_error(const char *f, ...) { va_list ap; va_start(ap, f); core_line(true, f, ap); va_end(ap); }
char *plh_state_path(const char *name) { (void)name; return NULL; } // no state folder: the core's IMU logs stay off
bool plh_tracker_off(void) { return false; }
bool plh_debug_device(void) { return verbose; }
void plh_pose_out(pl_pose pose) { (void)pose; SAMPLES_ADD(); }
void plh_set_recovering(bool on) { __atomic_store_n(&recovering, on, __ATOMIC_RELAXED); }
bool plh_recovering(void) { return __atomic_load_n(&recovering, __ATOMIC_RELAXED); }
bool plh_restarted(void) { return false; }
bool plh_reexec(const char *reason) { // refused: this tool never restarts
    fprintf(stderr, "%s: the core asked for a restart (%s); refused\n", me, reason ? reason : "");
    return false;
}
static int the_glasses; // the token the core checks out for its read loop
void *plh_device_take(void) { return &the_glasses; }
void plh_device_give(void *device) { (void)device; }
bool plh_device_present(void) { return true; } // while it runs: the core then sends "sensors off" when it closes

// ---------------------------------------------------------------------------------------------------------------
// --if-status: the decision on the last service's status record
enum status_verdict { ST_RUN_SBS, ST_RUN_DIED, ST_RUN_UNREADABLE, ST_SKIP_CLEAN, ST_SKIP_LIVE, ST_SKIP_MISSING };
static bool status_runs(enum status_verdict v) { return v == ST_RUN_SBS || v == ST_RUN_DIED || v == ST_RUN_UNREADABLE; }

static enum status_verdict judge_record(const struct pg_record *r, int64_t now_ns, char *why, size_t n) {
    const double age_s = (double)(now_ns - (int64_t)r->host_monotonic_ns) / 1e9;
    if (r->flags & PG_FLAG_SBS_ENABLED) {
        snprintf(why, n, "the last service left 3D on (SBS_ENABLED, flags 0x%02x, written %.1f s ago)", r->flags, age_s);
        return ST_RUN_SBS;
    }
    if (r->flags & PG_FLAG_CONNECTED) {
        if (now_ns - (int64_t)r->host_monotonic_ns <= LIVE_NS) {
            snprintf(why, n, "a live service wrote it %.1f s ago (CONNECTED); left alone", age_s);
            return ST_SKIP_LIVE;
        }
        snprintf(why, n, "the last service died without a clean release (CONNECTED, written %.1f s ago)", age_s);
        return ST_RUN_DIED;
    }
    snprintf(why, n, "a clean release (flags 0x%02x: neither CONNECTED nor SBS_ENABLED); nothing to do", r->flags);
    return ST_SKIP_CLEAN;
}

// a file that is there but is no readable record: a service wrote it and may have died mid-write, so the tool runs
static enum status_verdict unreadable(char *why, size_t n, const char *what) {
    snprintf(why, n, "the record is there but cannot be read (%s): a service may have died writing it", what);
    return ST_RUN_UNREADABLE;
}

static enum status_verdict judge_status_file(const char *path, int64_t now_ns, char *why, size_t n) {
    unsigned char buf[sizeof(struct pg_record)];
    const int fd = open(path, O_RDONLY | O_CLOEXEC);
    if (fd < 0) {
        const int e = errno;
        if (e == ENOENT || e == ENOTDIR) {
            snprintf(why, n, "no record (%s); nothing to do", strerror(e));
            return ST_SKIP_MISSING;
        }
        return unreadable(why, n, strerror(e));
    }
    const ssize_t got = read(fd, buf, sizeof buf);
    const int e = errno;
    close(fd);
    if (got < 0) return unreadable(why, n, strerror(e));
    struct pg_record r;
    const enum pg_read_result rr = pg_record_read(buf, (size_t)got, &r);
    if (rr != PG_READ_OK) return unreadable(why, n, pg_read_result_str(rr));
    return judge_record(&r, now_ns, why, n);
}

static int64_t mono_ns(void) {
    struct timespec t;
    clock_gettime(CLOCK_MONOTONIC, &t);
    return (int64_t)t.tv_sec * 1000000000ll + t.tv_nsec;
}
static int64_t mono_ms(void) { return mono_ns() / 1000000ll; }
static void nap_ms(long ms) {
    struct timespec t = {ms / 1000, (ms % 1000) * 1000000l};
    nanosleep(&t, NULL);
}

// ---------------------------------------------------------------------------------------------------------------
// the run: connect, read the state, 2D if in 3D, disconnect
static void *read_loop(void *arg) {
    (void)arg;
    rayneo_oss_block_on_device();
    return NULL;
}

static int put_in_2d(char *msg, size_t n) {
    if (!rayneo_oss_device_connect()) {
        pthread_mutex_lock(&log_mu);
        const int errs = errors_logged;
        char err[300];
        snprintf(err, sizeof err, "%s", last_error);
        pthread_mutex_unlock(&log_mu);
        if (errs > 0) { // the core found the glasses but could not have them
            snprintf(msg, n, "busy: another program holds the glasses, or this user may not open them (%s); left alone, "
                             "no USB reset", err);
            return P2D_BUSY;
        }
        snprintf(msg, n, "no RayNeo glasses on USB; nothing to do");
        return P2D_OK;
    }
    pthread_t t;
    if (pthread_create(&t, NULL, read_loop, NULL) != 0) {
        rayneo_oss_disconnect(true);
        snprintf(msg, n, "FAILED: could not start the read thread; the glasses were left as they were");
        return P2D_FAILED;
    }

    // their state, from their own answer (see the top of this file)
    int state = -1; // 1: 3D, 0: 2D, -1: unknown (no answer)
    const int64_t t0 = mono_ms();
    for (;;) {
        if (rayneo_oss_device_mode_answer_seen()) { state = rayneo_oss_device_is_sbs_mode() ? 1 : 0; break; }
        if (mono_ms() - t0 >= STATE_WAIT_MS) break;
        nap_ms(1);
    }

    int rc;
    if (state == 0) {
        snprintf(msg, n, "the glasses are already in 2D (their own answer: side by side off); no mode command sent");
        rc = P2D_OK;
    } else {
        const bool written = rayneo_oss_device_set_sbs_mode(false);
        const bool sent = written;
        if (!sent) {
            snprintf(msg, n, "FAILED: the 2D command could not be written to the glasses; they may still be in 3D");
            rc = P2D_FAILED;
        } else if (state < 0) {
            snprintf(msg, n, "FAILED: no answer from the glasses came within %d ms (%d samples came); 2D was sent (%s) but "
                             "is not confirmed", STATE_WAIT_MS, SAMPLES(), written ? "written" : "not written");
            rc = P2D_FAILED;
        } else {
            const int64_t asked = mono_ms();
            bool off = false;
            while (!off && mono_ms() - asked < ANSWER_WAIT_MS) {
                if (!rayneo_oss_device_is_sbs_mode()) off = true;
                else nap_ms(1);
            }
            if (!off && !rayneo_oss_device_is_sbs_mode()) off = true; // an answer at the last moment
            if (off) {
                snprintf(msg, n, "the glasses were in 3D; now in 2D (their own answer: side by side off)");
                rc = P2D_OK;
            } else {
                snprintf(msg, n, "FAILED: asked for 2D, but no answer saying side by side off came within %d ms; they may "
                                 "still be in 3D", ANSWER_WAIT_MS);
                rc = P2D_FAILED;
            }
        }
    }

    rayneo_oss_disconnect(true); // the read loop ends, sends "sensors off", releases the interface, closes
    struct timespec deadline;
    clock_gettime(CLOCK_REALTIME, &deadline);
    deadline.tv_sec += JOIN_WAIT_MS / 1000;
    deadline.tv_nsec += (JOIN_WAIT_MS % 1000) * 1000000l;
    if (deadline.tv_nsec >= 1000000000l) { deadline.tv_sec++; deadline.tv_nsec -= 1000000000l; }
    if (pthread_timedjoin_np(t, NULL, &deadline) != 0) {
        const size_t used = strlen(msg);
        snprintf(msg + used, n - used, "; and FAILED: the USB read did not end within %d ms of the disconnect", JOIN_WAIT_MS);
        pthread_detach(t);
        rc = P2D_FAILED;
    }
    return rc;
}

// ---------------------------------------------------------------------------------------------------------------
// --self-test: the --if-status decision on records made here, and on files (no USB)
static int self_test(void) {
    int bad = 0, checks = 0;
    const int64_t now = 100 * 1000000000ll;
    struct { uint32_t flags; double age_s; enum status_verdict want; const char *what; } table[] = {
        {PG_FLAG_SBS_ENABLED, 0.1, ST_RUN_SBS, "SBS_ENABLED, fresh, not connected (a clean destroy that left 3D on)"},
        {PG_FLAG_SBS_ENABLED | PG_FLAG_CONNECTED, 0.5, ST_RUN_SBS, "SBS_ENABLED and CONNECTED, fresh"},
        {PG_FLAG_CONNECTED, 2.1, ST_RUN_DIED, "CONNECTED, 2.1 s old"},
        {PG_FLAG_CONNECTED | PG_FLAG_CALIBRATED, 600, ST_RUN_DIED, "CONNECTED, ten minutes old"},
        {PG_FLAG_CONNECTED, 1.9, ST_SKIP_LIVE, "CONNECTED, 1.9 s old: a live service"},
        {PG_FLAG_CALIBRATED | PG_FLAG_SBS_SUPPORTED | PG_FLAG_FUSION_OWN, 5, ST_SKIP_CLEAN, "a clean release"},
        {0, 0, ST_SKIP_CLEAN, "no flags"},
    };
    for (size_t i = 0; i < sizeof table / sizeof table[0]; i++) {
        struct pg_record r;
        memset(&r, 0, sizeof r);
        r.flags = table[i].flags;
        r.host_monotonic_ns = (uint64_t)(now - (int64_t)(table[i].age_s * 1e9));
        char why[200];
        const enum status_verdict v = judge_record(&r, now, why, sizeof why);
        checks++;
        if (v != table[i].want) { printf("self-test: FAIL %s: verdict %d, want %d (%s)\n", table[i].what, v, table[i].want, why); bad++; }
    }
    // files: missing (skips); zeros, a torn write (odd sequence), too short (each runs); a good one
    char dir[] = "/tmp/penguin_rayneo_2d_self_test.XXXXXX";
    if (!mkdtemp(dir)) { printf("self-test: FAIL mkdtemp\n"); return 1; }
    char path[300];
    snprintf(path, sizeof path, "%s/penguin_pose_v1", dir);
    char why[200];
    checks++;
    if (judge_status_file(path, now, why, sizeof why) != ST_SKIP_MISSING) { printf("self-test: FAIL a missing file (%s)\n", why); bad++; }
    int fd;
    struct pg_record *w = pg_record_map_writer(path, &fd);
    if (!w) { printf("self-test: FAIL cannot write %s\n", path); rmdir(dir); return 1; }
    memset(w, 0, sizeof *w);
    checks++;
    if (judge_status_file(path, now, why, sizeof why) != ST_RUN_UNREADABLE) { printf("self-test: FAIL zeros (%s)\n", why); bad++; }
    pg_record_init(w, "self-test", 46.0f);
    const struct pg_record_values vals = {.flags = PG_FLAG_SBS_ENABLED, .host_monotonic_ns = (uint64_t)now};
    pg_record_publish(w, &vals);
    checks++;
    if (judge_status_file(path, now, why, sizeof why) != ST_RUN_SBS) { printf("self-test: FAIL a good record (%s)\n", why); bad++; }
    __atomic_store_n(&w->sequence, 7u, __ATOMIC_RELEASE); // a writer that died mid-write
    checks++;
    if (judge_status_file(path, now, why, sizeof why) != ST_RUN_UNREADABLE) { printf("self-test: FAIL a torn record (%s)\n", why); bad++; }
    munmap(w, sizeof *w);
    close(fd);
    if (truncate(path, 20) == 0) {
        checks++;
        if (judge_status_file(path, now, why, sizeof why) != ST_RUN_UNREADABLE) { printf("self-test: FAIL a short file (%s)\n", why); bad++; }
    }
    unlink(path);
    rmdir(dir);
    printf("self-test: %s (%d checks, %d failed)\n", bad ? "FAIL" : "ok", checks, bad);
    return bad ? 1 : 0;
}

// ---------------------------------------------------------------------------------------------------------------
static void say(const char *line) {
    printf("%s: %s\n", me, line);
    fflush(stdout);
}

int p2d_main(int argc, char **argv) {
    if (argc > 0 && argv[0] && argv[0][0]) {
        const char *slash = strrchr(argv[0], '/');
        if (!slash || slash[1]) me = slash ? slash + 1 : argv[0];
    }
    const char *status = NULL;
    bool selftest = false, version = false;
    for (int i = 1; i < argc; i++) {
        if (strcmp(argv[i], "--if-status") == 0 && i + 1 < argc) status = argv[++i];
        else if (strcmp(argv[i], "--verbose") == 0 || strcmp(argv[i], "-v") == 0) verbose = true;
        else if (strcmp(argv[i], "--self-test") == 0) selftest = true;
        else if (strcmp(argv[i], "--version") == 0) version = true;
        else {
            fprintf(stderr, "usage: %s [--if-status FILE] [--verbose] | --self-test | --version\n"
                            "puts RayNeo glasses back in 2D after a service that died (exit 0: in 2D; 1: not; 3: busy)\n",
                    argv[0]);
            return P2D_USAGE;
        }
    }
    if (version) {
        printf("%s %s (PenguinLens commit %s)\n", me, P2D_VERSION, P2D_COMMIT);
        return P2D_OK;
    }
    if (selftest) return self_test();
    char msg[700];
    if (status) {
        char why[300];
        const enum status_verdict v = judge_status_file(status, mono_ns(), why, sizeof why);
        if (!status_runs(v)) {
            snprintf(msg, sizeof msg, "%s: %s; USB not touched", status, why);
            say(msg);
            return P2D_OK;
        }
        snprintf(msg, sizeof msg, "%s: %s; putting the glasses in 2D", status, why);
        say(msg);
    }
    const int rc = put_in_2d(msg, sizeof msg);
    say(msg);
    return rc;
}

#ifndef P2D_NO_MAIN
int main(int argc, char **argv) { return p2d_main(argc, argv); }
#endif
