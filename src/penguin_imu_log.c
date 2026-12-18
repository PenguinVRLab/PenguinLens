// Copyright 2026, Patrick Carey
// SPDX-License-Identifier: BSL-1.0
//
// Raw IMU log; see include/penguin_imu_log.h.
// Part of PenguinLens's RayNeo core, under BSL-1.0 (LICENSE).

#include "penguin_imu_log.h"

#include <math.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <sys/stat.h>
#include <time.h>
#include <unistd.h>

#define PG_IMU_WINDOW_NS 100000000ull
#define PG_IMU_MAX_BYTES (64l * 1024 * 1024)

static int state = 0; // 0 = not decided, 1 = logging, -1 = off
static FILE *out = NULL;
static uint64_t window_start = 0, last_ts = 0;
static double sum[9];
static long n = 0;
static double qr[4] = {0, 0, 0, 1}, qd[4] = {0, 0, 0, 1};

static void decide(void) {
    char path[1024] = "";
    const char *env = getenv("PENGUIN_IMU_LOG");
    if (env && *env) {
        snprintf(path, sizeof path, "%s", env);
    } else {
        const char *sh = getenv("XDG_STATE_HOME");
        const char *home = getenv("HOME");
        char dir[900];
        if (sh && *sh) snprintf(dir, sizeof dir, "%s/penguinlens", sh);
        else snprintf(dir, sizeof dir, "%s/.local/state/penguinlens", home ? home : ".");
        char flag[1024];
        snprintf(flag, sizeof flag, "%s/imu_raw.enable", dir);
        if (access(flag, F_OK) == 0) snprintf(path, sizeof path, "%s/imu_raw.csv", dir);
    }
    if (!path[0]) {
        state = -1;
        return;
    }
    struct stat st;
    const int big = stat(path, &st) == 0 && st.st_size > PG_IMU_MAX_BYTES;
    out = fopen(path, big ? "w" : "a");
    if (!out) {
        state = -1;
        return;
    }
    time_t now = time(NULL);
    char when[64];
    strftime(when, sizeof when, "%Y-%m-%dT%H:%M:%S%z", localtime(&now));
    fprintf(out, "# start %s pid %d window_ms 100\n", when, (int)getpid());
    fprintf(out, "host_ms,dev_ms,n,gx,gy,gz,ax,ay,az,mx,my,mz,in_qx,in_qy,in_qz,in_qw,"
                 "ir_qx,ir_qy,ir_qz,ir_qw,id_qx,id_qy,id_qz,id_qw\n");
    fflush(out);
    state = 1;
}

// q <- q * exp(w * dt / 2), w in rad/s, body frame; x, y, z, w order
static void integrate(double q[4], double wx, double wy, double wz, double dt) {
    const double ang = sqrt(wx * wx + wy * wy + wz * wz) * dt;
    double dx = 0, dy = 0, dz = 0, dw = 1;
    if (ang > 1e-12) {
        const double s = sin(ang * 0.5) / (ang / dt);
        dx = wx * s;
        dy = wy * s;
        dz = wz * s;
        dw = cos(ang * 0.5);
    }
    const double x = q[3] * dx + q[0] * dw + q[1] * dz - q[2] * dy;
    const double y = q[3] * dy - q[0] * dz + q[1] * dw + q[2] * dx;
    const double z = q[3] * dz + q[0] * dy - q[1] * dx + q[2] * dw;
    const double w = q[3] * dw - q[0] * dx - q[1] * dy - q[2] * dz;
    const double norm = sqrt(x * x + y * y + z * z + w * w);
    q[0] = x / norm;
    q[1] = y / norm;
    q[2] = z / norm;
    q[3] = w / norm;
}

void pg_imu_log_ingest(const float acc[3], const float gyro[3], const float mag[3], uint64_t ts,
                       const float pose_in[4]) {
    if (state == 0) decide();
    if (state != 1) return;

    if (last_ts != 0 && ts > last_ts) {
        double dt = (double)(ts - last_ts) * 1e-9;
        if (dt > 0.05) dt = 0.05; // a stall: do not integrate across it as if the rate had held
        integrate(qr, gyro[0], gyro[1], gyro[2], dt);
        const double d2r = M_PI / 180.0;
        integrate(qd, gyro[0] * d2r, gyro[1] * d2r, gyro[2] * d2r, dt);
    }
    last_ts = ts;

    if (window_start == 0) window_start = ts;
    for (int i = 0; i < 3; i++) {
        sum[i] += gyro[i];
        sum[3 + i] += acc[i];
        sum[6 + i] += mag[i];
    }
    n++;
    if (ts - window_start < PG_IMU_WINDOW_NS) return;

    struct timespec now;
    clock_gettime(CLOCK_MONOTONIC, &now);
    fprintf(out, "%lld,%llu,%ld", (long long)now.tv_sec * 1000 + now.tv_nsec / 1000000,
            (unsigned long long)(ts / 1000000ull), n);
    for (int i = 0; i < 9; i++) fprintf(out, ",%.7g", sum[i] / (double)n);
    fprintf(out, ",%.7f,%.7f,%.7f,%.7f", pose_in[0], pose_in[1], pose_in[2], pose_in[3]);
    fprintf(out, ",%.7f,%.7f,%.7f,%.7f", qr[0], qr[1], qr[2], qr[3]);
    fprintf(out, ",%.7f,%.7f,%.7f,%.7f\n", qd[0], qd[1], qd[2], qd[3]);
    fflush(out);
    memset(sum, 0, sizeof sum);
    n = 0;
    window_start = ts;
}

void pg_imu_log_close(void) {
    if (out) fclose(out);
    out = NULL;
    state = 0;
    window_start = last_ts = 0;
    n = 0;
    memset(sum, 0, sizeof sum);
    qr[0] = qr[1] = qr[2] = 0; qr[3] = 1;
    qd[0] = qd[1] = qd[2] = 0; qd[3] = 1;
}
