// Copyright 2026, Patrick Carey
// SPDX-License-Identifier: BSL-1.0
/*!
 * @file
 * @brief  The host of the RayNeo core inside Monado: the core's 14 seam functions, the device loop, the tick, the
 *         stopper, the pose store, the status file, the presence look and the replay source (penguin_rayneo_prh.h).
 *
 * No Monado header: the adapter (penguin_rayneo_hmd.c) passes the log sink and reads the store. The core is used
 * unchanged, built with RO_HOST_RUNS_STALL_CHECK (no watchdog thread of its own: the tick calls the check).
 *
 * The pose path: USB frame -> the core's handle_sample (clock, ro_sample_to_pose: filter, gravity, IMU
 * logs) -> plh_pose_out (NWU) -> pc_feed_nwu (pitch adjustment, the centring at 5 s, the level horizon) -> once
 * centred, pg_quat_nwu_to_openxr then pl_qnorm -> the store; and always the status file.
 *
 * @ingroup drv_penguin_rayneo
 */
#ifndef _GNU_SOURCE
#define _GNU_SOURCE // pthread_timedjoin_np, pthread_setname_np (Monado's xrt-pthreads defines it too)
#endif

#include "penguin_rayneo_prh.h" // this driver's host API, prh_* (this folder)
#include <penguin_rayneo_host.h> // the core's seam: found on the include path (the core's include folder), see the header

#include "devices/rayneo_oss.h"
#include "devices/rayneo_oss_proto.h"
#include "penguin_core_math.h"
#include "penguin_core_types.h"
#include "penguin_fusion_glue.h"
#include "penguin_pose_chain.h"

#include "penguin_glasses_record.h"

#include <ctype.h>
#include <dirent.h>
#include <errno.h>
#include <fcntl.h>
#include <math.h>
#include <pthread.h>
#include <stdarg.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <strings.h>
#include <sys/mman.h>
#include <sys/stat.h>
#include <time.h>
#include <unistd.h>

// the core's seam must have been seen (the angle include above), not only this driver's header of the same name
_Static_assert(__builtin_types_compatible_p(__typeof__(plh_pose_out), void(pl_pose)), "the core's seam header");
_Static_assert(__builtin_types_compatible_p(__typeof__(plh_reexec), bool(const char *)), "the core's seam header");

#define NS_PER_MS 1000000ll
#define NS_PER_S 1000000000ll
#define LOG_LINE_MAX 7168               // Monado's logger takes at most 7 KiB a line
#define CALIBRATION_S 5.0               // a constant, not an option
#define PACE_NS (1 * NS_PER_S)          // between turns: no glasses, a refused open, after a connection
#define BUSY_PACE_NS (5 * NS_PER_S)     // glasses present but unopenable for BUSY_AFTER_NS
#define BUSY_AFTER_NS (30 * NS_PER_S)
#define SBS_RESEND_NS (2 * NS_PER_S)    // a 3D request the glasses have not followed is sent again after this
#define CONNECTED_NS (1 * NS_PER_S)     // CONNECTED: a sample within this
#define LIVE_NS (2 * NS_PER_S)          // another writer's status record this fresh is live
#define STOPPER_JOIN_MS 1500
#define DEVICE_JOIN_MS 1000
#define TICK_JOIN_MS 1000
#define SBS_OFF_WAIT_NS (1 * NS_PER_S)  // the stopper's wait for the glasses' "side by side off"
#define REPLAY_IDLE_NS (100 * NS_PER_MS)
#define DEVICE_NAME "RayNeo Air (Monado driver)"

/*
 *
 * The host's state: one instance per process, like the core's.
 *
 */

static pthread_mutex_t lock = PTHREAD_MUTEX_INITIALIZER; // the store, the status file; never held calling the core
static pthread_cond_t wake_cv;                           // stop, a space taken: cuts the device and tick waits short
static pthread_cond_t sbs_cv;                            // the glasses' 3D answer changed: prh_wait_sbs
static bool cvs_ready = false;
static bool wake_flag = false; // under lock: the device thread's wait is cut short once

static bool created = false;
static bool threads_on = false;
static pthread_t device_thread, tick_thread;
static struct prh_settings set;
static prh_log_sink sink = NULL;
static void *sink_user = NULL;
static enum prh_log_level level = PRH_LOG_INFO;
static char notes[1024]; // what prh_settings_from_env could not read, said at create

static int stopping = 0;      // atomic
static int recovering = 0;    // atomic: plh_set_recovering
static int reexec_said = 0;   // atomic: the refusal said in this recovery episode
static unsigned reexec_n = 0; // atomic: restart requests refused
static int spaces = 0;        // atomic: reference spaces in use
// atomic: a 3D request went out and no 2D request has gone out since. Set by a 3D request sent, cleared only by a 2D
// request sent (the pose sink or the stopper); never at a new connection. The core asks for the glasses' state 600 ms
// after a switch, so in that window their answer still says 2D: the stopper and the final record must not trust it
// alone.
static int asked_3d = 0;
static int token;             // what plh_device_take hands out while running
// atomic: host threads started and not yet returned. Destroy may leave one behind, stuck in a USB call; while one
// lives, prh_create refuses, because a new host would start the state over under it
static int live_threads = 0;

// the device thread's own (no lock: no other thread touches them); prh_create starts it over in one step
static struct
{
	pc_chain chain;
	pc_settings chain_set;
	int64_t first_sample_ns;     // 0: the connection has had no sample yet
	int64_t unopenable_since_ns; // 0: the glasses are not being refused
	int64_t sbs_sent_ns;         // 0: no 3D/2D request on this connection yet
	bool sbs_requested;          // the last request sent (what 3D is in comes from the glasses' answer, not this)
	unsigned rejected_said;
} dev;

// the store and the status (under lock)
static struct
{
	float xr[4];            // the latest stored OpenXR orientation
	int64_t pose_ns;        // its host time
	bool cur_centred;       // the current connection has centred
	bool ever_held;         // a centred pose has been stored since create
	uint32_t connection;    // connections since create
	uint64_t samples;       // samples published
	bool connected;         // between a connection's connect and its end
	int64_t last_sample_ns; // 0: none on this connection
	bool stalled;           // the stall check fired; cleared by the next sample
	bool sbs_on;            // the glasses' answer, copied at each sample
	uint32_t recentred;
	uint32_t rejected;
	double t_s;
	float nwu[4]; // the chain's output (the status file's orientation)
	uint32_t dev_ms;
	char port[64];
	bool replay_ended;
} st;
static struct pg_record *rec = NULL; // the status file, when this process writes it
static int rec_fd = -1;
// this process's writer id in the status file: picked at the first create, kept for the life of the process (like
// its pid, which it stands in for: every sandboxed process can have the same pid). A host created again in the same
// process keeps it, so it never takes its own last record, still fresh, for another writer's. A child forked after
// that draws its own at its first create (writer_pid is the pid the id was drawn under), so it never takes its
// parent's fresh record for its own.
static uint64_t writer_id = 0;
static pid_t writer_pid = 0;
// under lock: another live writer held the status file at create, or took it over since, and this host waits for it.
// The tick looks again (status_recheck, at the tick's pace of about once a second) and takes the file over once that
// writer's record has gone LIVE_NS without a publish, is gone, or cannot be read whole (other_live_writer)
static bool rec_wanted = false;
// under lock: the status file was given up to another writer (status_lost_locked) and nothing has said so yet (the tick, or destroy)
static bool rec_lost = false;

// the replay source (device thread)
typedef struct
{
	uint64_t host, dev;
	float acc[3], gyro[3], mag[3];
} replay_rec;
static struct
{
	bool tried, started, ended;
	replay_rec *r;
	long n, next;
	int64_t t0_ns;
	uint64_t h0_ns;
} rp;

static inline bool
is_stopping(void)
{
	return __atomic_load_n(&stopping, __ATOMIC_ACQUIRE) != 0;
}

static int64_t
mono_ns(void)
{
	struct timespec ts;
	clock_gettime(CLOCK_MONOTONIC, &ts);
	return (int64_t)ts.tv_sec * NS_PER_S + ts.tv_nsec;
}

// the time @p ns from now on @p clock, for the timed waits (the condition variables wait on CLOCK_MONOTONIC,
// pthread_timedjoin_np on CLOCK_REALTIME)
static struct timespec
deadline_in(clockid_t clock, int64_t ns)
{
	struct timespec d;
	clock_gettime(clock, &d);
	const int64_t t = (int64_t)d.tv_nsec + ns;
	d.tv_sec += (time_t)(t / NS_PER_S);
	d.tv_nsec = (long)(t % NS_PER_S);
	return d;
}

/*
 *
 * Logging: one line, one trailing newline stripped, at its level, never under a host lock.
 *
 */

static void
emit(enum prh_log_level lvl, const char *format, va_list ap)
{
	if (lvl < level) {
		return;
	}
	char line[LOG_LINE_MAX];
	vsnprintf(line, sizeof line, format, ap);
	const size_t n = strlen(line);
	if (n > 0 && line[n - 1] == '\n') {
		line[n - 1] = '\0';
	}
	if (sink != NULL) {
		sink(lvl, line, sink_user);
	} else {
		fprintf(stderr, "%s\n", line);
	}
}

static void __attribute__((format(printf, 2, 3)))
host_log(enum prh_log_level lvl, const char *format, ...)
{
	va_list ap;
	va_start(ap, format);
	emit(lvl, format, ap);
	va_end(ap);
}

#define CORE_INFO PRH_LOG_INFO
#define CORE_DEBUG PRH_LOG_DEBUG

void
plh_log_info(const char *format, ...)
{
	va_list ap;
	va_start(ap, format);
	emit(CORE_INFO, format, ap);
	va_end(ap);
}

void
plh_log_debug(const char *format, ...)
{
	va_list ap;
	va_start(ap, format);
	emit(CORE_DEBUG, format, ap);
	va_end(ap);
}

void
plh_log_error(const char *format, ...)
{
	va_list ap;
	va_start(ap, format);
	emit(PRH_LOG_ERROR, format, ap);
	va_end(ap);
}

/*
 *
 * The rest of the seam.
 *
 */

// $XDG_STATE_HOME/penguinlens/<name>, else $HOME/.local/state/penguinlens/<name>: the rule src/penguin_imu_log.c
// applies by itself, so the raw and the full-rate logs keep their switch files in one folder
char *
plh_state_path(const char *name)
{
	const char *sh = getenv("XDG_STATE_HOME");
	char buf[4096];
	if (sh != NULL && sh[0] != '\0') {
		snprintf(buf, sizeof buf, "%s/penguinlens/%s", sh, name);
	} else if (getenv("HOME") != NULL && getenv("HOME")[0] != '\0') {
		snprintf(buf, sizeof buf, "%s/.local/state/penguinlens/%s", getenv("HOME"), name);
	} else {
		return NULL;
	}
	return strdup(buf);
}

// nothing switches the driver off while Monado runs: the builder's switch decides whether it runs at all
bool
plh_tracker_off(void)
{
	return false;
}

bool
plh_debug_device(void)
{
	return level <= PRH_LOG_DEBUG;
}

void
plh_set_recovering(bool on)
{
	__atomic_store_n(&recovering, on ? 1 : 0, __ATOMIC_RELEASE);
	if (!on) {
		__atomic_store_n(&reexec_said, 0, __ATOMIC_RELEASE); // the episode is over
	}
}

bool
plh_recovering(void)
{
	return __atomic_load_n(&recovering, __ATOMIC_ACQUIRE) != 0;
}

// Monado is never restarted in place
bool
plh_restarted(void)
{
	return false;
}

// Refuse, count, say it loudly once per episode; the core then resets the glasses at the next failure
bool
plh_reexec(const char *reason)
{
	__atomic_add_fetch(&reexec_n, 1u, __ATOMIC_ACQ_REL);
	if (__atomic_exchange_n(&reexec_said, 1, __ATOMIC_ACQ_REL) == 0) {
		host_log(PRH_LOG_ERROR,
		         "penguin_rayneo: a restart in place was asked for (%s); Monado does not restart itself, so the next "
		         "failure resets the glasses again",
		         reason != NULL ? reason : "no reason given");
	}
	return false;
}

void *
plh_device_take(void)
{
	return is_stopping() ? NULL : &token;
}

void
plh_device_give(void *device)
{
	(void)device;
}

static bool
read_line(const char *dir, const char *name, char *out, size_t size)
{
	char path[1100];
	snprintf(path, sizeof path, "%s/%s", dir, name);
	FILE *f = fopen(path, "r");
	if (f == NULL) {
		return false;
	}
	const bool ok = fgets(out, (int)size, f) != NULL;
	fclose(f);
	return ok;
}

// a fresh look in sysfs: some <root>/<port>/idVendor reads 1bbb with idProduct af50; never a cached answer
static bool
presence(uint8_t *bus, uint8_t *address, char *port, size_t port_size)
{
	const char *root = set.sysfs_root[0] != '\0' ? set.sysfs_root : "/sys/bus/usb/devices";
	DIR *d = opendir(root);
	if (d == NULL) {
		return false;
	}
	bool found = false;
	struct dirent *e;
	while (!found && (e = readdir(d)) != NULL) {
		if (e->d_name[0] == '.' || strchr(e->d_name, ':') != NULL) {
			continue; // not a device (an interface, or . and ..)
		}
		if (set.port[0] != '\0' && strcmp(e->d_name, set.port) != 0) {
			continue; // the selector reserved for several pairs
		}
		char dir[1024], v[32], p[32], b[32], a[32];
		snprintf(dir, sizeof dir, "%s/%s", root, e->d_name);
		if (!read_line(dir, "idVendor", v, sizeof v) || !read_line(dir, "idProduct", p, sizeof p)) {
			continue;
		}
		if (strtoul(v, NULL, 16) != RO_USB_VENDOR || strtoul(p, NULL, 16) != RO_USB_PRODUCT) {
			continue;
		}
		if (!read_line(dir, "busnum", b, sizeof b) || !read_line(dir, "devnum", a, sizeof a)) {
			continue;
		}
		if (bus != NULL) {
			*bus = (uint8_t)strtoul(b, NULL, 10);
		}
		if (address != NULL) {
			*address = (uint8_t)strtoul(a, NULL, 10);
		}
		if (port != NULL) {
			const size_t n = strnlen(e->d_name, port_size - 1); // a port name longer than the field is cut
			memcpy(port, e->d_name, n);
			port[n] = '\0';
		}
		found = true;
	}
	closedir(d);
	return found;
}

bool
plh_device_present(void)
{
	return presence(NULL, NULL, NULL, 0);
}

bool
prh_present(uint8_t *bus, uint8_t *address)
{
	return presence(bus, address, NULL, 0);
}

/*
 *
 * The status file, under lock.
 *
 */

static uint32_t
flags_now_locked(int64_t now, bool sbs_answer, bool fusion_own)
{
	uint32_t flags = 0;
	if (st.connected && st.last_sample_ns != 0 && now - st.last_sample_ns < CONNECTED_NS) {
		flags |= PG_FLAG_CONNECTED | PG_FLAG_SBS_SUPPORTED;
	}
	if (st.cur_centred) {
		flags |= PG_FLAG_CALIBRATED;
	}
	if (sbs_answer) {
		flags |= PG_FLAG_SBS_ENABLED;
	}
	if (fusion_own) {
		flags |= PG_FLAG_FUSION_OWN;
	}
	if (plh_recovering()) {
		flags |= PG_FLAG_RECOVERING;
	}
	return flags;
}

static void
status_write_locked(int64_t now, uint32_t flags)
{
	if (rec == NULL) {
		return;
	}
	struct pg_record_values v = {flags,         (uint64_t)now, st.samples, {st.nwu[0], st.nwu[1], st.nwu[2], st.nwu[3]},
	                             st.dev_ms, st.recentred, writer_id};
	pg_record_publish(rec, &v);
}

static bool
foreign_record(const struct pg_record *r);

// another writer's record is in the file this host writes: it took the file over while this process was suspended (a
// record goes stale in LIVE_NS). The file is given up, and the tick waits for it as at create (rec_wanted). A record
// that cannot be read whole is no reason to give it up: this host's next publish makes it readable again
static bool
status_lost_locked(void)
{
	struct pg_record r;
	if (pg_record_read(rec, sizeof r, &r) != PG_READ_OK || !foreign_record(&r)) {
		return false;
	}
	munmap(rec, sizeof(struct pg_record));
	close(rec_fd);
	rec = NULL;
	rec_fd = -1;
	rec_wanted = true;
	rec_lost = true;
	return true;
}

// every record after the first: not written over another writer's
static void
status_publish_locked(int64_t now, uint32_t flags)
{
	if (rec != NULL && !status_lost_locked()) {
		status_write_locked(now, flags);
	}
}

/*
 *
 * The pose store.
 *
 */

// a pose the chain or the store may take: finite and of unit length
static bool
pose_ok(pl_quat q)
{
	if (!isfinite(q.x) || !isfinite(q.y) || !isfinite(q.z) || !isfinite(q.w)) {
		return false;
	}
	const float len = sqrtf(q.x * q.x + q.y * q.y + q.z * q.z + q.w * q.w);
	return fabsf(len - 1.0f) < 1e-3f;
}

// a pose refused before the chain or the store: counted, said at the first and then every 1000th
static void
reject_pose(void)
{
	pthread_mutex_lock(&lock);
	const uint32_t n = ++st.rejected;
	pthread_mutex_unlock(&lock);
	if (dev.rejected_said == 0 || n - dev.rejected_said >= 1000) {
		dev.rejected_said = n;
		host_log(PRH_LOG_ERROR, "penguin_rayneo: a pose that is not finite or not unit was refused (%u so far)", n);
	}
}

// the chain's NWU orientation as the unit OpenXR quaternion the store keeps
static void
nwu_to_store(pl_quat nwu, float xr[4])
{
	const float q[4] = {nwu.x, nwu.y, nwu.z, nwu.w};
	pg_quat_nwu_to_openxr(q, xr);
	const pl_quat n = pl_qnorm((pl_quat){xr[0], xr[1], xr[2], xr[3]});
	xr[0] = n.x;
	xr[1] = n.y;
	xr[2] = n.z;
	xr[3] = n.w;
}

// one sample's result into the store and the status file (device thread)
static void
store_sample(pl_quat nwu, bool centred, int64_t now, double t_s, uint32_t dev_ms, bool sbs_answer, bool fusion_own)
{
	float xr[4] = {0, 0, 0, 1};
	if (centred) {
		if (!pose_ok(nwu)) {
			reject_pose();
			return;
		}
		nwu_to_store(nwu, xr);
	}

	pthread_mutex_lock(&lock);
	const bool resumed = st.stalled;
	st.stalled = false;
	st.samples++;
	st.last_sample_ns = now;
	st.t_s = t_s;
	st.dev_ms = dev_ms;
	st.nwu[0] = nwu.x;
	st.nwu[1] = nwu.y;
	st.nwu[2] = nwu.z;
	st.nwu[3] = nwu.w;
	const bool sbs_changed = st.sbs_on != sbs_answer;
	st.sbs_on = sbs_answer;
	if (centred && !st.cur_centred) {
		st.recentred++;
	}
	st.cur_centred = centred;
	if (centred) {
		memcpy(st.xr, xr, sizeof st.xr);
		st.pose_ns = now;
		st.ever_held = true;
	}
	status_publish_locked(now, flags_now_locked(now, sbs_answer, fusion_own));
	if (sbs_changed) {
		pthread_cond_broadcast(&sbs_cv);
	}
	pthread_mutex_unlock(&lock);

	if (resumed) {
		host_log(PRH_LOG_INFO, "penguin_rayneo: the USB call returned and samples flow again; head tracking resumes");
	}
}

enum prh_pose_kind
prh_get_pose(float xr_quat[4], uint64_t *pose_ns)
{
	pthread_mutex_lock(&lock);
	float q[4];
	memcpy(q, st.xr, sizeof q);
	const int64_t at = st.pose_ns;
	const bool held = st.ever_held, centred = st.cur_centred, stalled = st.stalled;
	pthread_mutex_unlock(&lock);

	const int64_t now = mono_ns(), stale = (int64_t)(set.stale_ms > 0 ? set.stale_ms : 1) * NS_PER_MS;
	if (!held) {
		xr_quat[0] = xr_quat[1] = xr_quat[2] = 0.0f;
		xr_quat[3] = 1.0f;
		if (pose_ns != NULL) {
			*pose_ns = 0;
		}
		return PRH_POSE_NONE;
	}
	memcpy(xr_quat, q, sizeof q);
	if (pose_ns != NULL) {
		*pose_ns = (uint64_t)at;
	}
	const bool fresh = now - at <= stale;
	return centred && fresh && !stalled ? PRH_POSE_TRACKED : PRH_POSE_HELD;
}

/*
 *
 * 3D: on the device thread, inside the pose sink, once a sample.
 *
 */

static bool
sbs_answer_now(void)
{
	return rayneo_oss_device_is_sbs_mode(); // the glasses' own answer, never our request
}

static void
sbs_reconcile(int64_t now)
{
	if (!set.sbs) {
		return;
	}
	if (is_stopping()) {
		return; // the stopper alone decides about 2D
	}
	const bool want = set.sbs_while_running || __atomic_load_n(&spaces, __ATOMIC_ACQUIRE) > 0;
	if (want == sbs_answer_now()) {
		return;
	}
	if (dev.sbs_sent_ns != 0 && now - dev.sbs_sent_ns < SBS_RESEND_NS) {
		return;
	}
	dev.sbs_sent_ns = now;
	if (rayneo_oss_device_set_sbs_mode(want)) {
		dev.sbs_requested = want;
		__atomic_store_n(&asked_3d, want ? 1 : 0, __ATOMIC_RELEASE);
	}
}

void
prh_ref_space(bool in_use)
{
	if (in_use) {
		__atomic_add_fetch(&spaces, 1, __ATOMIC_ACQ_REL);
	} else {
		int n = __atomic_load_n(&spaces, __ATOMIC_ACQUIRE);
		while (n > 0 && !__atomic_compare_exchange_n(&spaces, &n, n - 1, false, __ATOMIC_ACQ_REL, __ATOMIC_ACQUIRE)) {
		}
	}
	if (cvs_ready) {
		pthread_mutex_lock(&lock);
		wake_flag = true; // the replay waits for the first space
		pthread_cond_broadcast(&wake_cv);
		pthread_mutex_unlock(&lock);
	}
}

bool
prh_wait_sbs(int timeout_ms)
{
	if (!created || !set.sbs || !set.sbs_while_running || set.replay_path[0] != '\0' || !plh_device_present()) {
		return false;
	}
	const struct timespec deadline = deadline_in(CLOCK_MONOTONIC, (int64_t)timeout_ms * NS_PER_MS);
	pthread_mutex_lock(&lock);
	while (!st.sbs_on && !is_stopping()) {
		if (pthread_cond_timedwait(&sbs_cv, &lock, &deadline) == ETIMEDOUT) {
			break;
		}
	}
	const bool on = st.sbs_on;
	pthread_mutex_unlock(&lock);
	return on;
}

/*
 *
 * The pose sink: the device thread, 500 times a second.
 *
 */

void
plh_pose_out(pl_pose pose)
{
	// checked before the chain: its pl_qnorm would turn NaN or zero into the identity, which looks valid
	if (!pose.has_orientation || !pose_ok(pose.orientation)) {
		reject_pose();
		return;
	}
	const int64_t now = mono_ns();
	if (dev.first_sample_ns == 0) {
		dev.first_sample_ns = now;
	}
	const double t_s = (double)(now - dev.first_sample_ns) / 1e9;
	const pl_quat q = pc_feed_nwu(&dev.chain, pose.orientation, t_s);
	const bool centred = pc_centred(&dev.chain);
	sbs_reconcile(now);
	store_sample(q, centred, now, t_s, pose.timestamp_ms, sbs_answer_now(), pfg_own_active());
}

/*
 *
 * The replay source: a full-rate log played on the log's own time, after the first reference space.
 *
 */

static bool
replay_load(const char *path)
{
	FILE *f = fopen(path, "rb");
	if (f == NULL) {
		return false;
	}
	unsigned char h[PFG_LOG_HEADER_SIZE];
	uint32_t hsize = 0, rsize = 0;
	bool ok = fread(h, 1, sizeof h, f) == sizeof h && memcmp(h, PFG_LOG_MAGIC, 8) == 0;
	if (ok) {
		memcpy(&hsize, h + 12, 4);
		memcpy(&rsize, h + 16, 4);
		ok = rsize == PFG_LOG_RECORD_SIZE && hsize >= PFG_LOG_HEADER_SIZE && fseek(f, (long)hsize, SEEK_SET) == 0;
	}
	long cap = 4096, n = 0;
	replay_rec *r = ok ? malloc(sizeof *r * (size_t)cap) : NULL;
	unsigned char b[PFG_LOG_RECORD_SIZE];
	while (r != NULL && fread(b, 1, sizeof b, f) == sizeof b) {
		if (n == cap) {
			cap *= 2;
			replay_rec *g = realloc(r, sizeof *r * (size_t)cap);
			if (g == NULL) {
				free(r);
				r = NULL;
				break;
			}
			r = g;
		}
		memcpy(&r[n].host, b, 8);
		memcpy(&r[n].dev, b + 8, 8);
		memcpy(r[n].acc, b + 16, 12);
		memcpy(r[n].gyro, b + 28, 12);
		memcpy(r[n].mag, b + 40, 12);
		n++;
	}
	fclose(f);
	if (r == NULL || n == 0) {
		free(r);
		return false;
	}
	rp.r = r;
	rp.n = n;
	return true;
}

// one record, through the core's pc_feed on the log's own time
static void
replay_feed(const replay_rec *x)
{
	ro_sample s;
	memset(&s, 0, sizeof s);
	for (int c = 0; c < 3; c++) {
		s.acc[c] = x->acc[c];
		s.gyro_dps[c] = (float)(x->gyro[c] * 180.0 / M_PI); // the log holds the backend's rad/s
		s.mag[c] = x->mag[c];
	}
	s.tick = (uint32_t)(x->dev / 100000ull); // the backend's device clock: 100 us ticks
	const int64_t now = mono_ns();
	const double t_s = (double)(x->host - rp.h0_ns) / 1e9;
	const pl_quat q = pc_feed(&dev.chain, &s, t_s);
	store_sample(q, pc_centred(&dev.chain), now, t_s, (uint32_t)(x->dev / 1000000ull), false, pfg_own_active());
}

static int64_t
replay_step(void)
{
	if (!rp.tried) {
		rp.tried = true;
		if (!replay_load(set.replay_path)) {
			host_log(PRH_LOG_ERROR, "penguin_rayneo: replay %s: not a readable full-rate log; nothing to play",
			         set.replay_path);
			rp.ended = true;
		}
	}
	if (rp.ended) {
		return PACE_NS; // wait until stopping
	}
	if (!rp.started) {
		if (__atomic_load_n(&spaces, __ATOMIC_ACQUIRE) == 0) {
			return REPLAY_IDLE_NS; // until the first reference space (prh_ref_space cuts the wait short)
		}
		rp.t0_ns = mono_ns();
		rp.h0_ns = rp.r[0].host;
		host_log(PRH_LOG_INFO, "penguin_rayneo: replay %s: %ld records, %.3f s, t0_monotonic_ns %lld log_t0_ns %llu",
		         set.replay_path, rp.n, (double)(rp.r[rp.n - 1].host - rp.h0_ns) / 1e9, (long long)rp.t0_ns,
		         (unsigned long long)rp.h0_ns);
		pc_reset(&dev.chain, &dev.chain_set);
		pthread_mutex_lock(&lock);
		st.connection++;
		st.connected = true;
		st.cur_centred = false;
		st.last_sample_ns = 0;
		pthread_mutex_unlock(&lock);
		rp.started = true;
		rp.next = 0;
	}
	const int64_t now = mono_ns();
	while (rp.next < rp.n && rp.t0_ns + (int64_t)(rp.r[rp.next].host - rp.h0_ns) <= now && !is_stopping()) {
		replay_feed(&rp.r[rp.next]);
		rp.next++;
	}
	if (rp.next >= rp.n) {
		rp.ended = true;
		const bool own = pfg_own_active();
		const int64_t end_ns = mono_ns(); // after the last record's store time, not this turn's start
		pthread_mutex_lock(&lock);
		st.connected = false;
		st.replay_ended = true;
		status_publish_locked(end_ns, flags_now_locked(end_ns, false, own));
		pthread_mutex_unlock(&lock);
		host_log(PRH_LOG_INFO, "penguin_rayneo: replay ended");
		return PACE_NS;
	}
	const int64_t due = rp.t0_ns + (int64_t)(rp.r[rp.next].host - rp.h0_ns) - now;
	return due > 0 ? due : 1;
}

/*
 *
 * The device loop.
 *
 */

int64_t
prh_device_step(void)
{
	if (!created || is_stopping()) {
		return 0;
	}
	if (set.replay_path[0] != '\0') {
		return replay_step();
	}
	uint8_t bus = 0, address = 0;
	char port[64] = "";
	const bool here = presence(&bus, &address, port, sizeof port);
	if (!here) {
		dev.unopenable_since_ns = 0; // an unplug starts the pace over
		return PACE_NS; // no attempt, no log line
	} else {
		rayneo_oss_set_target(bus, address);
	}
	if (!rayneo_oss_device_connect()) { // busy, no permission, re-enumerated
		const int64_t now = mono_ns();
		if (dev.unopenable_since_ns == 0) {
			dev.unopenable_since_ns = now;
		}
		return now - dev.unopenable_since_ns >= BUSY_AFTER_NS ? BUSY_PACE_NS : PACE_NS;
	}
	dev.unopenable_since_ns = 0;

	// a new connection: the chain starts over before its first sample
	pc_reset(&dev.chain, &dev.chain_set);
	dev.first_sample_ns = 0;
	dev.sbs_sent_ns = 0;
	dev.sbs_requested = false;
	pthread_mutex_lock(&lock);
	st.connection++;
	st.connected = true;
	st.cur_centred = false;
	st.last_sample_ns = 0;
	memcpy(st.port, port, sizeof st.port);
	pthread_mutex_unlock(&lock);

	rayneo_oss_block_on_device(); // returns when the connection ends

	const bool sbs = sbs_answer_now(), own = pfg_own_active();
	const int64_t now = mono_ns();
	pthread_mutex_lock(&lock);
	st.connected = false;
	const bool sbs_changed = st.sbs_on != sbs;
	st.sbs_on = sbs;
	status_publish_locked(now, flags_now_locked(now, sbs, own));
	if (sbs_changed) {
		pthread_cond_broadcast(&sbs_cv);
	}
	pthread_mutex_unlock(&lock);
	return PACE_NS;
}

static void
status_take(bool at_create, bool sbs, bool own);
static bool
other_live_writer(const char *path, uint32_t *pid, uint64_t *id, double *age_s);

// the status file another live writer holds (at create, or since it took the file over), looked at again (the tick;
// bounded: one open, one mapping, one read). Left alone while other_live_writer reads another writer's record written in
// the last LIVE_NS; taken over once that record is older or gone, or when it cannot be read whole: a writer that died
// in an update, or, rarely, a live one suspended in an update for the whole read (one of the two then yields)
static void
status_recheck(bool sbs, bool own)
{
	uint32_t pid = 0;
	uint64_t id = 0;
	double age = 0;
	bool other = other_live_writer(set.status_path, &pid, &id, &age);
	if (other) {
		return;
	}
	host_log(PRH_LOG_INFO, "penguin_rayneo: taking over the status file: the other writer's record went stale");
	status_take(false, sbs, own);
}

void
prh_tick(void)
{
	if (!created) {
		return;
	}
	bool fired = rayneo_oss_stall_check(); // reads two variables, takes no lock
	if (fired) {
		pthread_mutex_lock(&lock);
		st.stalled = true;
		pthread_mutex_unlock(&lock);
		host_log(PRH_LOG_ERROR,
		         "penguin_rayneo: a USB call to the glasses has not returned for 30 s; head tracking has stopped. To "
		         "recover, close the game, unplug and replug the glasses, then start it again");
	}
	const bool sbs = sbs_answer_now(), own = pfg_own_active();
	pthread_mutex_lock(&lock);
	const bool waiting = rec_wanted, lost = rec_lost;
	rec_lost = false;
	pthread_mutex_unlock(&lock);
	if (lost) {
		host_log(PRH_LOG_WARN, "penguin_rayneo: another process took the status file over; this run stops writing it, and "
		                       "takes it back once that record goes 2 s without a publish");
	}
	if (waiting && !is_stopping()) {
		status_recheck(sbs, own);
	}
	const int64_t now = mono_ns();
	pthread_mutex_lock(&lock);
	if (st.last_sample_ns == 0 || now - st.last_sample_ns >= CONNECTED_NS) {
		status_publish_locked(now, flags_now_locked(now, sbs, own)); // flags with no samples
	}
	pthread_mutex_unlock(&lock);
}

/*
 *
 * Threads.
 *
 */

// the wait between turns or ticks, cut short by stop (and, for the device thread, by a space taken)
static void
wait_ns(int64_t ns, bool device)
{
	const struct timespec deadline = deadline_in(CLOCK_MONOTONIC, ns);
	pthread_mutex_lock(&lock);
	while (!is_stopping() && !(device && wake_flag)) {
		if (pthread_cond_timedwait(&wake_cv, &lock, &deadline) == ETIMEDOUT) {
			break;
		}
	}
	if (device) {
		wake_flag = false;
	}
	pthread_mutex_unlock(&lock);
}

// start a host thread, counted in live_threads until its function returns
static bool
start_thread(pthread_t *t, void *(*body)(void *))
{
	__atomic_add_fetch(&live_threads, 1, __ATOMIC_ACQ_REL);
	if (pthread_create(t, NULL, body, NULL) != 0) {
		__atomic_sub_fetch(&live_threads, 1, __ATOMIC_ACQ_REL);
		return false;
	}
	return true;
}

// the last thing a host thread does
static void *
thread_ended(void)
{
	__atomic_sub_fetch(&live_threads, 1, __ATOMIC_ACQ_REL);
	return NULL;
}

static void *
device_main(void *arg)
{
	(void)arg;
	pthread_setname_np(pthread_self(), "rayneo dev"); // the kernel keeps 15 characters
	while (!is_stopping()) {
		const int64_t w = prh_device_step();
		if (w > 0 && !is_stopping()) {
			wait_ns(w, true);
		}
	}
	return thread_ended();
}

static void *
tick_main(void *arg)
{
	(void)arg;
	pthread_setname_np(pthread_self(), "rayneo tick");
	while (!is_stopping()) {
		prh_tick();
		wait_ns(NS_PER_S, false);
	}
	return thread_ended();
}

static void
nap_ms(long ms)
{
	struct timespec t = {ms / 1000, (ms % 1000) * NS_PER_MS};
	while (nanosleep(&t, &t) != 0 && errno == EINTR) {
	}
}

// destroy's stopper: 2D when the glasses report 3D or a 3D request is still outstanding (the core asks for their
// answer 600 ms after a switch), then the disconnect; it may block
static void
stopper_body(void)
{
	const bool answer_3d = rayneo_oss_device_is_sbs_mode();
	const bool send_2d = answer_3d || __atomic_load_n(&asked_3d, __ATOMIC_ACQUIRE) != 0;
	if (set.sbs && rayneo_oss_is_connected() && send_2d) {
		if (rayneo_oss_device_set_sbs_mode(false)) {
			__atomic_store_n(&asked_3d, 0, __ATOMIC_RELEASE);
			// the core asks for the glasses' state 600 ms after a switch; wait 1 s at most for "side by side off",
			// when their answer said 3D
			const int64_t t0 = mono_ns();
			for (int i = 0; answer_3d && i < 200 && rayneo_oss_device_is_sbs_mode() && mono_ns() - t0 < SBS_OFF_WAIT_NS;
			     i++) {
				nap_ms(5);
			}
		}
		if (rayneo_oss_device_is_sbs_mode()) {
			host_log(PRH_LOG_WARN, "penguin_rayneo: the glasses did not confirm 2D within 1 s; they may stay in 3D");
		}
	}
	rayneo_oss_disconnect(true);
}

static void *
stopper_main(void *arg)
{
	(void)arg;
	pthread_setname_np(pthread_self(), "rayneo stopper");
	stopper_body();
	return thread_ended();
}

// a join with a time limit; a thread that does not return is said and left (the process is ending anyway)
static bool
join_limited(pthread_t t, int ms, const char *name)
{
	const struct timespec deadline = deadline_in(CLOCK_REALTIME, (int64_t)ms * NS_PER_MS);
	if (pthread_timedjoin_np(t, NULL, &deadline) == 0) {
		return true;
	}
	host_log(PRH_LOG_ERROR,
	         "penguin_rayneo: the %s thread did not end within %d ms; it is left running, and the glasses may stay in "
	         "3D",
	         name, ms);
	pthread_detach(t);
	return false;
}

/*
 *
 * Settings.
 *
 */

void
prh_settings_default(struct prh_settings *s)
{
	memset(s, 0, sizeof *s);
	s->log_level = PRH_LOG_INFO;
	s->sbs = true;
	s->sbs_while_running = true;
	s->hz = 60;
	s->fov_diag_deg = 46.0f; // a runtime option too
	s->pitch_deg = -19.0f;   // a runtime option, never a compile-time constant
	s->stale_ms = 50;
	snprintf(s->status_path, sizeof s->status_path, "%s", PG_RECORD_PATH);
	snprintf(s->sysfs_root, sizeof s->sysfs_root, "/sys/bus/usb/devices");
}

static void
note(const char *format, ...) __attribute__((format(printf, 1, 2)));
static void
note(const char *format, ...)
{
	const size_t used = strlen(notes);
	if (used + 2 >= sizeof notes) {
		return;
	}
	va_list ap;
	va_start(ap, format);
	vsnprintf(notes + used, sizeof notes - used, format, ap);
	va_end(ap);
}

static bool
word_is(const char *v, const char *a, const char *b, const char *c, const char *d)
{
	return strcasecmp(v, a) == 0 || strcasecmp(v, b) == 0 || strcasecmp(v, c) == 0 || strcasecmp(v, d) == 0;
}

static void
env_bool(const char *name, bool *out)
{
	const char *v = getenv(name);
	if (v == NULL || v[0] == '\0') {
		return;
	}
	if (word_is(v, "1", "true", "on", "yes")) {
		*out = true;
	} else if (word_is(v, "0", "false", "off", "no")) {
		*out = false;
	} else {
		note(" %s=%s (not a yes or no; kept %s);", name, v, *out ? "on" : "off");
	}
}

static void
env_num(const char *name, double lo, double hi, double *out)
{
	const char *v = getenv(name);
	if (v == NULL || v[0] == '\0') {
		return;
	}
	char *end = NULL;
	errno = 0;
	const double d = strtod(v, &end);
	if (errno != 0 || end == v || *end != '\0' || !isfinite(d) || d < lo || d > hi) {
		note(" %s=%s (not a number from %g to %g; kept %g);", name, v, lo, hi, *out);
		return;
	}
	*out = d;
}

static void
env_text(const char *name, char *out, size_t size)
{
	const char *v = getenv(name);
	if (v != NULL && v[0] != '\0') {
		snprintf(out, size, "%s", v);
	}
}

void
prh_settings_from_env(struct prh_settings *s)
{
	prh_settings_default(s);
	notes[0] = '\0';

	const char *lv = getenv("PENGUIN_RAYNEO_LOG");
	if (lv != NULL && lv[0] != '\0') {
		static const char *names[] = {"trace", "debug", "info", "warn", "error"};
		int found = -1;
		for (int i = 0; i < 5; i++) {
			if (strcasecmp(lv, names[i]) == 0 || (lv[1] == '\0' && tolower((unsigned char)lv[0]) == names[i][0]) ||
			    (lv[1] == '\0' && lv[0] == '0' + i)) {
				found = i;
			}
		}
		if (found >= 0) {
			s->log_level = (enum prh_log_level)found;
		} else {
			note(" PENGUIN_RAYNEO_LOG=%s (not trace, debug, info, warn or error; kept info);", lv);
		}
	}
	env_bool("PENGUIN_RAYNEO_SBS", &s->sbs);
	env_bool("PENGUIN_RAYNEO_SBS_WHILE_RUNNING", &s->sbs_while_running);
	double d = s->hz;
	env_num("PENGUIN_RAYNEO_HZ", 1, 1000, &d);
	s->hz = (int)d;
	d = s->fov_diag_deg;
	env_num("PENGUIN_RAYNEO_FOV_DIAG_DEG", 1, 179, &d);
	s->fov_diag_deg = (float)d;
	d = s->pitch_deg;
	env_num("PENGUIN_RAYNEO_PITCH_DEG", -90, 90, &d);
	s->pitch_deg = (float)d;
	d = s->stale_ms;
	env_num("PENGUIN_RAYNEO_STALE_MS", 1, 60000, &d); // at least 1: no value turns the check off
	s->stale_ms = (int)d;

	const char *status = getenv("PENGUIN_RAYNEO_STATUS");
	if (status != NULL && strcmp(status, "off") == 0) {
		s->status_path[0] = '\0';
	} else {
		env_text("PENGUIN_RAYNEO_STATUS", s->status_path, sizeof s->status_path);
	}
	env_text("PENGUIN_RAYNEO_REPLAY", s->replay_path, sizeof s->replay_path);
	env_text("PENGUIN_RAYNEO_SYSFS", s->sysfs_root, sizeof s->sysfs_root);
}


/*
 *
 * The lifecycle.
 *
 */

// another writer's status record? Its writer id is set and is not this process's; or, when it carries no id (a writer
// that sets none), its pid is not this process's. Writers in separate PID namespaces share pids, so the pid alone cannot
// tell them apart; it is only the fallback.
static bool
foreign_record(const struct pg_record *r)
{
	const uint64_t id = pg_record_writer_id(r);
	if (id != 0) {
		return id != writer_id;
	}
	return r->writer_pid != (uint32_t)getpid();
}

// another writer's status record (foreign_record), written in the last 2 s (one writer only)
static bool
other_live_writer(const char *path, uint32_t *pid, uint64_t *id, double *age_s)
{
	const int fd = open(path, O_RDONLY | O_CLOEXEC);
	if (fd < 0) {
		return false;
	}
	bool live = false;
	struct stat sb;
	if (fstat(fd, &sb) == 0 && sb.st_size >= (off_t)sizeof(struct pg_record)) {
		void *m = mmap(NULL, sizeof(struct pg_record), PROT_READ, MAP_SHARED, fd, 0);
		if (m != MAP_FAILED) {
			struct pg_record r;
			if (pg_record_read(m, sizeof(struct pg_record), &r) == PG_READ_OK && foreign_record(&r)) {
				const int64_t age = mono_ns() - (int64_t)r.host_monotonic_ns;
				live = age > -LIVE_NS && age < LIVE_NS;
				*pid = r.writer_pid;
				*id = pg_record_writer_id(&r);
				*age_s = (double)age / 1e9;
			}
			munmap(m, sizeof(struct pg_record));
		}
	}
	close(fd);
	return live;
}

// map the status file and write it from now on: the header, then a first record (flags 0 at create; at a take-over,
// the flags as they stand). A file that cannot be mapped is said, and the host runs without it (no further look)
static void
status_take(bool at_create, bool sbs, bool own)
{
	int fd = -1;
	struct pg_record *r = pg_record_map_writer(set.status_path, &fd);
	if (r == NULL) {
		host_log(PRH_LOG_ERROR, "penguin_rayneo: cannot write the status file %s (%s); running without it",
		         set.status_path, strerror(errno));
		pthread_mutex_lock(&lock);
		rec_wanted = false;
		pthread_mutex_unlock(&lock);
		return;
	}
	pg_record_init(r, DEVICE_NAME, set.fov_diag_deg);
	host_log(PRH_LOG_INFO, "penguin_rayneo: writing the status file as writer id %016llx",
	         (unsigned long long)writer_id);
	pthread_mutex_lock(&lock);
	rec = r;
	rec_fd = fd;
	rec_wanted = false;
	const int64_t now = mono_ns();
	status_write_locked(now, at_create ? 0 : flags_now_locked(now, sbs, own));
	pthread_mutex_unlock(&lock);
}

bool
prh_create(const struct prh_settings *s, prh_log_sink log_sink, void *user)
{
	if (created) {
		return false;
	}
	const int left = __atomic_load_n(&live_threads, __ATOMIC_ACQUIRE);
	if (left != 0) {
		// said through the caller's own sink: the last host's sink may belong to a caller that is gone
		char line[160];
		snprintf(line, sizeof line,
		         "penguin_rayneo: %d thread(s) of the last host are still running (a USB call that has not returned); "
		         "no new host until they end",
		         left);
		if (log_sink != NULL) {
			log_sink(PRH_LOG_ERROR, line, user);
		} else {
			fprintf(stderr, "%s\n", line);
		}
		return false;
	}
	if (!cvs_ready) {
		pthread_condattr_t a;
		pthread_condattr_init(&a);
		pthread_condattr_setclock(&a, CLOCK_MONOTONIC);
		pthread_cond_init(&wake_cv, &a);
		pthread_cond_init(&sbs_cv, &a);
		pthread_condattr_destroy(&a);
		cvs_ready = true;
	}
	set = *s;
	if (set.stale_ms < 1) {
		set.stale_ms = 1;
	}
	sink = log_sink;
	sink_user = user;
	level = set.log_level;

	pthread_mutex_lock(&lock);
	memset(&st, 0, sizeof st);
	st.xr[3] = 1.0f;
	st.nwu[3] = 1.0f;
	wake_flag = false;
	rec_wanted = false;
	rec_lost = false;
	pthread_mutex_unlock(&lock);
	__atomic_store_n(&stopping, 0, __ATOMIC_RELEASE);
	__atomic_store_n(&recovering, 0, __ATOMIC_RELEASE);
	__atomic_store_n(&reexec_said, 0, __ATOMIC_RELEASE);
	__atomic_store_n(&reexec_n, 0u, __ATOMIC_RELEASE);
	__atomic_store_n(&spaces, 0, __ATOMIC_RELEASE);
	__atomic_store_n(&asked_3d, 0, __ATOMIC_RELEASE); // a new host; never per connection
	memset(&dev, 0, sizeof dev); // pc_reset runs on the device thread, before each connection or replay
	dev.chain_set = (pc_settings){.pitch_adjust_deg = set.pitch_deg, .calibration_s = CALIBRATION_S};
	free(rp.r);
	memset(&rp, 0, sizeof rp);
	threads_on = false;
	created = true;

	if (notes[0] != '\0') {
		host_log(PRH_LOG_WARN, "penguin_rayneo: settings not read:%s", notes);
		notes[0] = '\0';
	}
	host_log(PRH_LOG_INFO,
	         "penguin_rayneo: pitch adjustment %.1f deg, diagonal FOV %.1f deg, stale after %d ms, 3D %s%s, status %s%s%s",
	         (double)set.pitch_deg, (double)set.fov_diag_deg, set.stale_ms, set.sbs ? "on" : "never touched",
	         set.sbs && !set.sbs_while_running ? " (while a space is in use)" : "",
	         set.status_path[0] != '\0' ? set.status_path : "off", set.replay_path[0] != '\0' ? ", replay " : "",
	         set.replay_path);

	const pid_t me = getpid();
	if (writer_id == 0 || writer_pid != me) {
		writer_id = pg_record_new_writer_id();
		writer_pid = me;
	}
	if (set.status_path[0] != '\0') {
		uint32_t pid = 0;
		uint64_t other_id = 0;
		double age = 0;
		bool other = other_live_writer(set.status_path, &pid, &other_id, &age);
		if (other) {
			host_log(PRH_LOG_WARN,
			         "penguin_rayneo: the status file %s is written by another live process (pid %u, %.1f s ago); "
			         "this run does not write it while that record stays fresh, and takes it over once it goes 2 s "
			         "without a publish",
			         set.status_path, pid, age);
			if (other_id != 0) {
				host_log(PRH_LOG_INFO, "penguin_rayneo: that record's writer id is %016llx, this process's %016llx",
				         (unsigned long long)other_id, (unsigned long long)writer_id);
			} else {
				host_log(PRH_LOG_INFO,
				         "penguin_rayneo: that record carries no writer id (an older writer); told apart by its pid");
			}
			pthread_mutex_lock(&lock);
			rec_wanted = true; // the tick looks again
			pthread_mutex_unlock(&lock);
		} else {
			status_take(true, false, false);
		}
	}
	return true;
}

bool
prh_start(void)
{
	if (!created || threads_on) {
		return false;
	}
	if (!start_thread(&device_thread, device_main)) {
		host_log(PRH_LOG_ERROR, "penguin_rayneo: cannot start the device thread");
		return false;
	}
	if (!start_thread(&tick_thread, tick_main)) {
		host_log(PRH_LOG_ERROR, "penguin_rayneo: cannot start the tick thread");
		pthread_mutex_lock(&lock);
		__atomic_store_n(&stopping, 1, __ATOMIC_RELEASE);
		pthread_cond_broadcast(&wake_cv);
		pthread_mutex_unlock(&lock);
		stopper_body();
		join_limited(device_thread, DEVICE_JOIN_MS, "device");
		__atomic_store_n(&stopping, 0, __ATOMIC_RELEASE);
		return false;
	}
	threads_on = true;
	return true;
}

void
prh_info(struct prh_info *out)
{
	memset(out, 0, sizeof *out);
	pthread_mutex_lock(&lock);
	out->connection = st.connection;
	out->samples = st.samples;
	out->connected = st.connected;
	out->centred = st.cur_centred;
	out->ever_held = st.ever_held;
	out->stalled = st.stalled;
	out->sbs_on = st.sbs_on;
	out->status_on = rec != NULL;
	out->replay_ended = st.replay_ended;
	out->recentred = st.recentred;
	out->rejected = st.rejected;
	out->t_s = st.t_s;
	snprintf(out->port, sizeof out->port, "%s", st.port);
	pthread_mutex_unlock(&lock);
	out->recovering = plh_recovering();
	out->stopping = is_stopping();
	out->spaces_in_use = __atomic_load_n(&spaces, __ATOMIC_ACQUIRE);
	out->reexec_refused = __atomic_load_n(&reexec_n, __ATOMIC_ACQUIRE);
	out->threads_running = __atomic_load_n(&live_threads, __ATOMIC_ACQUIRE);
}

void
prh_destroy(void)
{
	if (!created) {
		return;
	}
	// 1. stop: plh_device_take gives NULL from now on, the pose sink sends nothing, and no new connection is made
	pthread_mutex_lock(&lock);
	__atomic_store_n(&stopping, 1, __ATOMIC_RELEASE);
	pthread_cond_broadcast(&wake_cv);
	pthread_cond_broadcast(&sbs_cv);
	pthread_mutex_unlock(&lock);

	// 2-4. the stopper, then the joins, each with a time limit
	bool all_joined = true;
	if (threads_on) {
		pthread_t stopper;
		if (start_thread(&stopper, stopper_main)) {
			all_joined &= join_limited(stopper, STOPPER_JOIN_MS, "stopper");
		} else {
			host_log(PRH_LOG_ERROR, "penguin_rayneo: cannot start the stopper thread; stopping inline");
			stopper_body();
		}
		all_joined &= join_limited(device_thread, DEVICE_JOIN_MS, "device");
		all_joined &= join_limited(tick_thread, TICK_JOIN_MS, "tick");
		threads_on = false;
	} else {
		stopper_body(); // single-step mode (the tests): no thread to wait for
	}

	// 5. the final status record: CONNECTED clear, SBS_ENABLED when the glasses last said 3D or a 3D request is still
	// outstanding (no 2D request went out since: errs toward the launcher's 2D tool running), RECOVERING as it stands
	const bool sbs = sbs_answer_now(), own = pfg_own_active();
	const bool sbs_final = sbs || __atomic_load_n(&asked_3d, __ATOMIC_ACQUIRE) != 0;
	pthread_mutex_lock(&lock);
	st.connected = false;
	st.sbs_on = sbs;
	const int64_t end_ns = mono_ns();
	status_publish_locked(end_ns, flags_now_locked(end_ns, sbs_final, own));
	if (rec != NULL) {
		munmap(rec, sizeof(struct pg_record)); // never unlinked
		close(rec_fd);
		rec = NULL;
		rec_fd = -1;
	}
	rec_wanted = false;
	const bool lost = rec_lost;
	rec_lost = false;
	pthread_mutex_unlock(&lock);
	if (lost) {
		host_log(PRH_LOG_WARN, "penguin_rayneo: another process took the status file over; this run ends without a last "
		                       "record in it");
	}
	if (all_joined) {
		free(rp.r); // a thread left running may still read it
		rp.r = NULL;
	}
	created = false;
}
