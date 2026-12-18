// Copyright 2026, Patrick Carey
// SPDX-License-Identifier: BSL-1.0
/*!
 * @file
 * @brief  The host of the RayNeo core inside Monado, with no Monado type.
 *
 * The RayNeo core (src/, include/; BSL-1.0) asks its host for the 14 functions of the core's own
 * include/penguin_rayneo_host.h. This host defines them and runs the core: a device thread that owns every USB call of
 * the core, a once-a-second tick, a stopper for destroy, the pose store Monado's threads copy from, the status file
 * (/dev/shm/penguin_pose_v1 by default), the presence look in sysfs and the replay source. It is plain C with POSIX
 * threads, with no Monado type; the adapter (penguin_rayneo_hmd.c) turns it into an xrt_device.
 *
 * One instance per process: the core keeps its state in file-level statics, and so does the host.
 *
 * Note on the name: this file declares the prh_* API, so it is penguin_rayneo_prh.h; the core's seam header is
 * include/penguin_rayneo_host.h. penguin_rayneo_host.c checks with a _Static_assert that the core's seam header is the
 * one it included under that name.
 *
 * Threads:
 *  - the device thread loops prh_device_step(): every call into rayneo_oss_* but the stopper's;
 *  - the tick thread loops prh_tick() once a second: the core's lock-free stall check and the status refresh;
 *  - Monado's threads call prh_get_pose(), prh_ref_space(), prh_wait_sbs() and prh_info(): copies under the host's
 *    mutex, never a call into the device code;
 *  - the stopper, during prh_destroy() only: 2D if the glasses report 3D, then rayneo_oss_disconnect(true).
 * No host lock is held while the host calls into the core.
 *
 * @ingroup drv_penguin_rayneo
 */
#pragma once

#include <stdbool.h>
#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

//! Log levels, numbered as Monado's enum u_logging_level (trace 0 ... error 4), so the adapter casts.
enum prh_log_level
{
	PRH_LOG_TRACE = 0,
	PRH_LOG_DEBUG = 1,
	PRH_LOG_INFO = 2,
	PRH_LOG_WARN = 3,
	PRH_LOG_ERROR = 4,
};

/*!
 * Where the host's and the core's lines go: one line, without a trailing newline, at most 7 KiB. The adapter passes
 * u_log(); the default (NULL) writes to standard error. Called from any thread, never under a host lock.
 */
typedef void (*prh_log_sink)(enum prh_log_level level, const char *line, void *user);


//! The settings, read once at create. Runtime values, never compile-time ones.
struct prh_settings
{
	enum prh_log_level log_level; //!< PENGUIN_RAYNEO_LOG, default info
	bool sbs;                     //!< PENGUIN_RAYNEO_SBS, default on: the driver may switch the glasses' 3D
	bool sbs_while_running;       //!< PENGUIN_RAYNEO_SBS_WHILE_RUNNING, default on; off: 3D only while a space is used
	int hz;                       //!< PENGUIN_RAYNEO_HZ, default 60 (the adapter's; kept here with the others)
	float fov_diag_deg;           //!< PENGUIN_RAYNEO_FOV_DIAG_DEG, default 46
	float pitch_deg;              //!< PENGUIN_RAYNEO_PITCH_DEG, default -19: pc_settings.pitch_adjust_deg
	int stale_ms;                 //!< PENGUIN_RAYNEO_STALE_MS, default 50, at least 1
	char status_path[512];        //!< PENGUIN_RAYNEO_STATUS, default /dev/shm/penguin_pose_v1; "" (from "off"): none
	char replay_path[512];        //!< PENGUIN_RAYNEO_REPLAY: a full-rate log played instead of the glasses; "": none
	char sysfs_root[512];         //!< PENGUIN_RAYNEO_SYSFS, default /sys/bus/usb/devices
	/*!
	 * Reserved for several pairs (one pair now): a sysfs port name (`<bus>-<port path>`); when set,
	 * the presence look keeps only that port. No environment option sets it yet.
	 */
	char port[64];
};

//! The defaults.
void
prh_settings_default(struct prh_settings *s);

/*!
 * The defaults, then each PENGUIN_RAYNEO_* option set in the environment. Unreadable values keep the default and are
 * said in the log once the host is created. The adapter calls it once, at create.
 */
void
prh_settings_from_env(struct prh_settings *s);

//! The store's answer. The adapter maps it to relation flags.
enum prh_pose_kind
{
	PRH_POSE_NONE = 0,    //!< no centred pose since create: flags 0
	PRH_POSE_HELD = 1,    //!< the last orientation: ORIENTATION_VALID, POSITION_VALID
	PRH_POSE_TRACKED = 2, //!< ORIENTATION_VALID, ORIENTATION_TRACKED, POSITION_VALID; position 0
};

//! A copy of the host's state, for the adapter's u_var page.
struct prh_info
{
	uint32_t connection; //!< connections made since create
	uint64_t samples;    //!< samples published since create
	bool connected;      //!< a connection is open (between its connect and its end)
	bool centred;        //!< the current connection's chain has centred
	bool ever_held;      //!< a centred pose has been stored since create
	bool stalled;        //!< the core's stall check fired and no sample has come since
	bool sbs_on;         //!< the glasses' own answer, as last copied by the device thread
	bool recovering;     //!< plh_recovering()
	bool status_on;      //!< this process writes the status file
	bool stopping;       //!< destroy has begun
	bool replay_ended;
	int spaces_in_use;
	uint32_t reexec_refused; //!< restart requests refused
	int threads_running;     //!< host threads not yet returned (after destroy: the ones it had to leave behind)
	uint32_t rejected;       //!< poses refused before the store (not finite, not unit)
	uint32_t recentred;      //!< centrings since create
	double t_s;              //!< the last sample's t_s on its connection
	char port[64];           //!< the sysfs port of the glasses last seen
};

/*!
 * Set the host up: the settings, the log sink, the pose store, the status file (unless another live writer owns it).
 * Starts no thread. Returns false when the host is already created, or when a thread of the last host is still running (destroy left it
 * behind, stuck in a USB call): that is said through @p sink.
 */
bool
prh_create(const struct prh_settings *s, prh_log_sink sink, void *user);

//! Start the device and tick threads. Returns false when a thread could not be started (then none runs).
bool
prh_start(void);

/*!
 * One turn of the device loop: a presence look, a connect, a connection to its end, or a slice of the
 * replay. Returns the wait before the next turn, in ns; the device thread waits that long unless stop cuts it short.
 * Exported so it can be driven with no thread.
 */
int64_t
prh_device_step(void);

//! One tick: the core's stall check, then the status file's refresh when no sample came in the last second.
void
prh_tick(void);

/*!
 * The pose for Monado: the OpenXR orientation (x, y, z, w) and the host time it was stored, from the store under its
 * mutex. No prediction: the requested time is not used.
 */
enum prh_pose_kind
prh_get_pose(float xr_quat[4], uint64_t *pose_ns);

//! A reference space taken into use (true) or released (false): a counter, nothing more (3D follows at a sample).
void
prh_ref_space(bool in_use);

/*!
 * Wait up to @p timeout_ms for the glasses' own answer to say side by side on (create's wait). Returns
 * at once when the glasses are absent, 3D is not wanted or the answer already says on. Real time; Monado's thread.
 */
bool
prh_wait_sbs(int timeout_ms);

//! The glasses are on the bus now (a fresh look in sysfs), with their USB bus and address. For the builder's log line.
bool
prh_present(uint8_t *bus, uint8_t *address);

//! A copy of the host's state.
void
prh_info(struct prh_info *out);

/*!
 * Destroy: stop; the stopper (2D when the glasses report 3D, then the disconnect) joined 1.5 s at most,
 * the device thread 1 s at most, the tick at once; a thread that does not return is logged and left; then the final
 * status record. With no thread started (single-step mode) the stopper runs inline.
 */
void
prh_destroy(void);

#ifdef __cplusplus
}
#endif
