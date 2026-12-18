// Copyright 2026, Patrick Carey
// SPDX-License-Identifier: BSL-1.0
/*!
 * @file
 * @brief  The PenguinLens RayNeo driver's xrt_device: a thin adapter over the host (penguin_rayneo_prh.h), which runs
 *         the RayNeo core in this process.
 *
 * What it does, and nothing more:
 *  - create: the settings from the host (prh_settings_from_env: the adapter reads no environment itself), the host
 *    created with Monado's logger as its sink, the device's calls (Monado's filler first, so no call is left NULL),
 *    the display, the debug page; then the host's threads, and up to 3 s for glasses that are present to report side
 *    by side;
 *  - get_tracked_pose: a copy from the host's store (prh_get_pose), mapped to relation flags: none before
 *    any centred pose; ORIENTATION_VALID | POSITION_VALID when held; TRACKED added while fresh. Position 0: the
 *    builder lifts the head to standing height. No prediction;
 *  - ref_space_usage: the host's counter (3D follows on the device thread, never here);
 *  - destroy: the host's bounded destroy (at most about 3 s), then the device.
 * No Monado thread calls into the RayNeo core: every call here is a copy under the host's mutex.
 *
 * The display: 1920x1080 per eye, one 3840x1080 side-by-side screen, no distortion (birdbath optics),
 * the per-eye field of view from the diagonal setting (penguin_rayneo_fov_from_diag), the panel rate from the
 * setting, eye offsets from Monado's IPD (u_device_get_view_poses).
 *
 * @ingroup drv_penguin_rayneo
 */

#include "penguin_rayneo_interface.h"
#include "penguin_rayneo_prh.h"

#include "xrt/xrt_defines.h"
#include "xrt/xrt_device.h"

#include "math/m_mathinclude.h"

#include "util/u_device.h"
#include "util/u_distortion_mesh.h"
#include "util/u_logging.h"
#include "util/u_misc.h"
#include "util/u_time.h"
#include "util/u_var.h"

#include <stdarg.h>
#include <stdio.h>
#include <string.h>

#define PR_SBS_WAIT_MS 3000 //!< create's wait for the glasses' own "side by side on"
#define PR_LINE_MAX 7168    //!< Monado's logger takes at most 7 KiB a line

struct penguin_rayneo_hmd
{
	struct xrt_device base;

	struct prh_settings set;
	enum u_logging_level log_level; //!< the driver's level (PENGUIN_RAYNEO_LOG), shown on the debug page
	bool host_created;

	int last_kind; //!< the last pose kind reported (atomic), for one log line per change

	//! The debug page (u_var): copies refreshed at get_tracked_pose.
	struct prh_info info;
	int32_t kind_shown;
	struct xrt_pose debug_pose;
};

static inline struct penguin_rayneo_hmd *
penguin_rayneo_hmd(struct xrt_device *xdev)
{
	return (struct penguin_rayneo_hmd *)xdev;
}


/*
 *
 * Logging: one line, through Monado's logger, under the driver's own name.
 *
 */

static enum u_logging_level pr_level = U_LOGGING_INFO; // the driver's level; the host filters its own lines

// the host's sink: the host has already applied the level and stripped the core's trailing newline
static void
pr_sink(enum prh_log_level level, const char *line, void *user)
{
	(void)user;
	u_log(__FILE__, __LINE__, "penguin_rayneo", (enum u_logging_level)level, "%s", line);
}

static void __attribute__((format(printf, 2, 3)))
pr_log(enum u_logging_level level, const char *format, ...)
{
	if (level < pr_level) {
		return;
	}
	char line[PR_LINE_MAX];
	va_list ap;
	va_start(ap, format);
	vsnprintf(line, sizeof line, format, ap);
	va_end(ap);
	u_log(__FILE__, __LINE__, "penguin_rayneo", level, "%s", line);
}


/*
 *
 * Device functions.
 *
 */

static const char *
kind_name(int kind)
{
	switch (kind) {
	case PRH_POSE_TRACKED: return "tracked";
	case PRH_POSE_HELD: return "held (not tracked)";
	default: return "none";
	}
}

static xrt_result_t
penguin_rayneo_get_tracked_pose(struct xrt_device *xdev,
                                enum xrt_input_name name,
                                int64_t at_timestamp_ns,
                                struct xrt_space_relation *out_relation)
{
	struct penguin_rayneo_hmd *pr = penguin_rayneo_hmd(xdev);
	(void)at_timestamp_ns; // 3DoF with no angular velocity in the store: no prediction

	if (name != XRT_INPUT_GENERIC_HEAD_POSE) {
		U_LOG_XDEV_UNSUPPORTED_INPUT(&pr->base, pr->log_level, name);
		return XRT_ERROR_INPUT_UNSUPPORTED;
	}

	float q[4];
	uint64_t pose_ns = 0;
	const enum prh_pose_kind kind = prh_get_pose(q, &pose_ns);

	struct xrt_space_relation rel = XRT_SPACE_RELATION_ZERO;
	if (kind != PRH_POSE_NONE) {
		rel.pose.orientation.x = q[0];
		rel.pose.orientation.y = q[1];
		rel.pose.orientation.z = q[2];
		rel.pose.orientation.w = q[3];
		// Position VALID (not tracked) at the tracking origin: without it Monado places LOCAL 1.6 m above the head
		rel.relation_flags = (enum xrt_space_relation_flags)(XRT_SPACE_RELATION_ORIENTATION_VALID_BIT |
		                                                     XRT_SPACE_RELATION_POSITION_VALID_BIT);
		if (kind == PRH_POSE_TRACKED) {
			rel.relation_flags = (enum xrt_space_relation_flags)(rel.relation_flags |
			                                                     XRT_SPACE_RELATION_ORIENTATION_TRACKED_BIT);
		}
	}
	*out_relation = rel;

	const int before = __atomic_exchange_n(&pr->last_kind, (int)kind, __ATOMIC_ACQ_REL);
	if (before != (int)kind) {
		pr_log(kind == PRH_POSE_TRACKED ? U_LOGGING_INFO : U_LOGGING_WARN, "penguin_rayneo: head pose %s -> %s",
		       kind_name(before), kind_name((int)kind));
	}

	// the debug page's copies (a debug view: written without a lock, like Monado's other drivers)
	prh_info(&pr->info);
	pr->kind_shown = (int32_t)kind;
	pr->debug_pose = rel.pose;
	return XRT_SUCCESS;
}

static xrt_result_t
penguin_rayneo_ref_space_usage(struct xrt_device *xdev,
                               enum xrt_reference_space_type type,
                               enum xrt_input_name name,
                               bool used)
{
	(void)xdev;
	(void)name;
	prh_ref_space(used);
	pr_log(U_LOGGING_DEBUG, "penguin_rayneo: reference space %d %s", (int)type, used ? "used" : "released");
	return XRT_SUCCESS;
}

static void
penguin_rayneo_destroy(struct xrt_device *xdev)
{
	struct penguin_rayneo_hmd *pr = penguin_rayneo_hmd(xdev);

	if (pr->host_created) {
		prh_destroy(); // bounded: the stopper 1.5 s, the device thread 1 s, the tick at once
		pr->host_created = false;
	}
	u_var_remove_root(pr);
	u_device_free(&pr->base);
}


/*
 *
 * Creation.
 *
 */

bool
penguin_rayneo_present(uint8_t *bus, uint8_t *address)
{
	return prh_present(bus, address);
}

static void
penguin_rayneo_display(struct penguin_rayneo_hmd *pr, double *fov_h_deg, double *fov_v_deg)
{
	const int w = PENGUIN_RAYNEO_PANEL_W, h = PENGUIN_RAYNEO_PANEL_H;
	const int hz = pr->set.hz > 0 ? pr->set.hz : 60;

	pr->base.hmd->blend_modes[0] = XRT_BLEND_MODE_OPAQUE;
	pr->base.hmd->blend_mode_count = 1;
	pr->base.hmd->view_count = 2;
	pr->base.hmd->screens[0].w_pixels = PENGUIN_RAYNEO_SCREEN_W;
	pr->base.hmd->screens[0].h_pixels = PENGUIN_RAYNEO_SCREEN_H;
	pr->base.hmd->screens[0].nominal_frame_interval_ns = (uint64_t)((double)U_TIME_1S_IN_NS / (double)hz);

	double half_h = 0.0, half_v = 0.0;
	penguin_rayneo_fov_from_diag((double)pr->set.fov_diag_deg, (double)w, (double)h, &half_h, &half_v);
	const struct xrt_fov fov = {
	    .angle_left = (float)-half_h,
	    .angle_right = (float)half_h,
	    .angle_up = (float)half_v,
	    .angle_down = (float)-half_v,
	};
	for (uint32_t eye = 0; eye < 2; eye++) {
		pr->base.hmd->views[eye].display.w_pixels = w;
		pr->base.hmd->views[eye].display.h_pixels = h;
		pr->base.hmd->views[eye].viewport.x_pixels = eye == 0 ? 0 : w;
		pr->base.hmd->views[eye].viewport.y_pixels = 0;
		pr->base.hmd->views[eye].viewport.w_pixels = w;
		pr->base.hmd->views[eye].viewport.h_pixels = h;
		pr->base.hmd->views[eye].rot = u_device_rotation_ident;
		pr->base.hmd->distortion.fov[eye] = fov;
	}
	u_distortion_mesh_set_none(&pr->base); // birdbath optics: no distortion

	*fov_h_deg = 2.0 * half_h * 180.0 / M_PI;
	*fov_v_deg = 2.0 * half_v * 180.0 / M_PI;
}

struct xrt_device *
penguin_rayneo_hmd_create(void)
{
	struct prh_settings set;
	prh_settings_from_env(&set); // the host reads PENGUIN_RAYNEO_*; the adapter reads no environment itself
	pr_level = (enum u_logging_level)set.log_level;

	enum u_device_alloc_flags flags = (enum u_device_alloc_flags)(U_DEVICE_ALLOC_HMD | U_DEVICE_ALLOC_TRACKING_NONE);
	struct penguin_rayneo_hmd *pr = U_DEVICE_ALLOCATE(struct penguin_rayneo_hmd, flags, 1, 0);
	if (pr == NULL) {
		pr_log(U_LOGGING_ERROR, "penguin_rayneo: cannot allocate the device");
		return NULL;
	}
	pr->set = set;
	pr->log_level = pr_level;
	pr->last_kind = PRH_POSE_NONE;

	if (!prh_create(&pr->set, pr_sink, NULL)) {
		pr_log(U_LOGGING_ERROR, "penguin_rayneo: the host is already running in this process, or its last thread has not ended; one pair per service");
		u_device_free(&pr->base);
		return NULL;
	}
	pr->host_created = true;

	// Every call first (Monado's filler: the optional ones as "not implemented", so none is left NULL; the IPC server
	// calls the battery query without checking the flag), then ours.
	u_device_populate_function_pointers(&pr->base, penguin_rayneo_get_tracked_pose, penguin_rayneo_destroy);
	pr->base.update_inputs = u_device_noop_update_inputs;
	pr->base.get_view_poses = u_device_get_view_poses; // eye offsets from the compositor's IPD (63 mm default)
	pr->base.get_visibility_mask = u_device_get_visibility_mask;
	pr->base.ref_space_usage = penguin_rayneo_ref_space_usage;

	// Identity and capabilities.
	snprintf(pr->base.str, XRT_DEVICE_NAME_LEN, "RayNeo Air (PenguinLens direct)");
	snprintf(pr->base.serial, XRT_DEVICE_NAME_LEN, "penguin_rayneo 1bbb:af50");
	pr->base.name = XRT_DEVICE_GENERIC_HMD;
	pr->base.device_type = XRT_DEVICE_TYPE_HMD;
	pr->base.inputs[0].name = XRT_INPUT_GENERIC_HEAD_POSE;
	pr->base.supported.orientation_tracking = true;
	pr->base.supported.position_tracking = false;
	pr->base.supported.ref_space_usage = true;

	double fov_h = 0.0, fov_v = 0.0;
	penguin_rayneo_display(pr, &fov_h, &fov_v);

	// The debug page.
	u_var_add_root(pr, "PenguinLens RayNeo (direct)", true);
	u_var_add_pose(pr, &pr->debug_pose, "pose");
	u_var_add_ro_i32(pr, &pr->kind_shown, "pose kind (0 none, 1 held, 2 tracked)");
	u_var_add_ro_u32(pr, &pr->info.connection, "connections");
	u_var_add_ro_u64(pr, &pr->info.samples, "samples");
	u_var_add_ro_u32(pr, &pr->info.recentred, "centrings");
	u_var_add_ro_u32(pr, &pr->info.reexec_refused, "restarts refused");
	u_var_add_ro_u32(pr, &pr->info.rejected, "poses refused");
	u_var_add_ro_f64(pr, &pr->info.t_s, "t_s on the connection");
	u_var_add_ro_text(pr, pr->info.port, "port");

	if (!prh_start()) {
		pr_log(U_LOGGING_ERROR, "penguin_rayneo: the host's threads could not be started");
		penguin_rayneo_destroy(&pr->base);
		return NULL;
	}

	// Side by side before the compositor makes its 3840x1080 window. Returns at once with no glasses,
	// with 3D not wanted, or in a replay.
	const bool sbs_on = prh_wait_sbs(PR_SBS_WAIT_MS);

	pr_log(U_LOGGING_INFO,
	       "penguin_rayneo: created: panel %dx%d per eye (screen %dx%d) at %d Hz, diagonal FOV %.1f deg -> per eye "
	       "h %.1f v %.1f deg, pitch %.1f deg, stale limit %d ms, side by side %s%s",
	       PENGUIN_RAYNEO_PANEL_W, PENGUIN_RAYNEO_PANEL_H, PENGUIN_RAYNEO_SCREEN_W, PENGUIN_RAYNEO_SCREEN_H,
	       pr->set.hz > 0 ? pr->set.hz : 60, (double)pr->set.fov_diag_deg, fov_h, fov_v, (double)pr->set.pitch_deg,
	       pr->set.stale_ms, !pr->set.sbs ? "never touched" : pr->set.sbs_while_running ? "while running" : "while a space is used",
	       sbs_on ? " (the glasses report it on)" : "");

	return &pr->base;
}
