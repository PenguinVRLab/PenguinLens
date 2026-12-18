// Copyright 2026, Patrick Carey
// SPDX-License-Identifier: BSL-1.0
/*!
 * @file
 * @brief  Interface to the PenguinLens RayNeo driver: the RayNeo core hosted inside Monado as a direct 3DoF HMD.
 *
 * No Monado header is needed to include this file: the display values below are plain C.
 *
 * @ingroup drv_penguin_rayneo
 */

#pragma once

#include <math.h>
#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

struct xrt_device;
struct xrt_builder;

/*!
 * @defgroup drv_penguin_rayneo PenguinLens RayNeo driver (direct)
 * @ingroup drv
 *
 * @brief RayNeo Air glasses (the Air 3s, USB 1bbb:af50) read by the PenguinLens RayNeo core inside this process: the
 * core's open USB driver, its filter, gravity estimate, pose chain and level horizon. One pair per Monado service.
 *
 * The builder runs only when switched on; then it is certain of a head, glasses or not, so a session that switched it
 * on is never taken by other hardware that happens to be plugged in.
 *
 * Environment (read once, at create):
 *   PENGUIN_RAYNEO_ENABLE             1: the builder runs (default off; empty is off)
 *   PENGUIN_RAYNEO_LOG                the driver's and the core's lines: trace, debug, info (default), warn, error
 *   PENGUIN_RAYNEO_SBS                on (default): the driver may switch the glasses to side by side; off: never
 *   PENGUIN_RAYNEO_SBS_WHILE_RUNNING  on (default): side by side from create to destroy; off: only while a
 *                                     reference space is in use. At destroy the glasses go back to 2D whenever they
 *                                     report 3D (unless PENGUIN_RAYNEO_SBS is off)
 *   PENGUIN_RAYNEO_HZ                 the panel's rate reported to the compositor (default 60)
 *   PENGUIN_RAYNEO_FOV_DIAG_DEG       the diagonal field of view (default 46, RayNeo's figure for the Air 3s)
 *   PENGUIN_RAYNEO_PITCH_DEG          the display's pitch adjustment (default -19), a runtime value
 *   PENGUIN_RAYNEO_DRIFT_FIX          on (default): what the glasses take off their own gyroscope is added back, once the
 *                                     signal shows that they do it (core/include/penguin_selfzero.h); off: never
 *   PENGUIN_RAYNEO_COMPASS            on (default): the glasses' compass holds the heading, once it is seen to follow the
 *                                     gyroscope (core/include/penguin_compass.h); off: the heading is the gyroscope's alone
 *   PENGUIN_RAYNEO_STALE_MS           a pose older than this is not tracked (default 50, at least 1)
 *   PENGUIN_RAYNEO_STATUS             the status file (default /dev/shm/penguin_pose_v1; "off": none)
 *   PENGUIN_RAYNEO_REPLAY             a full-rate IMU log played instead of the glasses (needs PENGUIN_RAYNEO_ENABLE=1)
 *   PENGUIN_RAYNEO_SYSFS              where the presence look reads USB devices (default /sys/bus/usb/devices)
 *   PENGUIN_IMU_FULL, PENGUIN_IMU_LOG the core's IMU logs (core/include/penguin_imu_log.h, penguin_fusion_glue.h)
 * The service started in the background needs XRT_NO_STDIN=1 (Monado's own option), or it may stop at once.
 */

//! The panel, per eye: 1920x1080, shown as one 3840x1080 side-by-side screen.
#define PENGUIN_RAYNEO_PANEL_W 1920
#define PENGUIN_RAYNEO_PANEL_H 1080
//! The screen the compositor drives: both eyes side by side.
#define PENGUIN_RAYNEO_SCREEN_W (2 * PENGUIN_RAYNEO_PANEL_W)
#define PENGUIN_RAYNEO_SCREEN_H PENGUIN_RAYNEO_PANEL_H

/*!
 * Per-eye symmetric half angles (radians) of a flat panel of @p w x @p h seen through birdbath optics, from its
 * diagonal field of view: tan(half_h) = (w/d) tan(half_diag), tan(half_v) = (h/d) tan(half_diag), d = sqrt(w^2+h^2).
 * Exact for a flat virtual screen (46 deg gives 40.6 x 23.5 deg per eye, 43 deg gives 37.9 x 21.9).
 */
static inline void
penguin_rayneo_fov_from_diag(double diag_deg, double w, double h, double *half_h_rad, double *half_v_rad)
{
	const double d = sqrt(w * w + h * h);
	const double half_diag = diag_deg * 0.5 * 3.14159265358979323846 / 180.0;
	const double half_diag_tan = tan(half_diag);
	*half_h_rad = atan((w / d) * half_diag_tan);
	*half_v_rad = atan((h / d) * half_diag_tan);
}

/*!
 * The builder's switch: on only with PENGUIN_RAYNEO_ENABLE=1. @p value is that variable as it stands (NULL when unset)
 * and @p reads_true what Monado's own word list (debug_string_to_bool) makes of it: the list takes every word but its
 * "off" words for true, the empty string too, and here an empty value means off, like an unset one. A replay path
 * (PENGUIN_RAYNEO_REPLAY) only chooses where the samples come from; it never switches the builder on by itself.
 */
static inline bool
penguin_rayneo_switched_on(const char *value, bool reads_true, const char *replay)
{
	const bool enable = value != NULL && value[0] != '\0' && reads_true;
	(void)replay;
	return enable;
}

/*!
 * Create the HMD: reads the PENGUIN_RAYNEO_* options, starts the host's device and tick threads, and waits up to 3 s
 * for glasses that are present to report side by side, so the compositor's window is made for a display that is
 * already that wide. Returns NULL when the host is already running in this process.
 */
struct xrt_device *
penguin_rayneo_hmd_create(void);

/*!
 * The glasses are on the bus now (a fresh look in sysfs), with their USB bus and address. For the builder's log line.
 */
bool
penguin_rayneo_present(uint8_t *bus, uint8_t *address);

/*!
 * The builder: excluded from automatic discovery unless PENGUIN_RAYNEO_ENABLE=1; then certain of a head.
 */
struct xrt_builder *
t_builder_penguin_rayneo_create(void);

#ifdef __cplusplus
}
#endif
