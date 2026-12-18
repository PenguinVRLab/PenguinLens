// Copyright 2026, Patrick Carey
// SPDX-License-Identifier: BSL-1.0
/*!
 * @file
 * @brief  Builder for the PenguinLens RayNeo driver (direct): switched on by PENGUIN_RAYNEO_ENABLE=1, then certain of
 *         a head, glasses or not.
 *
 * Why certain even with no glasses on the bus: the prober takes the first builder that is certain of a head before any
 * that is only maybe (p_prober.c), so a maybe here would hand a glasses session to a PS VR2 that is also plugged in.
 * Switched off (the default), the builder is excluded from automatic discovery, so a PS VR2 or WiVRn session never
 * runs it. That is how Monado's own switched builders work (target_builder_simulated.c, target_builder_qwerty.c).
 * It sits in the list right after the simulated builder: above every hardware builder, below the test builders.
 *
 * With no glasses at start the head exists and reports no pose; the driver's device thread looks for the glasses once
 * a second and connects when they arrive.
 *
 * @ingroup xrt_iface
 */

#include "xrt/xrt_config_drivers.h"
#include "xrt/xrt_prober.h"
#include "xrt/xrt_system.h"
#include "xrt/xrt_tracking.h"

#include "util/u_debug.h"
#include "util/u_misc.h"
#include "util/u_logging.h"

#include "target_builder_helpers.h"

#include "penguin_rayneo/penguin_rayneo_interface.h"

#include <stdio.h>
#include <stdlib.h>

#ifndef XRT_BUILD_DRIVER_PENGUIN_RAYNEO
#error "Must only be built with XRT_BUILD_DRIVER_PENGUIN_RAYNEO set"
#endif

// the builder's switch only; every other option is read once, by the driver's host, at create
DEBUG_GET_ONCE_OPTION(pr_enable, "PENGUIN_RAYNEO_ENABLE", NULL)
DEBUG_GET_ONCE_OPTION(pr_replay, "PENGUIN_RAYNEO_REPLAY", NULL)
DEBUG_GET_ONCE_LOG_OPTION(pr_builder_log, "PENGUIN_RAYNEO_LOG", U_LOGGING_INFO)

static const char *driver_list[] = {
    "penguin_rayneo",
};

struct penguin_rayneo_builder
{
	struct t_builder base;
	enum u_logging_level log_level;
};

#define PRB_INFO(b, ...) U_LOG_IFL_I((b)->log_level, __VA_ARGS__)
#define PRB_ERROR(b, ...) U_LOG_IFL_E((b)->log_level, __VA_ARGS__)

static bool
penguin_rayneo_enabled(void)
{
	const char *value = debug_get_option_pr_enable();
	return penguin_rayneo_switched_on(value, debug_string_to_bool(value), debug_get_option_pr_replay());
}

static xrt_result_t
penguin_rayneo_estimate_system(struct xrt_builder *xb,
                               cJSON *config,
                               struct xrt_prober *xp,
                               struct xrt_builder_estimate *estimate)
{
	struct penguin_rayneo_builder *b = (struct penguin_rayneo_builder *)xb;
	(void)config;
	(void)xp;

	U_ZERO(estimate);
	if (!penguin_rayneo_enabled()) {
		return XRT_SUCCESS; // not switched on: excluded from discovery anyway
	}
	estimate->certain.head = true;

	// for the record only: the estimate does not depend on it
	uint8_t bus = 0, address = 0;
	const char *replay = debug_get_option_pr_replay();
	if (replay != NULL && replay[0] != '\0') {
		PRB_INFO(b, "penguin_rayneo: switched on (replay %s) -> certain head", replay);
	} else if (penguin_rayneo_present(&bus, &address)) {
		PRB_INFO(b, "penguin_rayneo: switched on, glasses on the bus (bus %u address %u) -> certain head",
		         (unsigned)bus, (unsigned)address);
	} else {
		PRB_INFO(b, "penguin_rayneo: switched on, no glasses on the bus yet -> certain head (looks once a second)");
	}
	return XRT_SUCCESS;
}

static xrt_result_t
penguin_rayneo_open_system_impl(struct xrt_builder *xb,
                                cJSON *config,
                                struct xrt_prober *xp,
                                struct xrt_tracking_origin *origin,
                                struct xrt_system_devices *xsysd,
                                struct xrt_frame_context *xfctx,
                                struct t_builder_options *tbo)
{
	struct penguin_rayneo_builder *b = (struct penguin_rayneo_builder *)xb;
	(void)config;
	(void)xp;
	(void)origin;
	(void)xfctx;

	struct xrt_device *head = penguin_rayneo_hmd_create();
	if (head == NULL) {
		PRB_ERROR(b, "penguin_rayneo: HMD creation failed");
		return XRT_ERROR_DEVICE_CREATION_FAILED;
	}

	// Anything other than "none": the space overseer treats a "none" origin as untracked.
	head->tracking_origin->type = XRT_TRACKING_TYPE_OTHER;
	snprintf(head->tracking_origin->name, XRT_TRACKING_NAME_LEN, "PenguinLens RayNeo (3DoF)");
	// A 3DoF head sits at a fixed standing height (the 1.6 m Monado assumes when it cannot see the head), so LOCAL is
	// created at the head and LOCAL_FLOOR / STAGE keep a floor 1.6 m below it.
	head->tracking_origin->initial_offset.position.y = 1.6f;

	xsysd->static_xdevs[xsysd->static_xdev_count++] = head;
	tbo->head = head;

	return XRT_SUCCESS;
}

static void
penguin_rayneo_builder_destroy(struct xrt_builder *xb)
{
	free(xb);
}

struct xrt_builder *
t_builder_penguin_rayneo_create(void)
{
	struct penguin_rayneo_builder *b = U_TYPED_CALLOC(struct penguin_rayneo_builder);
	b->log_level = debug_get_log_option_pr_builder_log();

	b->base.base.estimate_system = penguin_rayneo_estimate_system;
	b->base.base.open_system = t_builder_open_system_static_roles;
	b->base.base.destroy = penguin_rayneo_builder_destroy;
	b->base.base.identifier = "penguin_rayneo";
	b->base.base.name = "PenguinLens RayNeo glasses (direct)";
	b->base.base.driver_identifiers = driver_list;
	b->base.base.driver_identifier_count = ARRAY_SIZE(driver_list);
	b->base.base.exclude_from_automatic_discovery = !penguin_rayneo_enabled();

	b->base.open_system_static_roles = penguin_rayneo_open_system_impl;

	return &b->base.base;
}
