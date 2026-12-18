// Copyright 2026, Patrick Carey
// SPDX-License-Identifier: BSL-1.0
//
// Everything the RayNeo core (LICENSE) asks of whatever hosts it, and nothing more. The core calls these; a host
// defines them all (the Monado driver, penguin_rayneo_host.c; the 2D tool, penguin_rayneo_2d.c).
// The core's text reaches the host's log unchanged: tools read some of its lines.
#pragma once

#include "penguin_core_types.h"

#include <stdbool.h>

// --- logging, three levels; one line per call, ending in \n as the core writes it
void plh_log_info(const char *format, ...) __attribute__((format(printf, 1, 2)));
void plh_log_debug(const char *format, ...) __attribute__((format(printf, 1, 2)));
void plh_log_error(const char *format, ...) __attribute__((format(printf, 1, 2)));

// --- the folder for the core's settings files and logs: the path of `name` in it, from malloc (the caller frees it),
// or NULL. The folder need not exist.
char *plh_state_path(const char *name);

// --- switches
bool plh_tracker_off(void);  // the head tracker is switched off: samples are dropped, nothing counts as a failure
bool plh_debug_device(void); // the device's debug lines are wanted

// --- where each head pose goes (NWU, from the sample's device clock)
void plh_pose_out(pl_pose pose);

// --- the USB-drop recovery's hooks: the "recovering" mark in the pose record, and the restart in place
void plh_set_recovering(bool on);
bool plh_recovering(void);
bool plh_restarted(void);                // this process was restarted in place by the recovery
bool plh_reexec(const char *reason);     // restart in place; returns only when refused (then false) or failed

// --- the device's lifecycle as the host sees it
void *plh_device_take(void);             // the glasses the host is tracking now (NULL: none); hand it back with:
void plh_device_give(void *device);
bool plh_device_present(void);           // the glasses are on the bus
