// Copyright 2026, Patrick Carey
// SPDX-License-Identifier: BSL-1.0
//
// The RayNeo backend (src/devices/rayneo_oss.c): the glasses read over libusb.
// Part of PenguinLens's RayNeo core, under BSL-1.0 (LICENSE). It reaches its host only through
// include/penguin_rayneo_host.h.
#pragma once

#include <stdbool.h>
#include <stdint.h>

// the glasses' USB IDs (the RayNeo Air 3s: 1bbb:af50)
#define RO_USB_VENDOR 0x1bbb
#define RO_USB_PRODUCT 0xaf50
// sensor samples per second
#define RO_SAMPLE_RATE_HZ 500

// True for the glasses' USB IDs.
bool rayneo_oss_wants(uint16_t vendor_id, uint16_t product_id);
// the USB bus and address where the hotplug saw the glasses: the next connection looks there first
void rayneo_oss_set_target(uint8_t usb_bus, uint8_t usb_address);

// open the glasses, claim their interface, switch the sensors on; true when connected
bool rayneo_oss_device_connect(void);
// read samples until the glasses go, fall silent or a disconnect is asked for; then close and count the recovery
void rayneo_oss_block_on_device(void);
// true once the glasses' answer to a device-info request has said side by side on (and until one says off)
bool rayneo_oss_device_is_sbs_mode(void);
// true once the glasses have answered a device-info request since the last connect, whatever the answer said (the
// connect asks for one); rayneo_oss_device_is_sbs_mode() then holds that answer's state
bool rayneo_oss_device_mode_answer_seen(void);
bool rayneo_oss_device_set_sbs_mode(bool enabled);
bool rayneo_oss_is_connected(void);
void rayneo_oss_disconnect(bool soft);

// The USB-drop recovery's watchdog: asks the host to restart the process in place (plh_reexec, which a host may
// refuse) when a USB call on the device thread has not returned for 30 s. Its thread calls this once a second; a build
// with RO_HOST_RUNS_STALL_CHECK (a host with its own tick) starts no thread and calls it itself. Returns true when it
// asked for a restart.
bool rayneo_oss_stall_check(void);
