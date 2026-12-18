// Copyright 2026, Patrick Carey
// SPDX-License-Identifier: BSL-1.0
//
// The RayNeo backend: RayNeo Air glasses (USB 1bbb:af50) read over libusb by their
// protocol (include/devices/rayneo_oss_proto.h). Part of PenguinLens's RayNeo core, under BSL-1.0 (LICENSE): it
// reaches its host only through include/penguin_rayneo_host.h.
//
// It delivers readings, not a head pose: the core's filter (include/penguin_fusion_glue.h) computes the pose that is
// published.
//
// The connection: open the glasses at the USB address the hotplug saw, claim the interface that has the interrupt IN
// endpoint (the kernel's HID driver is detached while it is claimed), switch the sensors on, ask for the device info.
// block_on_device reads frames until the glasses go away, the sensors fall silent for SILENT_MS, or a disconnect is
// asked for; the host then connects again while the glasses are present.
//
// USB-drop recovery: a connection fails when it ends, with the glasses present, the driver on and nobody asking,
// before its samples have spanned HEALTHY_MS. Failed connections in a row: 1, a new connection (every connection is a
// fresh libusb context, open and claim); 2, a USB reset of the glasses before the next connection; 3, a restart of the
// whole process in place (the host's plh_reexec; refused, the next failures reset again).
// Samples that stop after a healthy run count as failure 1. From the first failure until HEALTHY_MS of samples the
// pose record says RECOVERING. An unplug clears it all; switching the driver off is never counted; glasses that
// cannot be opened (another program holds them, or no permission) are marked recovering but never reset or restarted.
// A watchdog restarts in place when a USB call on the device thread has not returned for STALL_MS.
//
// RO_HOST_RUNS_STALL_CHECK: the watchdog thread is not started; the host calls rayneo_oss_stall_check() once a second.
#include "devices/rayneo_oss.h"
#include "devices/rayneo_oss_proto.h"
#include "devices/rayneo_oss_pose.h"
#include "penguin_fusion_glue.h"
#include "penguin_rayneo_host.h"

#include <libusb.h>
#include <math.h>
#include <pthread.h>
#include <stdatomic.h>
#include <stdbool.h>
#include <stdint.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <time.h>
#include <unistd.h>

// a connection whose samples span this long is healthy: it ends a recovery
#define HEALTHY_MS 10000
// a USB call on the device thread that has not returned for this long: restart in place
#define STALL_MS 30000

// no sample for this long on a connection that had them: end it (the host reconnects while the glasses are present)
#define SILENT_MS 3000
// no first sample this long after the sensors were switched on: ask once more, then give up the connection
#define FIRST_SAMPLE_RESEND_MS 2000
#define FIRST_SAMPLE_GIVE_UP_MS 6000
// ask for the device info (the side-by-side state) this often, and soon after a 3D/2D switch
#define INFO_EVERY_MS 5000
#define INFO_AFTER_SWITCH_MS 600

static int64_t mono_ms(void) {
    struct timespec ts;
    clock_gettime(CLOCK_MONOTONIC, &ts);
    return (int64_t)ts.tv_sec * 1000 + ts.tv_nsec / 1000000;
}

// --- the USB-drop recovery's state (see the top of this file)

static int failures = 0;                 // failed connections in a row
static const char *recovery_step = NULL; // the step taken last: "a new connection", "a USB reset" or "a restart"
static atomic_bool reset_due = false;  // reset the glasses before the next connection
static bool restart_noted = false;       // a restarted process has marked itself recovering
// the watchdog's view, atomics and no lock: the device thread is inside connect or block, and its last sign of life
static atomic_int in_call = 0;
static _Atomic int64_t beat_ms = 0;

static void set_recovering(bool on) {
    plh_set_recovering(on);
}

static void recovery_clear(void) {
    failures = 0;
    recovery_step = NULL;
    reset_due = false;
    set_recovering(false);
}

// a connection failed: count it and take the next step
static void connection_failed(const char *why) {
    failures++;
    set_recovering(true);
    plh_log_info("rayneo_oss: failed connection %d (%s)\n", failures, why);
    if (failures >= 3) {
        recovery_step = "a restart";
        plh_reexec("no healthy samples after a USB reset"); // returns only when the cap refuses or exec fails
    }
    if (failures >= 2) {
        recovery_step = "a USB reset";
        reset_due = true;
        return;
    }
    recovery_step = "a new connection";
}

// --- the USB connection

static pthread_mutex_t usb_lock = PTHREAD_MUTEX_INITIALIZER; // the handle's lifetime and writes
static libusb_context *usb_ctx = NULL;
static libusb_device_handle *handle = NULL;
static int iface = -1;
static unsigned char ep_in = 0, ep_out = 0;
static int ep_in_size = RO_FRAME_LEN;
static uint8_t target_bus = 0, target_address = 0;
static atomic_bool link_up = false;
static atomic_bool stop_requested = false;
static atomic_bool reading = false;   // block_on_device is in its read loop and owns the closing
static atomic_bool is_sbs = false;
static atomic_bool answer_seen = false; // the glasses answered the device-info request since this connection opened
static _Atomic int64_t info_due_ms = 0; // a device-info request is due at this time (0 = none)

static bool send_locked(uint8_t command, uint8_t value) {
    if (!handle) return false;
    uint8_t frame[RO_FRAME_LEN];
    ro_build_command(command, value, frame);
    int done = 0;
    if (ep_out) {
        const int rc = libusb_interrupt_transfer(handle, ep_out, frame, RO_FRAME_LEN, &done, 500);
        if (rc == 0 && done >= RO_FRAME_LEN) return true;
    }
    // no interrupt OUT endpoint, or it refused: a HID SET_REPORT (output report 0) on the interface
    const int rc = libusb_control_transfer(handle, 0x21, 0x09, 0x0200, (uint16_t)(iface >= 0 ? iface : 0), frame,
                                           RO_FRAME_LEN, 500);
    return rc == RO_FRAME_LEN;
}

static bool send_command(uint8_t command, uint8_t value) {
    pthread_mutex_lock(&usb_lock);
    const bool ok = send_locked(command, value);
    pthread_mutex_unlock(&usb_lock);
    return ok;
}

// the first interface (in configuration order) with an interrupt IN endpoint, and its interrupt OUT endpoint if any
static bool find_interface(libusb_device *dev) {
    struct libusb_config_descriptor *cfg = NULL;
    if (libusb_get_active_config_descriptor(dev, &cfg) != 0 || !cfg) return false;
    bool found = false;
    for (uint8_t i = 0; i < cfg->bNumInterfaces && !found; i++) {
        const struct libusb_interface *itf = &cfg->interface[i];
        for (int a = 0; a < itf->num_altsetting && !found; a++) {
            const struct libusb_interface_descriptor *d = &itf->altsetting[a];
            unsigned char in = 0, out = 0;
            int in_size = RO_FRAME_LEN;
            for (uint8_t e = 0; e < d->bNumEndpoints; e++) {
                const struct libusb_endpoint_descriptor *ep = &d->endpoint[e];
                if ((ep->bmAttributes & 0x3) != LIBUSB_TRANSFER_TYPE_INTERRUPT) continue;
                if (ep->bEndpointAddress & LIBUSB_ENDPOINT_IN) {
                    in = ep->bEndpointAddress;
                    in_size = ep->wMaxPacketSize;
                } else {
                    out = ep->bEndpointAddress;
                }
            }
            if (in) {
                iface = d->bInterfaceNumber;
                ep_in = in;
                ep_out = out;
                ep_in_size = in_size > RO_FRAME_LEN ? in_size : RO_FRAME_LEN;
                found = true;
            }
        }
    }
    libusb_free_config_descriptor(cfg);
    return found;
}

static void close_locked(bool sensors_off) {
    if (handle) {
        if (sensors_off) (void)send_locked(RO_CMD_SENSORS_OFF, 0);
        if (iface >= 0) libusb_release_interface(handle, iface);
        libusb_close(handle);
        handle = NULL;
    }
    if (usb_ctx) {
        libusb_exit(usb_ctx);
        usb_ctx = NULL;
    }
    iface = -1;
    ep_in = ep_out = 0;
    link_up = false;
}

static bool open_locked(void) {
    if (libusb_init(&usb_ctx) != 0) {
        usb_ctx = NULL;
        return false;
    }
    libusb_device **list = NULL;
    const ssize_t n = libusb_get_device_list(usb_ctx, &list);
    libusb_device *target = NULL, *any = NULL;
    for (ssize_t i = 0; i < n; i++) {
        struct libusb_device_descriptor desc;
        if (libusb_get_device_descriptor(list[i], &desc) != 0) continue;
        if (desc.idVendor != RO_USB_VENDOR || desc.idProduct != RO_USB_PRODUCT) continue;
        if (!any) any = list[i];
        if (libusb_get_bus_number(list[i]) == target_bus && libusb_get_device_address(list[i]) == target_address)
            target = list[i];
    }
    if (!target) target = any; // the address can change between the hotplug's sight and here
    bool ok = false;
    bool reenumerated = false;
    if (target && libusb_open(target, &handle) == 0 && handle) {
        if (reset_due) { // the recovery's second step
            reset_due = false;
            plh_log_info("rayneo_oss: resetting the glasses' USB connection (failed connection %d)\n", failures);
            const int rc = libusb_reset_device(handle);
            if (rc == LIBUSB_ERROR_NOT_FOUND) {
                // the glasses came back as a new USB device: this handle is dead, the next connection opens them anew
                plh_log_info("rayneo_oss: the glasses re-enumerated after the reset; connecting again\n");
                reenumerated = true;
            } else if (rc != 0) {
                plh_log_error("rayneo_oss: the USB reset failed (%s); connecting anyway\n", libusb_error_name(rc));
            }
        }
        if (reenumerated) {
            // nothing more on this handle
        } else if (find_interface(target)) {
            libusb_set_auto_detach_kernel_driver(handle, 1);
            if (libusb_claim_interface(handle, iface) == 0) {
                ok = true;
            } else {
                plh_log_error("rayneo_oss: could not claim USB interface %d of the glasses\n", iface);
            }
        } else {
            plh_log_error("rayneo_oss: the glasses show no interface with an interrupt IN endpoint\n");
        }
    } else if (target) {
        plh_log_error("rayneo_oss: could not open the glasses over USB (permissions?)\n");
    }
    libusb_free_device_list(list, 1);
    if (!ok) close_locked(false);
    return ok;
}

// --- samples

static ro_clock clock_state;
static _Atomic int64_t last_sample_ms = 0;
static int64_t first_sample_ms = 0;
static unsigned long samples = 0;
static bool healthy = false; // this connection's samples have spanned HEALTHY_MS

static void handle_sample(const ro_sample *s) {
    last_sample_ms = mono_ms();
    if (samples++ == 0) first_sample_ms = last_sample_ms;
    if (!healthy && last_sample_ms - first_sample_ms >= HEALTHY_MS) {
        healthy = true;
        if (failures > 0 || plh_recovering())
            plh_log_info("rayneo_oss: samples back after %s\n", recovery_step ? recovery_step : "a new connection");
        recovery_clear();
    }
    if (plh_tracker_off()) return; // switched off: the samples are dropped on purpose
    const uint64_t ts = ro_clock_ns(&clock_state, s->tick);
    // axes, units, the level horizon's gravity, the IMU logs and our filter: include/devices/rayneo_oss_pose.h
    const pl_pose out = {
        .orientation = ro_sample_to_pose(s, ts),
        .has_orientation = true,
        .timestamp_ms = (uint32_t)(ts / 1000000ull),
    };
    plh_pose_out(out);
}

static void handle_frame(const uint8_t *buf, int len) {
    ro_frame f;
    switch (ro_parse(buf, (size_t)len, &f)) {
    case RO_FRAME_SAMPLE:
        handle_sample(&f.sample);
        break;
    case RO_FRAME_INFO: {
        if (!answer_seen) { // once a connection: which glasses this log is about
            char date[sizeof f.info.date];
            memcpy(date, f.info.date, sizeof date);
            date[sizeof date - 1] = '\0';
            for (char *c = date; *c; c++)
                if (*c < ' ' || *c > '~') *c = '?';
            for (size_t n = strlen(date); n > 0 && date[n - 1] == ' ';) date[--n] = '\0';
            plh_log_info("rayneo_oss: these glasses are board 0x%02x, their firmware is of \"%s\"\n", f.info.board_id, date);
            pfg_note_glasses(f.info.board_id, date);
        }
        const bool sbs = f.info.side_by_side == 1;
        if (sbs != is_sbs) plh_log_info("rayneo_oss: side by side %s (%d fps)\n", sbs ? "on" : "off", f.info.fps);
        is_sbs = sbs;
        answer_seen = true; // after is_sbs: a reader that sees the mark reads this answer's state
        break;
    }
    case RO_FRAME_NOTICE:
        if (plh_debug_device()) plh_log_debug("rayneo_oss: notice 0x%02x\n", f.notice);
        break;
    default:
        break;
    }
}

// --- the driver interface

bool rayneo_oss_wants(uint16_t vendor_id, uint16_t product_id) {
    if (vendor_id != RO_USB_VENDOR || product_id != RO_USB_PRODUCT) return false;
    return true;
}

void rayneo_oss_set_target(uint8_t usb_bus, uint8_t usb_address) {
    target_bus = usb_bus;
    target_address = usb_address;
}

// --- the watchdog for a USB call that never returns

static int64_t stall_fired_beat = -1; // one restart request per stall

bool rayneo_oss_stall_check(void) {
    if (!in_call || plh_tracker_off()) return false;
    const int64_t beat = beat_ms;
    if (beat == stall_fired_beat || mono_ms() - beat < STALL_MS) return false;
    stall_fired_beat = beat;
    plh_log_info("rayneo_oss: a USB call has not returned for %d s: restarting the head tracker\n", STALL_MS / 1000);
    set_recovering(true);
    plh_reexec("a USB call did not return");
    return true;
}

#ifndef RO_HOST_RUNS_STALL_CHECK
static void *stall_watchdog(void *arg) {
    (void)arg;
    for (;;) {
        sleep(1);
        (void)rayneo_oss_stall_check();
    }
    return NULL;
}
#endif

static pthread_once_t watchdog_once = PTHREAD_ONCE_INIT;
static void watchdog_start(void) {
#ifndef RO_HOST_RUNS_STALL_CHECK
    pthread_t t;
    if (pthread_create(&t, NULL, stall_watchdog, NULL) == 0) pthread_detach(t);
#endif
}

// --- the driver interface, continued

bool rayneo_oss_device_connect(void) {
    pthread_once(&watchdog_once, watchdog_start);
    beat_ms = mono_ms();
    in_call = 1;
    if (plh_restarted() && !restart_noted) { // this process was restarted in place: recovering until healthy
        restart_noted = true;
        recovery_step = "a restart";
        set_recovering(true);
    }
    pthread_mutex_lock(&usb_lock);
    if (!link_up) {
        stop_requested = false;
        if (open_locked()) {
            memset(&clock_state, 0, sizeof clock_state);
            last_sample_ms = 0;
            first_sample_ms = 0;
            samples = 0;
            healthy = false;
            pfg_reset();
            answer_seen = false; // before the request below: only this connection's answer counts
            pfg_note_glasses(-1, NULL);
            link_up = true;
            (void)send_locked(RO_CMD_SENSORS_ON, 0);
            (void)send_locked(RO_CMD_DEVICE_INFO, 0);
            plh_log_info("rayneo_oss: connected (USB interface %d, IN 0x%02x, OUT 0x%02x)\n", iface, ep_in, ep_out);
        } else {
            plh_log_info("rayneo_oss: failed to connect to the glasses\n");
            // tracking is lost while the glasses are there; but neither a reset nor a restart opens glasses that
            // another program holds, so a failed open is not counted
            if (plh_device_present() && !plh_tracker_off()) set_recovering(true);
        }
    }
    const bool ok = link_up;
    pthread_mutex_unlock(&usb_lock);
    in_call = 0;
    return ok;
}

void rayneo_oss_block_on_device(void) {
    void *device = plh_device_take();
    beat_ms = mono_ms();
    in_call = 1;
    pthread_mutex_lock(&usb_lock);
    const bool go = link_up && device != NULL;
    if (go) reading = true;
    pthread_mutex_unlock(&usb_lock);

    bool gone = false;
    const char *why = "asked to";
    if (go) {
        uint8_t buf[1024];
        const int want = ep_in_size <= (int)sizeof buf ? ep_in_size : (int)sizeof buf;
        const int64_t started = mono_ms();
        int64_t next_info = started + INFO_EVERY_MS;
        bool resent = false;
        while (!stop_requested) {
            beat_ms = mono_ms();
            int got = 0;
            const int rc = libusb_interrupt_transfer(handle, ep_in, buf, want, &got, 200);
            if (rc == 0) {
                if (got >= RO_FRAME_LEN) handle_frame(buf, got);
            } else if (rc != LIBUSB_ERROR_TIMEOUT && rc != LIBUSB_ERROR_INTERRUPTED) {
                why = libusb_error_name(rc);
                gone = rc == LIBUSB_ERROR_NO_DEVICE || rc == LIBUSB_ERROR_IO || rc == LIBUSB_ERROR_PIPE;
                break;
            }
            const int64_t now = mono_ms();
            if (samples == 0) {
                if (!resent && now - started >= FIRST_SAMPLE_RESEND_MS) {
                    plh_log_info("rayneo_oss: no sample yet; asking for the sensors again\n");
                    (void)send_command(RO_CMD_SENSORS_ON, 0);
                    resent = true;
                }
                if (now - started >= FIRST_SAMPLE_GIVE_UP_MS) {
                    why = "no samples after the sensors were switched on";
                    break;
                }
            } else if (now - last_sample_ms >= SILENT_MS && !plh_tracker_off()) {
                why = "the samples stopped";
                break;
            }
            int64_t due = info_due_ms;
            if ((due && now >= due) || now >= next_info) {
                // cleared only if no other thread asked again since the read above: that request stays due
                (void)atomic_compare_exchange_strong(&info_due_ms, &due, 0);
                next_info = now + INFO_EVERY_MS;
                (void)send_command(RO_CMD_DEVICE_INFO, 0);
            }
        }
        plh_log_info("rayneo_oss: connection ended (%s) after %lu samples\n", why, samples);
    }
    const bool asked = stop_requested;

    pthread_mutex_lock(&usb_lock);
    reading = false;
    if (link_up) close_locked(!gone && plh_device_present());
    pthread_mutex_unlock(&usb_lock);
    pfg_reset();

    // the recovery's count (see the top of this file)
    if (go) {
        if (!plh_device_present()) {
            recovery_clear(); // unplugged: nothing to recover from
        } else if (asked || plh_tracker_off()) {
            // asked to stop, or switched off: not a failure
        } else if (healthy) {
            char what[96];
            snprintf(what, sizeof what, "samples stopped after %.1f s of tracking: %s",
                     (double)(last_sample_ms - first_sample_ms) / 1000.0, why);
            failures = 0; // a drop after tracking starts the count over
            connection_failed(what);
        } else {
            connection_failed(why);
        }
    }
    in_call = 0;
    plh_device_give(device);
}

bool rayneo_oss_device_is_sbs_mode(void) { return is_sbs; }

bool rayneo_oss_device_mode_answer_seen(void) { return answer_seen; }

bool rayneo_oss_device_set_sbs_mode(bool enabled) {
    // the state is taken from the glasses' own answer to a device-info request, not assumed
    const bool ok = send_command(enabled ? RO_CMD_DISPLAY_3D : RO_CMD_DISPLAY_2D, 0);
    if (ok) info_due_ms = mono_ms() + INFO_AFTER_SWITCH_MS;
    return ok;
}

bool rayneo_oss_is_connected(void) { return link_up; }

void rayneo_oss_disconnect(bool soft) {
    stop_requested = true;
    pthread_mutex_lock(&usb_lock);
    // the read loop closes its own connection when it stops; without one, close here
    if (!reading && link_up) close_locked(soft && plh_device_present());
    pthread_mutex_unlock(&usb_lock);
}

