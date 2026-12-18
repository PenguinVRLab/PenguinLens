// Copyright 2026, Patrick Carey
// SPDX-License-Identifier: BSL-1.0
/*!
 * @file
 * @brief  The head-pose record a PenguinLens tracker publishes, as this driver reads it, and its writer.
 *
 * This is the on-disk ABI of `/dev/shm/penguin_pose_v1`: a 128-byte seqlocked record. A test of the PenguinLens
 * repository pins it: it fails on any difference in size, offset, magic, version, flag or constant.
 *
 * Layout (little-endian, natural alignment, 128 bytes, no padding):
 *
 *   off size field
 *     0   4  magic                 0x534F5050 ("PPOS" in file order)
 *     4   2  version               1
 *     6   2  record_size           128 as the writer compiled it
 *     8   4  sequence              seqlock: odd while the writer is mid-update
 *    12   4  flags                 PG_FLAG_*
 *    16   8  host_monotonic_ns     CLOCK_MONOTONIC when the sample was published
 *    24   8  publish_count         samples since the writer started
 *    32  16  orientation[4]        unit quaternion x,y,z,w in the NWU frame
 *    48  12  position_m[3]         metres, NWU; zero unless PG_FLAG_HAS_POSITION
 *    60   4  device_timestamp_ms   the device's own sample clock (debug only)
 *    64   4  recenter_count        +1 per recenter
 *    68   4  writer_pid            the writer's process id
 *    72   2  usb_vid
 *    74   2  usb_pid
 *    76   2  display_w             per-eye panel width in px (1920 on RayNeo)
 *    78   2  display_h             per-eye panel height in px (1080 on RayNeo)
 *    80   4  display_fov_diag_deg  one eye's diagonal FOV in degrees (46 on the RayNeo Air 3s)
 *    84   4  imu_rate_hz
 *    88  32  device_name           NUL-terminated
 *   120   8  reserved              writer id (0 = a writer that does not set one), a uint64_t
 *
 * Frame: NWU is +X forward, +Y left, +Z up, right-handed; the quaternion rotates head-frame vectors
 * into the reference frame captured at calibration or the last recenter, so "straight ahead" is the
 * identity. OpenXR is +X right, +Y up, +Z back. Both are right-handed, so a quaternion converts by
 * permuting its vector part like a vector: (x, y, z)_xr = (-y, z, -x)_nwu, w unchanged.
 *
 * The writer (pg_record_map_writer, pg_record_init, pg_record_publish): one writer at a time: the seqlock guards
 * readers against a writer, not two writers against each other.
 *
 * The writer id (offset 120, the field named `reserved`): a random non-zero 64-bit number a writer picks once per
 * process (pg_record_new_writer_id) and writes with every publish (pg_record_values.writer_id), read back with
 * pg_record_writer_id(). A writer that wants to know whether a fresh record is its own or another writer's compares
 * ids, not pids: processes in separate PID namespaces (each sandboxed app is pid 2 in its own) share pids. A record
 * whose id is 0 comes from a writer that does not set one; only its pid tells it apart.
 *
 * @ingroup drv_penguin_glasses
 */

#pragma once

#include <stddef.h>
#include <stdint.h>
#include <stdio.h>
#include <string.h>
#include <stdbool.h>
#include <fcntl.h>
#include <sys/mman.h>
#include <sys/random.h>
#include <sys/types.h>
#include <time.h>
#include <unistd.h>

#ifdef __cplusplus
extern "C" {
#endif

#define PG_RECORD_PATH "/dev/shm/penguin_pose_v1"
#define PG_CONTROL_PATH "/dev/shm/penguinlens_control"

#define PG_RECORD_MAGIC 0x534F5050u
#define PG_RECORD_VERSION 1u
#define PG_RECORD_SIZE 128u

#define PG_FLAG_CONNECTED (1u << 0)
#define PG_FLAG_CALIBRATED (1u << 1)
#define PG_FLAG_DISABLED (1u << 2)
#define PG_FLAG_SBS_SUPPORTED (1u << 3)
#define PG_FLAG_SBS_ENABLED (1u << 4)
#define PG_FLAG_HAS_POSITION (1u << 5)
/* the orientation comes from PenguinLens's own filter; informational */
#define PG_FLAG_FUSION_OWN (1u << 6)
/* the writer's USB-drop recovery is running (no samples while the glasses are on the bus); informational */
#define PG_FLAG_RECOVERING (1u << 7)

#define PG_DEVICE_NAME_LEN 32

struct pg_record
{
	uint32_t magic;
	uint16_t version;
	uint16_t record_size;
	uint32_t sequence;
	uint32_t flags;
	uint64_t host_monotonic_ns;
	uint64_t publish_count;
	float orientation[4];
	float position_m[3];
	uint32_t device_timestamp_ms;
	uint32_t recenter_count;
	uint32_t writer_pid;
	uint16_t usb_vid;
	uint16_t usb_pid;
	uint16_t display_w;
	uint16_t display_h;
	float display_fov_diag_deg;
	float imu_rate_hz;
	char device_name[PG_DEVICE_NAME_LEN];
	uint8_t reserved[8];
};

_Static_assert(sizeof(struct pg_record) == PG_RECORD_SIZE, "pg_record must be 128 bytes");
_Static_assert(offsetof(struct pg_record, sequence) == 8, "sequence offset");
_Static_assert(offsetof(struct pg_record, host_monotonic_ns) == 16, "host_monotonic_ns offset");
_Static_assert(offsetof(struct pg_record, orientation) == 32, "orientation offset");
_Static_assert(offsetof(struct pg_record, position_m) == 48, "position_m offset");
_Static_assert(offsetof(struct pg_record, device_timestamp_ms) == 60, "device_timestamp_ms offset");
_Static_assert(offsetof(struct pg_record, usb_vid) == 72, "usb_vid offset");
_Static_assert(offsetof(struct pg_record, display_w) == 76, "display_w offset");
_Static_assert(offsetof(struct pg_record, display_fov_diag_deg) == 80, "display_fov_diag_deg offset");
_Static_assert(offsetof(struct pg_record, device_name) == 88, "device_name offset");
_Static_assert(offsetof(struct pg_record, reserved) == 120, "reserved offset");
_Static_assert(sizeof(((struct pg_record *)0)->reserved) == sizeof(uint64_t), "the writer id fills reserved");

enum pg_read_result
{
	PG_READ_OK = 0,
	PG_READ_SHORT = 1,   //!< mapping smaller than the header or than record_size
	PG_READ_MAGIC = 2,   //!< not a pose record
	PG_READ_VERSION = 3, //!< the writer speaks another version
	PG_READ_SIZE = 4,    //!< the writer's record_size is not ours
	PG_READ_BUSY = 5,    //!< the seqlock never settled
};

static inline const char *
pg_read_result_str(enum pg_read_result r)
{
	switch (r) {
	case PG_READ_OK: return "ok";
	case PG_READ_SHORT: return "short mapping";
	case PG_READ_MAGIC: return "bad magic";
	case PG_READ_VERSION: return "version mismatch";
	case PG_READ_SIZE: return "record_size mismatch";
	case PG_READ_BUSY: return "writer busy";
	default: return "?";
	}
}

/*!
 * Validate the header of a mapped record and take a torn-free copy into @p out.
 *
 * The header check comes first so a wrong or truncated file is refused before any field is
 * believed; the seqlock copy retries while the writer is mid-update.
 */
static inline enum pg_read_result
pg_record_read(const void *mapping, size_t mapping_size, struct pg_record *out)
{
	const struct pg_record *rec = (const struct pg_record *)mapping;
	if (mapping == NULL || mapping_size < 8) {
		return PG_READ_SHORT;
	}
	if (__atomic_load_n(&rec->magic, __ATOMIC_ACQUIRE) != PG_RECORD_MAGIC) {
		return PG_READ_MAGIC;
	}
	if (rec->version != PG_RECORD_VERSION) {
		return PG_READ_VERSION;
	}
	if (rec->record_size != sizeof(struct pg_record)) {
		return PG_READ_SIZE;
	}
	if (mapping_size < sizeof(struct pg_record)) {
		return PG_READ_SHORT;
	}
	for (int attempt = 0; attempt < 1000; attempt++) {
		uint32_t s1 = __atomic_load_n(&rec->sequence, __ATOMIC_ACQUIRE);
		if (s1 & 1u) {
			continue;
		}
		memcpy(out, (const void *)rec, sizeof(*out));
		__atomic_thread_fence(__ATOMIC_ACQUIRE);
		uint32_t s2 = __atomic_load_n(&rec->sequence, __ATOMIC_RELAXED);
		if (s1 == s2) {
			return PG_READ_OK;
		}
	}
	return PG_READ_BUSY;
}

/*!
 * The writer id of a record (a copy pg_record_read took, or a mapping this process writes): 0 when its writer sets
 * none.
 */
static inline uint64_t
pg_record_writer_id(const struct pg_record *r)
{
	uint64_t id;
	memcpy(&id, r->reserved, sizeof id);
	return id;
}

/*!
 * A new writer id: 64 random bits, never 0 (0 marks a writer that sets none). From getrandom(), else /dev/urandom,
 * else the clock and the pid mixed (weak, but still non-zero and different from run to run).
 */
static inline uint64_t
pg_record_new_writer_id(void)
{
	uint64_t id = 0;
	for (int attempt = 0; attempt < 4 && id == 0; attempt++) {
		if (getrandom(&id, sizeof id, GRND_NONBLOCK) == (ssize_t)sizeof id) {
			continue;
		}
		id = 0;
		const int fd = open("/dev/urandom", O_RDONLY | O_CLOEXEC);
		if (fd >= 0) {
			if (read(fd, &id, sizeof id) != (ssize_t)sizeof id) {
				id = 0;
			}
			close(fd);
		}
	}
	if (id == 0) {
		struct timespec ts;
		clock_gettime(CLOCK_REALTIME, &ts);
		uint64_t z = ((uint64_t)ts.tv_sec * 1000000000ull + (uint64_t)ts.tv_nsec) ^ ((uint64_t)getpid() << 40);
		z += 0x9E3779B97F4A7C15ull; // splitmix64's finaliser
		z = (z ^ (z >> 30)) * 0xBF58476D1CE4E5B9ull;
		z = (z ^ (z >> 27)) * 0x94D049BB133111EBull;
		id = z ^ (z >> 31);
		if (id == 0) {
			id = 1;
		}
	}
	return id;
}

/*!
 * NWU (+X fwd, +Y left, +Z up) -> OpenXR (+X right, +Y up, +Z back), quaternion x,y,z,w.
 */
static inline void
pg_quat_nwu_to_openxr(const float nwu[4], float xr[4])
{
	xr[0] = -nwu[1];
	xr[1] = nwu[2];
	xr[2] = -nwu[0];
	xr[3] = nwu[3];
}

/*!
 * Ask the tracker for something through its control file: whole `key=value` lines, written with
 * open/write/close (the tracker reacts to the close-write event; a rename would not wake it).
 * Returns true when the whole text was written.
 */
bool
pg_control_write(const char *path, const char *text);

/*!
 * Open (creating it if need be, mode 0644) and map the record at @p path for writing, sized to one
 * record. Returns the mapping and its descriptor in @p out_fd, or NULL with errno set. The file's
 * bytes are not touched: pg_record_init() writes the header.
 */
static inline struct pg_record *
pg_record_map_writer(const char *path, int *out_fd)
{
	int fd = open(path, O_RDWR | O_CREAT | O_CLOEXEC, 0644);
	if (fd < 0) {
		return NULL;
	}
	if (ftruncate(fd, (off_t)sizeof(struct pg_record)) != 0) {
		close(fd);
		return NULL;
	}
	void *m = mmap(NULL, sizeof(struct pg_record), PROT_READ | PROT_WRITE, MAP_SHARED, fd, 0);
	if (m == MAP_FAILED) {
		close(fd);
		return NULL;
	}
	*out_fd = fd;
	return (struct pg_record *)m;
}

/*!
 * Write the header of a RayNeo record: this process's pid, the glasses' USB ids (1bbb:af50), a
 * 1920x1080 panel per eye, @p fov_diag_deg, 500 samples a second, @p name, the identity orientation.
 * Header fields first, the magic and an even sequence last, so a reader never sees a valid magic
 * with a torn body.
 */
static inline void
pg_record_init(struct pg_record *r, const char *name, float fov_diag_deg)
{
	__atomic_store_n(&r->sequence, 1u, __ATOMIC_RELEASE);
	r->version = PG_RECORD_VERSION;
	r->record_size = (uint16_t)sizeof(struct pg_record);
	r->writer_pid = (uint32_t)getpid();
	r->usb_vid = 0x1bbb;
	r->usb_pid = 0xaf50;
	r->display_w = 1920;
	r->display_h = 1080;
	r->display_fov_diag_deg = fov_diag_deg;
	r->imu_rate_hz = 500.0f;
	memset(r->device_name, 0, sizeof(r->device_name));
	snprintf(r->device_name, sizeof(r->device_name), "%s", name);
	memset(r->reserved, 0, sizeof(r->reserved));
	r->orientation[0] = r->orientation[1] = r->orientation[2] = 0.0f;
	r->orientation[3] = 1.0f;
	__atomic_store_n(&r->magic, PG_RECORD_MAGIC, __ATOMIC_RELEASE);
	__atomic_store_n(&r->sequence, 2u, __ATOMIC_RELEASE);
}

//! What one publish changes; the header fields stay as pg_record_init() wrote them.
struct pg_record_values
{
	uint32_t flags;
	uint64_t host_monotonic_ns;
	uint64_t publish_count;
	float orientation[4]; //!< x,y,z,w, NWU
	uint32_t device_timestamp_ms;
	uint32_t recenter_count;
	uint64_t writer_id; //!< this writer's id (pg_record_new_writer_id()); 0 = sets none (the record says 0)
};

/*!
 * Publish one update under the seqlock: odd while writing, even when done. The position is zero
 * (no record writer has one). The writer id is written with every update, so a record always carries the id of
 * the writer that published it last. A sequence found odd (a writer died in an update, or another writer is in one
 * now) is taken as even, so one publish makes the record readable again; kept odd, it would stay unreadable. Updates
 * of two writers that cross therefore end even, but until the last of them ends a reader can accept a record
 * mixed from both.
 */
static inline void
pg_record_publish(struct pg_record *r, const struct pg_record_values *v)
{
	uint32_t s = __atomic_load_n(&r->sequence, __ATOMIC_RELAXED) & ~1u;
	__atomic_store_n(&r->sequence, s + 1, __ATOMIC_RELEASE); /* odd: writing */
	__atomic_thread_fence(__ATOMIC_RELEASE);
	r->flags = v->flags;
	r->host_monotonic_ns = v->host_monotonic_ns;
	r->publish_count = v->publish_count;
	memcpy(r->orientation, v->orientation, sizeof(r->orientation));
	r->position_m[0] = r->position_m[1] = r->position_m[2] = 0.0f;
	r->device_timestamp_ms = v->device_timestamp_ms;
	r->recenter_count = v->recenter_count;
	memcpy(r->reserved, &v->writer_id, sizeof v->writer_id);
	__atomic_thread_fence(__ATOMIC_RELEASE);
	__atomic_store_n(&r->sequence, s + 2, __ATOMIC_RELEASE); /* even: done */
}

#ifdef __cplusplus
}
#endif
