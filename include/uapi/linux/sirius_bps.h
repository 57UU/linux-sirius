/* SPDX-License-Identifier: GPL-2.0 WITH Linux-syscall-note */
#ifndef SIRIUS_BPS_UAPI_H
#define SIRIUS_BPS_UAPI_H
#include <linux/ioctl.h>
#include <linux/types.h>

/* Synchronous. Both pointers are CPU virtual addresses in this process.
 * Both ioctls take MIPI RAW10. Bayer order is fixed by the supported size:
 * BGGR for 640x480, 2016x1512 and 4032x3024, GRBG for the Samsung modes
 * 2592x1944, 2592x1940 and 5184x3880 (one frame per request).
 * Pointer input uses consecutive frames, stride ceil(width*5/4,64).
 * Output: consecutive full-range P010 frames, stride width*2, UV after Y.
 * No register lists, firmware addresses or user-supplied IOVAs.
 */
struct sirius_bps_batch {
	__u32 width;
	__u32 height;
	__u32 count;
	__u32 reserved;
	__aligned_u64 raw;
	__aligned_u64 p010;
};
#define SIRIUS_BPS_PROCESS _IOW('S', 1, struct sirius_bps_batch)
/* Each slot has its own RAW and P010 DMA-BUF. One plane per fd, with
 * contiguous Y and UV in the P010 buffer. No offsets. The caller owns
 * these buffers exclusively until ioctl returns, including on errors.
 */
#define SIRIUS_BPS_MAX_FDS 4
struct sirius_bps_dmabuf {
	__u32 width;
	__u32 height;
	__u32 raw_stride;
	__u32 count;
	__s32 raw_fd[SIRIUS_BPS_MAX_FDS];
	__s32 p010_fd[SIRIUS_BPS_MAX_FDS];
};
#define SIRIUS_BPS_DMABUF _IOW('S', 2, struct sirius_bps_dmabuf)

/*
 * Sensor colour correction in linear RGB, before chroma subsampling.
 * Row-major signed Q10 coefficients, magnitude <= 3. Each row must
 * sum to unity (within 1/64). Applies only to this synchronous batch.
 */
struct sirius_bps_color {
	struct sirius_bps_dmabuf buffers;
	__s32 rgb_q10[9];
};
#define SIRIUS_BPS_COLOR _IOW('S', 3, struct sirius_bps_color)
/* Like COLOR, one camera-sized frame per call. Keep one BPS session
 * and its system-heap buffer pair until close or inactivity. Keep the
 * format and DMA-BUF objects fixed; the matrix may change each frame.
 * Every call is synchronous. Use COLOR if this ioctl is unavailable.
 */
#define SIRIUS_BPS_STREAM_COLOR _IOW('S', 4, struct sirius_bps_color)
#endif
