/* SPDX-License-Identifier: GPL-2.0-only */
/* Actual V12.5.1.0.QEBCNXM firmware layouts. See tools/fw_layout.py:
 * _ImageDescriptor, _BpsConfigIo, _IpeConfigIo. The generic downstream
 * hfi_cmd_ipe_config lacks the UBWC tail and the per-session fields.
 */
#ifndef SIRIUS_IMAGES_H
#define SIRIUS_IMAGES_H
#include "protocol.h"
/* Tested geometries, no arbitrary crop/stride from the caller. */
struct bps_format {
	u32 width, height, raw_stride, raw_bytes, y_bytes, p010_bytes;
};

static inline int select_format(struct bps_format *fmt, u32 w, u32 h, u32 n)
{
	if (!n || !((w == 640 && h == 480 && n <= 8) ||
		    (w == 2016 && h == 1512 && n <= 4) ||
		    (w == 4032 && h == 3024 && n == 1)))
		return -EINVAL;
	fmt->width = w;
	fmt->height = h;
	fmt->raw_stride = (w * 5 / 4 + 63) & ~63U;
	fmt->raw_bytes = fmt->raw_stride * h;
	fmt->y_bytes = w * h * 2;
	fmt->p010_bytes = fmt->y_bytes * 3 / 2;
	return 0;
}

/* CAMSS RDI rounds lines to 16 bytes, the original test to 64.
 * Reject any other pitch before calculating lengths for the SMMU.
 */
static inline int select_dma_format(struct bps_format *fmt, u32 w, u32 h, u32 n,
				    u32 stride)
{
	if (select_format(fmt, w, h, n))
		return -EINVAL;
	if (stride != fmt->raw_stride && stride != ((w * 5 / 4 + 15) & ~15U))
		return -EINVAL;
	fmt->raw_stride = stride;
	fmt->raw_bytes = stride * h;
	return 0;
}

#define CONFIG_IOVA  (SHARED_BASE + 0xa00000)
struct sdm_image {
	struct image_info info;
	u32 ubwc_version, lossy, bw_limit, threshold0, threshold1, alpha;
	struct buffer_layout plane[2], meta[2];
};
struct sdm_bps_config {
	struct sdm_image image[9];
	u32 secure;
	u32 cookie[2];
};
struct sdm_ipe_config {
	struct sdm_image image[14];
	u32 margins[2], secure, max_ica_q16, max_batch, mux;
	u32 cookie[2];
};
static_assert(sizeof(struct sdm_image) == 84, "Titan image descriptor");
static_assert(sizeof(struct sdm_bps_config) == 768, "BPS ConfigIO");
static_assert(sizeof(struct sdm_ipe_config) == 1208, "IPE ConfigIO");

static inline void set_image(const struct bps_format *size, struct sdm_image *img,
			     u32 fmt, u32 stride)
{
	img->info.format = fmt;
	img->info.img_width = size->width;
	img->info.img_height = size->height;
	img->plane[0].buf_stride = stride;
	img->plane[0].buf_height = size->height;
	if (fmt == IMAGE_FORMAT_MIPI_10) {
		img->info.bayer_order = FIRST_PIXEL_B;
	} else {
		img->plane[1].buf_stride = stride;
		img->plane[1].buf_height = size->height / 2;
	}
}

static inline void setup_config(void *buffer, u32 type, const struct bps_format *size)
{
	if (type == HFI_IPEBPS_HANDLE_TYPE_BPS) {
		struct sdm_bps_config *cfg = buffer;

		memset(cfg, 0, sizeof(*cfg));
		set_image(size, &cfg->image[BPS_INPUT_IMAGE], IMAGE_FORMAT_MIPI_10, size->raw_stride);
		set_image(size, &cfg->image[BPS_OUTPUT_IMAGE_FULL], IMAGE_FORMAT_LINEAR_P010,
			  2 * size->width);
		cfg->cookie[0] = type;
	} else {
		struct sdm_ipe_config *cfg = buffer;

		memset(cfg, 0, sizeof(*cfg));
		set_image(size, &cfg->image[IPE_INPUT_IMAGE_FULL], IMAGE_FORMAT_LINEAR_P010,
			  2 * size->width);
		set_image(size, &cfg->image[IPE_OUTPUT_IMAGE_DISPLAY], IMAGE_FORMAT_LINEAR_NV12,
			  size->width);
		cfg->max_ica_q16 = 1 << 16;
		cfg->max_batch = 1;
		cfg->cookie[0] = type;
	}
}
#endif
