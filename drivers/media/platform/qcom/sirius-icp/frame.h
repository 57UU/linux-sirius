/* SPDX-License-Identifier: GPL-2.0-only */
#ifndef SIRIUS_BPS_FRAME_H
#define SIRIUS_BPS_FRAME_H
#include "images.h"

/* Single pass with overlapping stripes. Firmware offsets in the striping
 * descriptor are relative to the pass.
 */
#define FRAME_OFF   0x1000
#define STRIPE_OFF  0x3000
#define IQ_OFF      0x5000
#define PROGRAM_OFF 0x6000
#define CDM_BASE    (SHARED_BASE + 0x0c00000)
#define RAW_BASE    IO_BASE
#define P010_BASE   (IO_BASE + 0x2000000)
/* A private 128 MiB IOVA range per pair. Only the actual pages are mapped. */
#define SLOT_SPAN   0x08000000U
#define STRIPE_WIDTH 320U
#define FETCH_PAD 64U
#define MAX_STRIPES 15
#define REG_OFF 0x7000
struct span { uint16_t first, last; };
struct sdm_mnds_1d {
	u32 initial, step;
	uint16_t enable, input, output, offset, resolution, round_v, round_h, pad;
};
static_assert(sizeof(struct sdm_mnds_1d) == 24, "MNDS v2 axis");
struct sdm_modules {
	struct span crop[15];
	struct sdm_mnds_1d mnds[3];
};

struct bps_pass {
	struct span lines[6];
	struct sdm_modules mod;
	u32 stats[4];
	uint16_t num_stripes, pad;
	u32 stripes_offset;
};

struct bps_stripe {
	struct span pixels[6];
	u8 flags[2], pad[2];
	struct sdm_modules mod;
	u8 enable[15], reserved;
	u32 unused[42];
	u32 qos;
};
struct bps_stripes {
	uint16_t used, max;
	u32 passes_used;
	struct bps_pass pass[2];
	u32 pixel_count;
	u32 recalc;
	struct bps_stripe stripe[MAX_STRIPES];
};

struct bps_frame {
	struct bps_frame_process_data data;
	u32 cookie[2];
};
struct bps_iq {
	u32 front[66];
	u32 demosaic[6];
	u32 stats_and_luts[35];
	u32 cst;
	u32 filters[27];
	u32 full_clamp[6];
	u32 rest[30];
};

static_assert(sizeof(struct bps_frame) == 192, "BPS frame");
static_assert(sizeof(struct bps_iq) == 684, "BPS IQ");
static_assert(sizeof(struct bps_pass) == 180, "BPS pass");
static_assert(sizeof(struct bps_stripe) == 348, "BPS stripe");
static_assert(sizeof(struct bps_stripes) == 376 + 348 * MAX_STRIPES, "BPS stripes");
static_assert(STRIPE_OFF + sizeof(struct bps_stripes) <= IQ_OFF, "stripe table fits");

static inline void full_crop(struct sdm_modules *m, u32 size)
{
	/* CHROMA_DOWN_OUT_CHROMA is required for the P010 full port. */
	m->mnds[2].input = size;
	m->mnds[2].output = size / 2;
	m->mnds[2].enable = 1;
	m->mnds[2].resolution = 3;
	m->mnds[2].step = 2U << 21;
	m->crop[0].last = size - 1;
	m->crop[1].last = size - 1;
	m->crop[2].last = size - 1;
	m->crop[3].last = size - 1;
	m->crop[4].last = size / 4 - 1;
	m->crop[5].last = size / 8 - 1;
	m->crop[8].last = size - 1;
	m->crop[9].last = size - 1;
	m->crop[14].last = size - 1;
}

/* Titan 170 CDM, register ranges are fixed in the driver. */
struct bps_program {
	u32 allocator, count;
	u32 base, length_flags, type, uid, single, internal;
};

static_assert(sizeof(struct bps_program) == 32, "one CDM range");

static inline bool valid_ccm(const int *rgb)
{
	for (unsigned int i = 0; i < 9; i += 3) {
		int sum = 0;

		for (unsigned int j = i; j < i + 3; j++) {
			if (rgb[j] < -3072 || rgb[j] > 3072)
				return false;
			sum += rgb[j];
		}
		if (sum < 1008 || sum > 1040)
			return false;
	}
	return true;
}

/*
 * Fuse the sensor CCM into the full-range BT.601 conversion. Both
 * matrices use Q10. The hardware consumes signed 13-bit G,B,R fields.
 * Even the largest valid input gives |coefficient| <= 3072.
 */
static inline void program_color(void *config, const int *rgb)
{
	struct bps_program *list = (void *)((u8 *)config + PROGRAM_OFF);
	static const int yuv[3][3] = {
		{ 306, 601, 117 }, { -173, -339, 512 }, { 512, -429, -83 },
	};
	u32 reg[] = {
		0x03000004, 0x2868, 0x04000400, 0x400, 0, 0,
		0x0300000c, 0x3468,
		0, 0, 0, 1023U << 16,
		0, 0, 512U << 16, 1023U << 16,
		0, 0, 512U << 16, 1023U << 16,
	};

	for (unsigned int i = 0; i < 3; i++) {
		u32 row[3];

		for (unsigned int j = 0; j < 3; j++) {
			int val = yuv[i][j];

			if (rgb) {
				val = yuv[i][0] * rgb[j] + yuv[i][1] * rgb[3 + j] +
				      yuv[i][2] * rgb[6 + j];
				val = (val + (val < 0 ? -512 : 512)) / 1024;
			}
			row[j] = val & 8191U;
		}
		reg[8 + i * 4] = row[1] | (row[2] << 16);
		reg[9 + i * 4] = row[0];
	}

	*list = (struct bps_program) {
		.count = 1, .base = CONFIG_IOVA + REG_OFF,
		.length_flags = (sizeof(reg) - 1) << 12,
		.type = 20, .uid = 1,
	};
	memcpy((u8 *)config + REG_OFF, reg, sizeof(reg));
}

static inline void bps_setup(void *config, u32 cdm_bytes, u32 seq,
			     const struct bps_format *size, u32 slot, const int *rgb)
{
	struct bps_frame *f = (void *)((u8 *)config + FRAME_OFF);
	struct bps_stripes *str = (void *)((u8 *)config + STRIPE_OFF);
	struct bps_pass *p = &str->pass[0];
	struct bps_iq *iq = (void *)((u8 *)config + IQ_OFF);
	struct bps_frame_process_data *d = &f->data;
	u32 count = size->mode->stripes;
	u32 wide = (size->width - count * STRIPE_WIDTH) / 64;
	u32 origin = 0;

	memset(f, 0, sizeof(*f));
	memset(str, 0, sizeof(*str));
	memset(iq, 0, sizeof(*iq));
	d->buffers[BPS_INPUT_IMAGE].buf_ptr[0] = RAW_BASE + slot * SLOT_SPAN;
	d->buffers[BPS_OUTPUT_IMAGE_FULL].buf_ptr[0] = P010_BASE + slot * SLOT_SPAN;
	d->buffers[BPS_OUTPUT_IMAGE_FULL].buf_ptr[1] = P010_BASE + slot * SLOT_SPAN + size->y_bytes;
	d->max_num_cores = 1;
	d->target_time = 33333333;
	d->cdm_buffer_addr = CDM_BASE;
	d->cdm_buffer_size = cdm_bytes;
	d->iq_settings_addr = CONFIG_IOVA + IQ_OFF;
	d->strip_lib_out_addr = CONFIG_IOVA + STRIPE_OFF;
	d->cdm_prog_addr = CONFIG_IOVA + PROGRAM_OFF;
	program_color(config, rgb);
	d->request_id = seq;
	f->cookie[0] = seq;

	str->used = str->max = count;
	str->passes_used = 1;
	p->num_stripes = count;
	p->stripes_offset = (u8 *)&str->stripe - (u8 *)p;
	p->lines[0].last = p->lines[2].last = size->height - 1;
	full_crop(&p->mod, size->height);
	p->mod.crop[3].last = p->mod.crop[9].last = size->height / 2 - 1;
	/* Each fetch is a complete demosaic window. Keep the Bayer phase
	 * and discard the shared margin before chroma downsampling.
	 */
	for (u32 i = 0; i < count; ++i) {
		struct bps_stripe *s = &str->stripe[i];
		u32 width = i + 1 == count ? size->width - origin :
			    STRIPE_WIDTH + (i < wide ? 64 : 0);
		u32 left = i ? FETCH_PAD : 0;
		u32 right = i + 1 == count ? 0 : 16;
		u32 fetch = width + left + right;

		s->pixels[0] = (struct span){origin - left, origin + width + right - 1};
		s->pixels[2] = (struct span){origin, origin + width - 1};
		s->flags[0] = s->flags[1] = 1;
		origin += width;
		s->qos = fetch * size->height;
		str->pixel_count += s->qos;
		full_crop(&s->mod, width);
		s->mod.crop[14].last = fetch - 1;
		s->mod.crop[0] = s->mod.crop[1] = (struct span){left, left + width - 1};
	}
	iq->demosaic[0] = 1;
	iq->cst = 1;
	iq->full_clamp[1] = iq->full_clamp[3] = 1023;
}

/* Repeating gray steps, then blue/green/red/gray bars on the sensor mosaic.
 * The 192-pixel bars extend across the 320-pixel stripe boundaries.
 */
static inline void raw_pattern(u8 *buf, const struct bps_format *size, bool colors)
{
	for (u32 y = 0; y < size->height; ++y) {
		u8 *row = buf + y * size->raw_stride;
		u32 phase = (y & 1) ^ (size->mode->order == FIRST_PIXEL_GR);

		for (u32 x = 0; x < size->width; x += 4) {
			for (u32 k = 0; k < 4; ++k) {
				u32 site = phase + (k & 1);

				row[k] = colors ? (site == x / 192 % 4 ? 208 : 16) :
					  16 + (x / 64 % 10) * 24;
			}
			row[4] = 0;
			row += 5;
		}
	}
}

/* Check all 10-bit words including the first/last rows. At transitions
 * interpolation may mix neighboring colors, so compare the flat regions.
 */
static inline int check_pattern(const uint16_t *out, const struct bps_format *size,
				bool colors)
{
	static const uint16_t bars[][3] = {
		{152, 896, 450}, {515, 258, 190}, {294, 382, 896}, {64, 512, 512},
	};

	for (u32 y = 0; y < size->height * 3 / 2; ++y) {
		for (u32 x = 0; x < size->width; ++x) {
			u32 plane = y < size->height ? 0 : 1 + x % 2;
			u32 v = *out++, width = colors ? 192 : 64;
			u32 expect = colors ? bars[x / 192 % 4][plane] :
				     plane ? 512 : 64 + (x / 64 % 10) * 96;

			if (v & 63)
				return -EIO;
			if (x % width < 8 || x % width >= width - 8)
				continue;
			v >>= 6;
			if (v + 1 < expect || v > expect + 1)
				return -EIO;
		}
	}
	return 0;
}
#endif
