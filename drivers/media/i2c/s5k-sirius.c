// SPDX-License-Identifier: GPL-2.0-only
/*
 * Samsung S5K2T7SP and S5K5E8YX RAW10 sensors on Xiaomi Sirius.
 *
 * The sensors share the CCI control registers, but require different
 * power sequences, register widths and stream-on sequences. Timings
 * and register settings are from the Sirius MIUI V12.5.1.0 modules.
 */

#include <linux/clk.h>
#include <linux/delay.h>
#include <linux/firmware.h>
#include <linux/gpio/consumer.h>
#include <linux/i2c.h>
#include <linux/module.h>
#include <linux/pm_runtime.h>
#include <linux/regulator/consumer.h>
#include <linux/unaligned.h>

#include <media/v4l2-cci.h>
#include <media/v4l2-ctrls.h>
#include <media/v4l2-device.h>
#include <media/v4l2-fwnode.h>

#define S5K_CHIP_ID		CCI_REG16(0x0000)
#define S5K_EXPOSURE		CCI_REG16(0x0202)
#define S5K_ANALOGUE_GAIN	CCI_REG16(0x0204)
#define S5K_FRAME_LENGTH	CCI_REG16(0x0340)
#define S5K_TEST_PATTERN	CCI_REG16(0x0600)
#define S5K2T7SP_FIRMWARE	"qcom/sdm710/sirius/s5k2t7sp.bin"

struct s5k_mode {
	u32 width;
	u32 height;
	u32 line_length;
	u32 frame_length;
	u32 pixel_rate;
	const struct cci_reg_sequence *regs;
	unsigned int num_regs;
};

struct s5k_info {
	const char *name;
	u16 chip_id;
	u8 lanes;
	u8 exposure_margin;
	const struct s5k_mode *modes;
	const s64 *link_freqs;
	unsigned int num_modes;
	const char *supplies[3];
};

struct s5k {
	struct v4l2_subdev sd;
	struct media_pad pad;
	struct clk *mclk;
	struct gpio_desc *reset;
	struct regulator_bulk_data supplies[3];
	struct regmap *map;
	const struct s5k_info *info;
	const struct s5k_mode *mode;
	struct v4l2_ctrl_handler ctrls;
	struct v4l2_ctrl *link_freq;
	struct v4l2_ctrl *pixel_rate;
	struct v4l2_ctrl *hblank;
	struct v4l2_ctrl *vblank;
	struct v4l2_ctrl *exposure;
};

static inline struct s5k *to_s5k(struct v4l2_subdev *sd)
{
	return container_of(sd, struct s5k, sd);
}

static const struct cci_reg_sequence s5k5e8yx_2592x1944[] = {
	/* Global settings */
	{ CCI_REG8(0x0100), 0x00 },
	{ CCI_REG8(0x3201), 0x18 },
	{ CCI_REG8(0x3906), 0x7e },
	{ CCI_REG8(0x3c01), 0x0f },
	{ CCI_REG8(0x3c14), 0x00 },
	{ CCI_REG8(0x3235), 0x08 },
	{ CCI_REG8(0x3063), 0x2e },
	{ CCI_REG8(0x307a), 0x10 },
	{ CCI_REG8(0x307b), 0x0e },
	{ CCI_REG8(0x3079), 0x20 },
	{ CCI_REG8(0x3070), 0x05 },
	{ CCI_REG8(0x3067), 0x06 },
	{ CCI_REG8(0x3071), 0x62 },
	{ CCI_REG8(0x3203), 0x43 },
	{ CCI_REG8(0x3205), 0x43 },
	{ CCI_REG8(0x320b), 0x42 },
	{ CCI_REG8(0x3007), 0x00 },
	{ CCI_REG8(0x3008), 0x14 },
	{ CCI_REG8(0x3020), 0x58 },
	{ CCI_REG8(0x300d), 0x34 },
	{ CCI_REG8(0x300e), 0x17 },
	{ CCI_REG8(0x3021), 0x02 },
	{ CCI_REG8(0x3010), 0x59 },
	{ CCI_REG8(0x3002), 0x01 },
	{ CCI_REG8(0x3005), 0x01 },
	{ CCI_REG8(0x3008), 0x04 },
	{ CCI_REG8(0x300f), 0x70 },
	{ CCI_REG8(0x3010), 0x69 },
	{ CCI_REG8(0x3017), 0x10 },
	{ CCI_REG8(0x3019), 0x19 },
	{ CCI_REG8(0x300c), 0x62 },
	{ CCI_REG8(0x3064), 0x10 },
	{ CCI_REG8(0x3c08), 0x0e },
	{ CCI_REG8(0x3c09), 0x10 },
	{ CCI_REG8(0x3c31), 0x0d },
	{ CCI_REG8(0x3c32), 0xac },
	{ CCI_REG8(0x3929), 0x07 },
	{ CCI_REG8(0x3c02), 0x0f },
	/* 24 MHz input, two lanes at 836 Mbit/s */
	{ CCI_REG8(0x0100), 0x00 },
	{ CCI_REG8(0x0136), 0x18 },
	{ CCI_REG8(0x0137), 0x00 },
	{ CCI_REG8(0x0305), 0x06 },
	{ CCI_REG8(0x0306), 0x18 },
	{ CCI_REG8(0x0307), 0xa8 },
	{ CCI_REG8(0x0308), 0x34 },
	{ CCI_REG8(0x0309), 0x42 },
	{ CCI_REG8(0x3c1f), 0x00 },
	{ CCI_REG8(0x3c17), 0x00 },
	{ CCI_REG8(0x3c0b), 0x04 },
	{ CCI_REG8(0x3c1c), 0x47 },
	{ CCI_REG8(0x3c1d), 0x15 },
	{ CCI_REG8(0x3c14), 0x04 },
	{ CCI_REG8(0x3c16), 0x00 },
	{ CCI_REG8(0x0820), 0x03 },
	{ CCI_REG8(0x0821), 0x44 },
	{ CCI_REG8(0x0114), 0x01 },
	/* Active window and frame timing */
	{ CCI_REG8(0x0344), 0x00 },
	{ CCI_REG8(0x0345), 0x08 },
	{ CCI_REG8(0x0346), 0x00 },
	{ CCI_REG8(0x0347), 0x08 },
	{ CCI_REG8(0x0348), 0x0a },
	{ CCI_REG8(0x0349), 0x27 },
	{ CCI_REG8(0x034a), 0x07 },
	{ CCI_REG8(0x034b), 0x9f },
	{ CCI_REG8(0x034c), 0x0a },
	{ CCI_REG8(0x034d), 0x20 },
	{ CCI_REG8(0x034e), 0x07 },
	{ CCI_REG8(0x034f), 0x98 },
	{ CCI_REG8(0x0900), 0x00 },
	{ CCI_REG8(0x0901), 0x00 },
	{ CCI_REG8(0x0381), 0x01 },
	{ CCI_REG8(0x0383), 0x01 },
	{ CCI_REG8(0x0385), 0x01 },
	{ CCI_REG8(0x0387), 0x01 },
	{ CCI_REG8(0x0340), 0x07 },
	{ CCI_REG8(0x0341), 0xb0 },
	{ CCI_REG8(0x0342), 0x0b },
	{ CCI_REG8(0x0343), 0x28 },
	{ CCI_REG8(0x0200), 0x00 },
	{ CCI_REG8(0x0201), 0x00 },
	{ CCI_REG8(0x0202), 0x03 },
	{ CCI_REG8(0x0203), 0xde },
	{ CCI_REG8(0x3303), 0x02 },
	{ CCI_REG8(0x3400), 0x01 },
	{ CCI_REG8(0x323b), 0x02 },
	{ CCI_REG8(0x3301), 0x00 },
	{ CCI_REG8(0x3321), 0x04 },
	{ CCI_REG8(0x3306), 0x00 },
	{ CCI_REG8(0x3307), 0x08 },
	{ CCI_REG8(0x3308), 0x0a },
	{ CCI_REG8(0x3309), 0x27 },
	{ CCI_REG8(0x330a), 0x01 },
	{ CCI_REG8(0x330b), 0x01 },
	{ CCI_REG8(0x330e), 0x00 },
	{ CCI_REG8(0x330f), 0x08 },
	{ CCI_REG8(0x3310), 0x07 },
	{ CCI_REG8(0x3311), 0x9f },
	{ CCI_REG8(0x3312), 0x01 },
	{ CCI_REG8(0x3313), 0x01 },
};

static const struct cci_reg_sequence s5k5e8yx_stream_on[] = {
	{ CCI_REG8(0x3c16), 0x00 },
	{ CCI_REG8(0x3c0d), 0x04 },
	{ CCI_REG8(0x0100), 0x01 },
	{ CCI_REG8(0x3c0d), 0x00 },
};

static const struct cci_reg_sequence s5k2t7sp_init[] = {
	{ CCI_REG16(0x6028), 0x2000 },
	{ CCI_REG16(0x602a), 0x130c },
	{ CCI_REG16(0x6f12), 0x0001 },
	{ CCI_REG16(0x602a), 0x13ba },
	{ CCI_REG16(0x6f12), 0x0c48 },
	{ CCI_REG16(0x602a), 0x1390 },
	{ CCI_REG16(0x6f12), 0x0015 },
	{ CCI_REG16(0x602a), 0x139e },
	{ CCI_REG16(0x6f12), 0x0050 },
	{ CCI_REG16(0x602a), 0x139c },
	{ CCI_REG16(0x6f12), 0x02af },
	{ CCI_REG16(0x602a), 0x139a },
	{ CCI_REG16(0x6f12), 0x7086 },
	{ CCI_REG16(0x602a), 0x13a2 },
	{ CCI_REG16(0x6f12), 0x0430 },
	{ CCI_REG16(0x602a), 0x13bc },
	{ CCI_REG16(0x6f12), 0x0114 },
	{ CCI_REG16(0x602a), 0x12aa },
	{ CCI_REG16(0x6f12), 0x0300 },
	{ CCI_REG16(0x6f12), 0x0307 },
	{ CCI_REG16(0x602a), 0x0a58 },
	{ CCI_REG16(0x6f12), 0x0008 },
	{ CCI_REG16(0x602a), 0x0a98 },
	{ CCI_REG16(0x6f12), 0x011d },
	{ CCI_REG16(0x602a), 0x0aa0 },
	{ CCI_REG16(0x6f12), 0x00f7 },
	{ CCI_REG16(0x602a), 0x0ab8 },
	{ CCI_REG16(0x6f12), 0x0116 },
	{ CCI_REG16(0x602a), 0x0ac0 },
	{ CCI_REG16(0x6f12), 0x00fe },
	{ CCI_REG16(0x602a), 0x0c48 },
	{ CCI_REG16(0x6f12), 0x002d },
	{ CCI_REG16(0x602a), 0x0df0 },
	{ CCI_REG16(0x6f12), 0x0012 },
	{ CCI_REG16(0x602a), 0x0df8 },
	{ CCI_REG16(0x6f12), 0x00e0 },
	{ CCI_REG16(0x602a), 0x0e30 },
	{ CCI_REG16(0x6f12), 0x0012 },
	{ CCI_REG16(0x602a), 0x0e38 },
	{ CCI_REG16(0x6f12), 0x00e0 },
	{ CCI_REG16(0x602a), 0x0f00 },
	{ CCI_REG16(0x6f12), 0x0001 },
	{ CCI_REG16(0x602a), 0x0b88 },
	{ CCI_REG16(0x6f12), 0x0011 },
	{ CCI_REG16(0x602a), 0x0b90 },
	{ CCI_REG16(0x6f12), 0x0015 },
	{ CCI_REG16(0x602a), 0x09be },
	{ CCI_REG16(0x6f12), 0x0080 },
	{ CCI_REG16(0x602a), 0x1382 },
	{ CCI_REG16(0x6f12), 0x3cfc },
	{ CCI_REG16(0x602a), 0x1e80 },
	{ CCI_REG16(0x6f12), 0x0100 },
	{ CCI_REG16(0x6f12), 0x003f },
	{ CCI_REG16(0x6f12), 0x003f },
	{ CCI_REG16(0x6f12), 0x0004 },
	{ CCI_REG16(0x6f12), 0x000b },
	{ CCI_REG16(0x6f12), 0xf48e },
	{ CCI_REG16(0x6f12), 0x0004 },
	{ CCI_REG16(0x6f12), 0x000b },
	{ CCI_REG16(0x6f12), 0xf490 },
	{ CCI_REG16(0x6f12), 0x0005 },
	{ CCI_REG16(0x6f12), 0x0004 },
	{ CCI_REG16(0x6f12), 0xf488 },
	{ CCI_REG16(0x0220), 0x0000 },
	{ CCI_REG16(0x6028), 0x2000 },
	{ CCI_REG16(0x602a), 0x0990 },
	{ CCI_REG16(0x6f12), 0x0002 },
	{ CCI_REG16(0x602a), 0x1c7e },
	{ CCI_REG16(0x6f12), 0x001a },
	{ CCI_REG16(0x0b04), 0x0101 },
	{ CCI_REG16(0x6028), 0x2000 },
	{ CCI_REG16(0x602a), 0x1e5c },
	{ CCI_REG16(0x6f12), 0x0100 },
	{ CCI_REG16(0x302a), 0x0ca0 },
	{ CCI_REG16(0x300e), 0x0100 },
	{ CCI_REG16(0x0138), 0x0100 },
	{ CCI_REG16(0x6028), 0x2000 },
	{ CCI_REG16(0x602a), 0x18de },
	{ CCI_REG16(0x6f12), 0x0f28 },
	{ CCI_REG16(0x602a), 0x1952 },
	{ CCI_REG16(0x6f12), 0x000a },
	{ CCI_REG16(0x602a), 0x42ec },
	{ CCI_REG16(0x6f12), 0x1000 },
	{ CCI_REG16(0x6f12), 0x1000 },
	{ CCI_REG16(0x6f12), 0x1000 },
	{ CCI_REG16(0x6f12), 0x1000 },
	{ CCI_REG16(0x6f12), 0x0489 },
	{ CCI_REG16(0x6f12), 0x1000 },
	{ CCI_REG16(0x6f12), 0x0000 },
	{ CCI_REG16(0x602a), 0x18da },
	{ CCI_REG16(0x6f12), 0x2850 },
	{ CCI_REG16(0x602a), 0x1a74 },
	{ CCI_REG16(0x6f12), 0x0100 },
};

static const struct cci_reg_sequence s5k2t7sp_5184x3880[] = {
	{ CCI_REG16(0x6028), 0x2000 },
	{ CCI_REG16(0x0344), 0x0008 },
	{ CCI_REG16(0x0346), 0x0008 },
	{ CCI_REG16(0x0348), 0x1447 },
	{ CCI_REG16(0x034a), 0x0f2f },
	{ CCI_REG16(0x034c), 0x1440 },
	{ CCI_REG16(0x034e), 0x0f28 },
	{ CCI_REG16(0x0408), 0x0000 },
	{ CCI_REG16(0x040a), 0x0000 },
	{ CCI_REG16(0x0900), 0x0011 },
	{ CCI_REG16(0x0380), 0x0001 },
	{ CCI_REG16(0x0382), 0x0001 },
	{ CCI_REG16(0x0384), 0x0001 },
	{ CCI_REG16(0x0386), 0x0001 },
	{ CCI_REG16(0x0400), 0x0000 },
	{ CCI_REG16(0x0404), 0x0010 },
	{ CCI_REG16(0x301e), 0x0110 },
	{ CCI_REG16(0x0110), 0x0002 },
	{ CCI_REG16(0x0114), 0x0300 },
	/* VT PLL and MIPI serializer */
	{ CCI_REG16(0x0136), 0x1800 },
	{ CCI_REG16(0x0300), 0x0005 },
	{ CCI_REG16(0x0302), 0x0001 },
	{ CCI_REG16(0x0304), 0x0006 },
	{ CCI_REG16(0x0306), 0x00d4 },
	{ CCI_REG16(0x0308), 0x0008 },
	{ CCI_REG16(0x030a), 0x0001 },
	{ CCI_REG16(0x030c), 0x0004 },
	{ CCI_REG16(0x030e), 0x008c },
	{ CCI_REG16(0x0310), 0x0100 },
	{ CCI_REG16(0x0312), 0x0000 },
	{ CCI_REG16(0x0340), 0x0fa8 },
	{ CCI_REG16(0x0342), 0x1608 },
	{ CCI_REG16(0x6028), 0x2000 },
	{ CCI_REG16(0x602a), 0x1c78 },
	{ CCI_REG16(0x6f12), 0x8100 },
};

static const struct cci_reg_sequence s5k2t7sp_2592x1940[] = {
	{ CCI_REG16(0x6028), 0x4000 },
	{ CCI_REG16(0x0344), 0x0000 },
	{ CCI_REG16(0x0346), 0x0008 },
	{ CCI_REG16(0x0348), 0x144f },
	{ CCI_REG16(0x034a), 0x0f2f },
	{ CCI_REG16(0x034c), 0x0a20 },
	{ CCI_REG16(0x034e), 0x0794 },
	{ CCI_REG16(0x0408), 0x0004 },
	{ CCI_REG16(0x040a), 0x0000 },
	{ CCI_REG16(0x0900), 0x0112 },
	{ CCI_REG16(0x0380), 0x0001 },
	{ CCI_REG16(0x0382), 0x0001 },
	{ CCI_REG16(0x0384), 0x0002 },
	{ CCI_REG16(0x0386), 0x0002 },
	{ CCI_REG16(0x0400), 0x0000 },
	{ CCI_REG16(0x0404), 0x0010 },
	{ CCI_REG16(0x301e), 0x0210 },
	{ CCI_REG16(0x0110), 0x0002 },
	{ CCI_REG16(0x0114), 0x0300 },
	/* VT PLL and MIPI serializer */
	{ CCI_REG16(0x0136), 0x1800 },
	{ CCI_REG16(0x0300), 0x0005 },
	{ CCI_REG16(0x0302), 0x0001 },
	{ CCI_REG16(0x0304), 0x0006 },
	{ CCI_REG16(0x0306), 0x00d7 },
	{ CCI_REG16(0x0308), 0x0008 },
	{ CCI_REG16(0x030a), 0x0001 },
	{ CCI_REG16(0x030c), 0x0004 },
	{ CCI_REG16(0x030e), 0x005d },
	{ CCI_REG16(0x0310), 0x0100 },
	{ CCI_REG16(0x0312), 0x0100 },
	{ CCI_REG16(0x0340), 0x09f0 },
	{ CCI_REG16(0x0342), 0x2330 },
	{ CCI_REG16(0x6028), 0x2000 },
	{ CCI_REG16(0x602a), 0x1c78 },
	{ CCI_REG16(0x6f12), 0x8101 },
};

/* VT clock = 24 MHz / 6 * 168 / 4, independent of the CSI-2 link. */
static const struct s5k_mode s5k5e8yx_modes[] = {
	{
		.width = 2592, .height = 1944,
		.line_length = 2856, .frame_length = 1968,
		.pixel_rate = 168000000,
		.regs = s5k5e8yx_2592x1944,
		.num_regs = ARRAY_SIZE(s5k5e8yx_2592x1944),
	},
};

static const s64 s5k5e8yx_freqs[] = { 418000000 };

static const struct s5k_info s5k5e8yx = {
	.name = "s5k5e8yx",
	.chip_id = 0x5e80,
	.lanes = 2,
	.exposure_margin = 4,
	.modes = s5k5e8yx_modes,
	.link_freqs = s5k5e8yx_freqs,
	.num_modes = ARRAY_SIZE(s5k5e8yx_modes),
	.supplies = { "vdda", "vddd", "vddio" },
};

/* Four pixels per VT clock, 24 MHz / 6 * (212 or 215) / 5. */
static const struct s5k_mode s5k2t7sp_modes[] = {
	{
		.width = 5184, .height = 3880,
		.line_length = 5640, .frame_length = 4008,
		.pixel_rate = 678400000,
		.regs = s5k2t7sp_5184x3880,
		.num_regs = ARRAY_SIZE(s5k2t7sp_5184x3880),
	}, {
		.width = 2592, .height = 1940,
		.line_length = 9008, .frame_length = 2544,
		.pixel_rate = 688000000,
		.regs = s5k2t7sp_2592x1940,
		.num_regs = ARRAY_SIZE(s5k2t7sp_2592x1940),
	},
};

static const s64 s5k2t7sp_freqs[] = { 840000000, 279000000 };

static const struct s5k_info s5k2t7sp = {
	.name = "s5k2t7sp",
	.chip_id = 0x2147,
	.lanes = 4,
	.exposure_margin = 20,
	.modes = s5k2t7sp_modes,
	.link_freqs = s5k2t7sp_freqs,
	.num_modes = ARRAY_SIZE(s5k2t7sp_modes),
	.supplies = { "vdda", "vddio", "vddd" },
};

/*
 * In the Sirius ParameterParser V1.1.0 sensor module, the RAM patch is
 * the 380 data-port writes following the 0x2000:0x3fe4 address selection.
 * Each word is stored as a little-endian u32 followed by a u32 delay.
 * Never take register addresses or delays from the firmware.
 */
#define S5K2T7SP_PATCH_OFFSET	0x215b9
#define S5K2T7SP_PATCH_WORDS	380

static int s5k2t7sp_load_patch(struct s5k *sensor)
{
	struct device *dev = sensor->sd.dev;
	struct regmap *map = sensor->map;
	const struct firmware *fw;
	const u8 *data;
	unsigned int i;
	int ret;

	ret = request_firmware(&fw, S5K2T7SP_FIRMWARE, dev);
	if (ret)
		return ret;

	ret = -EINVAL;
	if (fw->size < S5K2T7SP_PATCH_OFFSET + 8 * S5K2T7SP_PATCH_WORDS ||
	    memcmp(fw->data, "QTI Chromatix Header", 20) ||
	    memcmp(fw->data + 0x28, "ParameterParser V1.1.0", 22))
		goto out;

	data = fw->data + S5K2T7SP_PATCH_OFFSET;
	if (get_unaligned_le32(data - 16) != 0x2000 ||
	    get_unaligned_le32(data - 8) != 0x3fe4)
		goto out;

	for (i = 0; i < S5K2T7SP_PATCH_WORDS; i++)
		if (get_unaligned_le64(data + i * 8) > U16_MAX)
			goto out;

	ret = cci_write(map, CCI_REG16(0x6028), 0x4000, NULL);
	cci_write(map, CCI_REG16(0x6010), 1, &ret);
	if (ret)
		goto out;

	usleep_range(3000, 4000);
	cci_write(map, CCI_REG16(0x6214), 0x7970, &ret);
	cci_write(map, CCI_REG16(0x6218), 0x7150, &ret);
	cci_write(map, CCI_REG16(0x6028), 0x2000, &ret);
	cci_write(map, CCI_REG16(0x602a), 0x3fe4, &ret);
	for (i = 0; !ret && i < S5K2T7SP_PATCH_WORDS; i++)
		cci_write(map, CCI_REG16(0x6f12),
			  get_unaligned_le16(data + i * 8), &ret);

	cci_multi_reg_write(map, s5k2t7sp_init, ARRAY_SIZE(s5k2t7sp_init), &ret);
out:
	release_firmware(fw);
	return ret;
}

static int s5k_power_on(struct device *dev)
{
	struct s5k *sensor = to_s5k(dev_get_drvdata(dev));
	bool aux = sensor->info == &s5k5e8yx;
	int i, ret;

	/* Keep the rail order even when the rear camera LDOs are shared. */
	for (i = 0; i < ARRAY_SIZE(sensor->supplies); i++) {
		ret = regulator_enable(sensor->supplies[i].consumer);
		if (ret)
			goto disable;
		usleep_range(1000, 1500);
	}

	if (aux) {
		gpiod_set_value_cansleep(sensor->reset, 0);
		usleep_range(1000, 1500);
	}

	ret = clk_prepare_enable(sensor->mclk);
	if (ret) {
		gpiod_set_value_cansleep(sensor->reset, 1);
		goto disable;
	}

	if (!aux)
		gpiod_set_value_cansleep(sensor->reset, 0);
	usleep_range(10000, 12000);

	return 0;

disable:
	while (i--)
		regulator_disable(sensor->supplies[i].consumer);
	return ret;
}

static int s5k_power_off(struct device *dev)
{
	struct s5k *sensor = to_s5k(dev_get_drvdata(dev));

	clk_disable_unprepare(sensor->mclk);
	usleep_range(1000, 1500);
	gpiod_set_value_cansleep(sensor->reset, 1);
	usleep_range(1000, 1500);
	regulator_bulk_disable(ARRAY_SIZE(sensor->supplies), sensor->supplies);

	return 0;
}

static int s5k_set_ctrl(struct v4l2_ctrl *ctrl)
{
	struct s5k *sensor = container_of(ctrl->handler, struct s5k, ctrls);
	struct device *dev = sensor->sd.dev;
	unsigned int height = sensor->mode->height;
	int ret = 0;

	if (ctrl->id == V4L2_CID_VBLANK) {
		int max = height + ctrl->val - sensor->info->exposure_margin;

		__v4l2_ctrl_modify_range(sensor->exposure, 4, max, 1, height / 2);
	}

	if (pm_runtime_get_if_in_use(dev) <= 0)
		return 0;

	switch (ctrl->id) {
	case V4L2_CID_EXPOSURE:
		cci_write(sensor->map, S5K_EXPOSURE, ctrl->val, &ret);
		break;
	case V4L2_CID_ANALOGUE_GAIN:
		cci_write(sensor->map, S5K_ANALOGUE_GAIN, ctrl->val, &ret);
		break;
	case V4L2_CID_VBLANK:
		cci_write(sensor->map, S5K_FRAME_LENGTH, height + ctrl->val, &ret);
		break;
	case V4L2_CID_TEST_PATTERN:
		cci_write(sensor->map, S5K_TEST_PATTERN, ctrl->val ? 2 : 0, &ret);
		break;
	}

	pm_runtime_put(dev);
	return ret;
}

static const struct v4l2_ctrl_ops s5k_ctrl_ops = {
	.s_ctrl = s5k_set_ctrl,
};

static const char * const s5k_test_patterns[] = {
	"Disabled", "Color bars",
};

static int s5k_init_controls(struct s5k *sensor)
{
	const struct s5k_info *info = sensor->info;
	const struct s5k_mode *mode = sensor->mode;
	struct v4l2_ctrl_handler *hdl = &sensor->ctrls;
	struct v4l2_fwnode_device_properties props;
	unsigned int hblank = mode->line_length - mode->width;
	unsigned int vblank = mode->frame_length - mode->height;
	int ret;

	ret = v4l2_fwnode_device_parse(sensor->sd.dev, &props);
	if (ret)
		return ret;

	ret = v4l2_ctrl_handler_init(hdl, 9);
	if (ret)
		return ret;

	sensor->link_freq = v4l2_ctrl_new_int_menu(hdl, NULL, V4L2_CID_LINK_FREQ,
						  info->num_modes - 1, 0, info->link_freqs);
	sensor->pixel_rate = v4l2_ctrl_new_std(hdl, NULL, V4L2_CID_PIXEL_RATE,
					       mode->pixel_rate, mode->pixel_rate,
					       1, mode->pixel_rate);
	sensor->hblank = v4l2_ctrl_new_std(hdl, NULL, V4L2_CID_HBLANK,
					   hblank, hblank, 1, hblank);
	sensor->vblank = v4l2_ctrl_new_std(hdl, &s5k_ctrl_ops, V4L2_CID_VBLANK,
					   vblank, U16_MAX - mode->height, 1, vblank);
	sensor->exposure = v4l2_ctrl_new_std(hdl, &s5k_ctrl_ops, V4L2_CID_EXPOSURE,
					     4, mode->frame_length - info->exposure_margin,
					     1, mode->height / 2);
	/* Both sensors use 32 register steps per unit of analogue gain. */
	v4l2_ctrl_new_std(hdl, &s5k_ctrl_ops, V4L2_CID_ANALOGUE_GAIN, 32, 512, 1, 32);
	v4l2_ctrl_new_std_menu_items(hdl, &s5k_ctrl_ops, V4L2_CID_TEST_PATTERN,
				     ARRAY_SIZE(s5k_test_patterns) - 1, 0, 0,
				     s5k_test_patterns);
	if (hdl->error)
		return hdl->error;

	sensor->hblank->flags |= V4L2_CTRL_FLAG_READ_ONLY;
	sensor->link_freq->flags |= V4L2_CTRL_FLAG_READ_ONLY;
	sensor->sd.ctrl_handler = hdl;

	return v4l2_ctrl_new_fwnode_properties(hdl, NULL, &props);
}

static int s5k_enable_streams(struct v4l2_subdev *sd, struct v4l2_subdev_state *state,
			      u32 pad, u64 streams_mask)
{
	struct s5k *sensor = to_s5k(sd);
	const struct s5k_mode *mode = sensor->mode;
	int ret;

	ret = pm_runtime_resume_and_get(sd->dev);
	if (ret < 0)
		return ret;

	if (sensor->info == &s5k2t7sp)
		ret = s5k2t7sp_load_patch(sensor);
	if (!ret)
		ret = cci_multi_reg_write(sensor->map, mode->regs, mode->num_regs, NULL);
	if (!ret)
		ret = __v4l2_ctrl_handler_setup(&sensor->ctrls);

	if (sensor->info == &s5k2t7sp)
		cci_write(sensor->map, CCI_REG16(0x0100), 0x0100, &ret);
	else
		cci_multi_reg_write(sensor->map, s5k5e8yx_stream_on,
				    ARRAY_SIZE(s5k5e8yx_stream_on), &ret);

	if (ret) {
		dev_err(sd->dev, "failed to start streaming: %d\n", ret);
		pm_runtime_put_sync(sd->dev);
	}

	return ret;
}

static int s5k_disable_streams(struct v4l2_subdev *sd, struct v4l2_subdev_state *state,
			       u32 pad, u64 streams_mask)
{
	struct s5k *sensor = to_s5k(sd);
	u32 reg = sensor->info == &s5k2t7sp ? CCI_REG16(0x0100) : CCI_REG8(0x0100);
	int ret;

	ret = cci_write(sensor->map, reg, 0, NULL);
	pm_runtime_put_sync(sd->dev);

	return ret;
}

static int s5k_enum_code(struct v4l2_subdev *sd, struct v4l2_subdev_state *state,
			 struct v4l2_subdev_mbus_code_enum *code)
{
	if (code->index)
		return -EINVAL;

	code->code = MEDIA_BUS_FMT_SGRBG10_1X10;
	return 0;
}

static int s5k_enum_size(struct v4l2_subdev *sd, struct v4l2_subdev_state *state,
			 struct v4l2_subdev_frame_size_enum *fse)
{
	const struct s5k_info *info = to_s5k(sd)->info;

	if (fse->index >= info->num_modes || fse->code != MEDIA_BUS_FMT_SGRBG10_1X10)
		return -EINVAL;

	fse->min_width = fse->max_width = info->modes[fse->index].width;
	fse->min_height = fse->max_height = info->modes[fse->index].height;
	return 0;
}

static int s5k_set_fmt(struct v4l2_subdev *sd, struct v4l2_subdev_state *state,
		       struct v4l2_subdev_format *fmt)
{
	struct s5k *sensor = to_s5k(sd);
	const struct s5k_info *info = sensor->info;
	const struct s5k_mode *mode;
	unsigned int hblank, vblank;

	if (fmt->which == V4L2_SUBDEV_FORMAT_ACTIVE && v4l2_subdev_is_streaming(sd))
		return -EBUSY;

	mode = v4l2_find_nearest_size(info->modes, info->num_modes, width, height,
				     fmt->format.width, fmt->format.height);
	fmt->format = (struct v4l2_mbus_framefmt) {
		.width = mode->width,
		.height = mode->height,
		.code = MEDIA_BUS_FMT_SGRBG10_1X10,
		.field = V4L2_FIELD_NONE,
		.colorspace = V4L2_COLORSPACE_RAW,
		.quantization = V4L2_QUANTIZATION_FULL_RANGE,
		.xfer_func = V4L2_XFER_FUNC_NONE,
	};
	*v4l2_subdev_state_get_format(state, 0) = fmt->format;

	if (fmt->which == V4L2_SUBDEV_FORMAT_TRY || sensor->mode == mode)
		return 0;

	sensor->mode = mode;
	__v4l2_ctrl_s_ctrl(sensor->link_freq, mode - info->modes);
	__v4l2_ctrl_modify_range(sensor->pixel_rate, mode->pixel_rate,
				 mode->pixel_rate, 1, mode->pixel_rate);
	hblank = mode->line_length - mode->width;
	__v4l2_ctrl_modify_range(sensor->hblank, hblank, hblank, 1, hblank);
	vblank = mode->frame_length - mode->height;
	__v4l2_ctrl_modify_range(sensor->vblank, vblank, U16_MAX - mode->height,
				 1, vblank);
	__v4l2_ctrl_s_ctrl(sensor->vblank, vblank);
	__v4l2_ctrl_modify_range(sensor->exposure, 4,
				 mode->frame_length - info->exposure_margin, 1,
				 mode->height / 2);
	return __v4l2_ctrl_s_ctrl(sensor->exposure, mode->height / 2);
}

static int s5k_get_selection(struct v4l2_subdev *sd, struct v4l2_subdev_state *state,
			     struct v4l2_subdev_selection *sel)
{
	const struct s5k_mode *full = to_s5k(sd)->info->modes;

	/* Both 2T7 modes use the same active area, with 2x2 binning at 5 MP. */
	switch (sel->target) {
	case V4L2_SEL_TGT_CROP:
	case V4L2_SEL_TGT_CROP_DEFAULT:
	case V4L2_SEL_TGT_CROP_BOUNDS:
		sel->r = (struct v4l2_rect) { 8, 8, full->width, full->height };
		return 0;
	case V4L2_SEL_TGT_NATIVE_SIZE:
		sel->r = (struct v4l2_rect) { 0, 0, full->width + 16, full->height + 16 };
		return 0;
	default:
		return -EINVAL;
	}
}

static int s5k_init_state(struct v4l2_subdev *sd, struct v4l2_subdev_state *state)
{
	const struct s5k_mode *mode = to_s5k(sd)->info->modes;
	struct v4l2_subdev_format fmt = {
		.which = V4L2_SUBDEV_FORMAT_TRY,
		.format.width = mode->width,
		.format.height = mode->height,
	};

	return s5k_set_fmt(sd, state, &fmt);
}

static const struct v4l2_subdev_internal_ops s5k_internal_ops = {
	.init_state = s5k_init_state,
};

static const struct v4l2_subdev_video_ops s5k_video_ops = {
	.s_stream = v4l2_subdev_s_stream_helper,
};

static const struct v4l2_subdev_pad_ops s5k_pad_ops = {
	.enum_mbus_code = s5k_enum_code,
	.enum_frame_size = s5k_enum_size,
	.get_selection = s5k_get_selection,
	.get_fmt = v4l2_subdev_get_fmt,
	.set_fmt = s5k_set_fmt,
	.enable_streams = s5k_enable_streams,
	.disable_streams = s5k_disable_streams,
};

static const struct v4l2_subdev_ops s5k_ops = {
	.video = &s5k_video_ops,
	.pad = &s5k_pad_ops,
};

static const struct media_entity_operations s5k_entity_ops = {
	.link_validate = v4l2_subdev_link_validate,
};

static int s5k_check_endpoint(struct s5k *sensor)
{
	struct v4l2_fwnode_endpoint ep = { .bus_type = V4L2_MBUS_CSI2_DPHY };
	struct device *dev = sensor->sd.dev;
	const struct s5k_info *info = sensor->info;
	struct fwnode_handle *endpoint;
	unsigned long bitmap;
	int ret;

	endpoint = fwnode_graph_get_next_endpoint(dev_fwnode(dev), NULL);
	if (!endpoint)
		return -EINVAL;

	ret = v4l2_fwnode_endpoint_alloc_parse(endpoint, &ep);
	fwnode_handle_put(endpoint);
	if (ret)
		return ret;

	ret = v4l2_link_freq_to_bitmap(dev, ep.link_frequencies, ep.nr_of_link_frequencies,
				       info->link_freqs, info->num_modes, &bitmap);
	if (!ret && (ep.bus.mipi_csi2.num_data_lanes != info->lanes ||
		     hweight_long(bitmap) != info->num_modes))
		ret = -EINVAL;
	v4l2_fwnode_endpoint_free(&ep);

	return ret;
}

static int s5k_probe(struct i2c_client *client)
{
	struct device *dev = &client->dev;
	struct v4l2_subdev *sd;
	struct s5k *sensor;
	unsigned int i;
	u64 id;
	int ret;

	sensor = devm_kzalloc(dev, sizeof(*sensor), GFP_KERNEL);
	if (!sensor)
		return -ENOMEM;

	sensor->info = i2c_get_match_data(client);
	if (!sensor->info)
		return -ENODEV;
	sensor->mode = sensor->info->modes;
	sd = &sensor->sd;
	v4l2_i2c_subdev_init(sd, client, &s5k_ops);
	v4l2_i2c_subdev_set_name(sd, client, sensor->info->name, NULL);

	ret = s5k_check_endpoint(sensor);
	if (ret)
		return dev_err_probe(dev, ret, "invalid CSI-2 endpoint\n");

	sensor->map = devm_cci_regmap_init_i2c(client, 16);
	if (IS_ERR(sensor->map))
		return dev_err_probe(dev, PTR_ERR(sensor->map), "CCI initialization failed\n");

	sensor->mclk = devm_v4l2_sensor_clk_get(dev, NULL);
	if (IS_ERR(sensor->mclk))
		return dev_err_probe(dev, PTR_ERR(sensor->mclk), "cannot get MCLK\n");
	if (clk_get_rate(sensor->mclk) != 24000000)
		return dev_err_probe(dev, -EINVAL, "expected a 24 MHz clock\n");

	sensor->reset = devm_gpiod_get(dev, "reset", GPIOD_OUT_HIGH);
	if (IS_ERR(sensor->reset))
		return dev_err_probe(dev, PTR_ERR(sensor->reset), "cannot get reset GPIO\n");

	for (i = 0; i < ARRAY_SIZE(sensor->supplies); i++)
		sensor->supplies[i].supply = sensor->info->supplies[i];
	ret = devm_regulator_bulk_get(dev, ARRAY_SIZE(sensor->supplies), sensor->supplies);
	if (ret)
		return dev_err_probe(dev, ret, "cannot get sensor supplies\n");

	/* The first front sensor transaction can time out during coldplug.
	 * CCI resets the master on timeout. Retry once with a fresh sensor
	 * reset so a transient failure doesn't block the whole CAMSS graph.
	 */
	for (i = 0; i < 2; i++) {
		ret = s5k_power_on(dev);
		if (ret)
			return dev_err_probe(dev, ret, "power on failed\n");

		ret = cci_read(sensor->map, S5K_CHIP_ID, &id, NULL);
		s5k_power_off(dev);
		if (ret != -ETIMEDOUT || sensor->info != &s5k2t7sp || i)
			break;
		dev_warn(dev, "front sensor ID timed out, retrying\n");
		msleep(20);
	}
	if (ret)
		return dev_err_probe(dev, ret, "cannot read sensor ID\n");
	if (id != sensor->info->chip_id)
		return dev_err_probe(dev, -ENODEV, "unexpected sensor ID %#llx\n", id);

	ret = s5k_init_controls(sensor);
	if (ret)
		goto free_ctrls;

	sd->state_lock = sensor->ctrls.lock;
	sd->internal_ops = &s5k_internal_ops;
	sd->flags |= V4L2_SUBDEV_FL_HAS_DEVNODE;
	sd->entity.ops = &s5k_entity_ops;
	sd->entity.function = MEDIA_ENT_F_CAM_SENSOR;
	sensor->pad.flags = MEDIA_PAD_FL_SOURCE;
	ret = media_entity_pads_init(&sd->entity, 1, &sensor->pad);
	if (ret)
		goto free_ctrls;

	ret = v4l2_subdev_init_finalize(sd);
	if (ret)
		goto clean_entity;

	pm_runtime_enable(dev);
	ret = v4l2_async_register_subdev_sensor(sd);
	if (ret)
		goto disable_pm;

	return 0;

disable_pm:
	pm_runtime_disable(dev);
	v4l2_subdev_cleanup(sd);
clean_entity:
	media_entity_cleanup(&sd->entity);
free_ctrls:
	v4l2_ctrl_handler_free(&sensor->ctrls);
	return ret;
}

static void s5k_remove(struct i2c_client *client)
{
	struct device *dev = &client->dev;
	struct v4l2_subdev *sd = i2c_get_clientdata(client);

	v4l2_async_unregister_subdev(sd);
	pm_runtime_disable(dev);
	if (!pm_runtime_status_suspended(dev))
		s5k_power_off(dev);
	pm_runtime_set_suspended(dev);
	v4l2_subdev_cleanup(sd);
	media_entity_cleanup(&sd->entity);
	v4l2_ctrl_handler_free(sd->ctrl_handler);
}

static DEFINE_RUNTIME_DEV_PM_OPS(s5k_pm_ops, s5k_power_off, s5k_power_on, NULL);

static const struct of_device_id s5k_of_match[] = {
	{ .compatible = "samsung,s5k2t7sp", .data = &s5k2t7sp },
	{ .compatible = "samsung,s5k5e8yx", .data = &s5k5e8yx },
	{ }
};
MODULE_DEVICE_TABLE(of, s5k_of_match);

static struct i2c_driver s5k_driver = {
	.driver = {
		.name = "s5k-sirius",
		.pm = pm_ptr(&s5k_pm_ops),
		.of_match_table = s5k_of_match,
	},
	.probe = s5k_probe,
	.remove = s5k_remove,
};
module_i2c_driver(s5k_driver);

MODULE_FIRMWARE(S5K2T7SP_FIRMWARE);
MODULE_DESCRIPTION("Samsung S5K2T7SP and S5K5E8YX image sensors");
MODULE_LICENSE("GPL");
