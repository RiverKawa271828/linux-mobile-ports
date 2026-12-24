// SPDX-License-Identifier: GPL-2.0
/*
 * Samsung S5K5E9YX04 5MP rear depth sensor driver (Meizu 20 / SM8550).
 *
 * Reverse-engineering truth (零猜值, all verbatim from the vendor
 * sensormodule bin com.qti.sensormodule.shinetech_s5k5e9yx04.bin + the
 * stock FDT qcom,cam-sensor2 "C1_M0_S5K5E9YX04" + flyme dmesg 2026-11-27):
 *
 *  - Identity: chip id 0x559b (16-bit read @0x0000) @ i2c 0x10 (7-bit,
 *    stock 0x20 8-bit), on the SAME cci1 controller as the front GD2 but
 *    master 0: stock pins m0 = gpio114(sda2)/gpio115(scl2) via the plain
 *    cci_i2c mux (upstream cci1_0_default), while m1 (GD2) = 208/209 via
 *    aon_cci. MCLK3 = tlmm103, RESET3 = tlmm119, rails vddio = pm8008i_l6
 *    (1.8V), vddd = pm8008j_l1 (1.2V), vdda = pm8008i_l4 (2.8V).
 *  - CSIPHY1, D-PHY 2 data lanes, stock Datarate 876.8 Mbps per lane
 *    -> link-freq 438.4 MHz (V4L2 half-DDR label). 2592x1944 @ ~30fps,
 *    VTS 2030 / HTS 3112 (bin 0x0340/0x0342), RAW10 (0x0112:0x0113 =
 *    0x0a0a).
 *  - ★ALL bin records are dataType=1 (8-bit writes) — unlike GN5/3P9/GD2
 *    whose mode tables are 16-bit. The GD2 zero-packet wall (2026-11-29)
 *    proved a wrong data width on 0x0100 silently kills the stream: the
 *    vendor bin therefore dictates the register width, every record below
 *    is CCI_REG8 verbatim.
 *  - Stream on (bin group[idx=420]) = TWO 8-bit writes, sync-mode first:
 *      0x0101 <- 0x03, then 0x0100 <- 0x01
 *    (do NOT merge into one 16-bit write: that lands 0x03@0x0100 and
 *    0x01@0x0101 — wrong order, wrong values, standby forever).
 *    Stream off (bin group[idx=427]) = 0x0100 <- 0x00.
 *  - Group hold (bin g431/g435) = 8-bit 0x0104 <- 1/0; not used by the
 *    vendor stream-on orchestration, kept for exposure path symmetry.
 *  - No FW patch / no FIFO-window protocol / no PLL kick in this bin
 *    (unlike GN5 g15 and GD2 g7): the bin contains only plain direct
 *    writes, two of them (init head 0x0000<-0x05/0x55) touch the chip-id
 *    register per the vendor sequence.
 *  - Two bin modes exist (g42 51 recs, g226 54 recs = g42 + 3 extra
 *    records 0x3c02/0x3c05/0x3500), identical frame timing; the first
 *    mode is exposed.
 *  - Exposure = 0x0202/0x0203 coarse lines (bin init writes 0x0002);
 *    written as one 16-bit CCI write — pure data registers, byte-stream
 *    equivalent to the vendor's two 8-bit writes. Analog gain 0x0204
 *    follows the Samsung QC code/1024 convention (GD2/GN5); the 5E9 gain
 *    model is NOT settled by the bin (no gain records) — tuning-domain
 *    issue only, does not gate first frame.
 *  - Bayer: plain (non-quad) die; initial label SRGGB10 following the
 *    public 5E9 drivers. NOT eye-verified yet — settle with the R/G/B
 *    three-target + four-variant decode-color round before trusting any
 *    colour (GD2's Gr header fooled everyone once; 2026-11-29).
 */

#include <linux/clk.h>
#include <linux/delay.h>
#include <linux/gpio/consumer.h>
#include <linux/i2c.h>
#include <linux/module.h>
#include <linux/pm_runtime.h>
#include <linux/property.h>
#include <linux/regulator/consumer.h>
#include <linux/units.h>
#include <media/v4l2-cci.h>
#include <media/v4l2-ctrls.h>
#include <media/v4l2-device.h>
#include <media/v4l2-fwnode.h>

#define S5K5E9_MCLK_FREQ_19MHZ		(19200000)
#define S5K5E9_DATA_LANES		2

#define S5K5E9_REG_CHIP_ID		CCI_REG16(0x0000)
#define S5K5E9_CHIP_ID			0x559b

/* 0x0100/0x0101/0x0104 are 8-bit registers on this die (bin dataType=1
 * for every record). See the stream-on comment in the header. */
#define S5K5E9_REG_SYNC_MODE		CCI_REG8(0x0101)	/* bin g420 head */
#define S5K5E9_REG_MODE_SELECT		CCI_REG8(0x0100)
#define S5K5E9_MODE_STREAMING		0x01
#define S5K5E9_MODE_STANDBY		0x00

#define S5K5E9_REG_GROUP_HOLD		CCI_REG8(0x0104)	/* bin g431/g435 */

#define S5K5E9_REG_EXPOSURE		CCI_REG16(0x0202)
#define S5K5E9_EXPOSURE_MIN		2	/* bin init coarse = 0x0002 */
#define S5K5E9_EXPOSURE_STEP		1
#define S5K5E9_EXPOSURE_MARGIN		12

#define S5K5E9_REG_ANALOG_GAIN		CCI_REG16(0x0204)
#define S5K5E9_ANALOG_GAIN_MIN		1024	/* code/1024 = x (GD2/GN5 family) */
#define S5K5E9_ANALOG_GAIN_MAX		16384
#define S5K5E9_ANALOG_GAIN_STEP		32

#define S5K5E9_REG_VTS			CCI_REG16(0x0340)
#define S5K5E9_VTS_MAX			0xffff
#define S5K5E9_REG_HTS			CCI_REG16(0x0342)

#define to_s5k5e9(_sd)			container_of(_sd, struct s5k5e9, sd)

/*
 * csiphy-facing basis = stock truth: csiphy1 Datarate 876,800,000 bps
 * per lane (flyme dmesg 2026-11-27) -> link-freq 438.4 MHz (V4L2 half-DDR).
 */
static const s64 s5k5e9_link_freq_menu[] = {
	438400000,
};
#define S5K5E9_LF_IDX_ALL		0

/* Plain-bayer die; public-driver default until the three-target round. */
static const u32 s5k5e9_mbus_format = MEDIA_BUS_FMT_SRGGB10_1X10;

/* Stock settle gap: GD2/GN5 dmesg timeline = mode regs -> START_DEV 15ms.
 * No per-stream 5E9 timeline was captured (stock starts it only in
 * portrait mode); the proven 15ms default is kept, tunable. */
static unsigned int settle_ms = 15;
module_param(settle_ms, uint, 0644);
MODULE_PARM_DESC(settle_ms,
		 "ms to wait after mode-register writes before stream-on (stock gap = 15ms)");

/* Kernel-log register snapshots around stream-on (GD2 diagnostic, kept). */
static unsigned int dbg_state;
module_param(dbg_state, uint, 0644);
MODULE_PARM_DESC(dbg_state, "1 = log sensor register state around stream-on");

/* Bin group[idx=454]: vendor initSettings, 45 direct 8-bit writes, no
 * delays (delays_nonzero = 0 across the whole 5E9 bin). */
static const struct cci_reg_sequence s5k5e9_init_seq[] = {
	{ CCI_REG8(0x0100), 0x00 },
	{ CCI_REG8(0x0000), 0x05 },
	{ CCI_REG8(0x0000), 0x55 },
	{ CCI_REG8(0x0a02), 0x3f },
	{ CCI_REG8(0x0100), 0x00 },
	{ CCI_REG8(0x3b45), 0x01 },
	{ CCI_REG8(0x0b05), 0x01 },
	{ CCI_REG8(0x392f), 0x01 },
	{ CCI_REG8(0x3930), 0x00 },
	{ CCI_REG8(0x3924), 0x7f },
	{ CCI_REG8(0x3925), 0xfd },
	{ CCI_REG8(0x3c08), 0xff },
	{ CCI_REG8(0x3c09), 0xff },
	{ CCI_REG8(0x3c31), 0xff },
	{ CCI_REG8(0x3c32), 0xff },
	{ CCI_REG8(0x3290), 0x10 },
	{ CCI_REG8(0x3200), 0x01 },
	{ CCI_REG8(0x3074), 0x06 },
	{ CCI_REG8(0x3075), 0x2f },
	{ CCI_REG8(0x308a), 0x20 },
	{ CCI_REG8(0x308b), 0x08 },
	{ CCI_REG8(0x308c), 0x0b },
	{ CCI_REG8(0x3081), 0x07 },
	{ CCI_REG8(0x307b), 0x85 },
	{ CCI_REG8(0x307a), 0x0a },
	{ CCI_REG8(0x3079), 0x0a },
	{ CCI_REG8(0x306e), 0x71 },
	{ CCI_REG8(0x306f), 0x28 },
	{ CCI_REG8(0x301f), 0x20 },
	{ CCI_REG8(0x3012), 0x4e },
	{ CCI_REG8(0x306b), 0x9a },
	{ CCI_REG8(0x3091), 0x16 },
	{ CCI_REG8(0x30c4), 0x06 },
	{ CCI_REG8(0x306a), 0x79 },
	{ CCI_REG8(0x30b0), 0xff },
	{ CCI_REG8(0x306d), 0x08 },
	{ CCI_REG8(0x3084), 0x16 },
	{ CCI_REG8(0x3070), 0x0f },
	{ CCI_REG8(0x30c2), 0x05 },
	{ CCI_REG8(0x3069), 0x87 },
	{ CCI_REG8(0x3c0f), 0x00 },
	{ CCI_REG8(0x3083), 0x14 },
	{ CCI_REG8(0x3080), 0x08 },
	{ CCI_REG8(0x3c34), 0xea },
	{ CCI_REG8(0x3c35), 0x5c },
};

/* Bin group[idx=42]: mode 2592x1944, 51 direct 8-bit writes (verbatim). */
static const struct cci_reg_sequence s5k5e9_mode_2592x1944_regs[] = {
	{ CCI_REG8(0x0100), 0x00 },
	{ CCI_REG8(0x0136), 0x13 },
	{ CCI_REG8(0x0137), 0x33 },
	{ CCI_REG8(0x0305), 0x03 },
	{ CCI_REG8(0x0306), 0x00 },
	{ CCI_REG8(0x0307), 0x59 },
	{ CCI_REG8(0x030d), 0x03 },
	{ CCI_REG8(0x030e), 0x00 },
	{ CCI_REG8(0x030f), 0x89 },
	{ CCI_REG8(0x3c1f), 0x00 },
	{ CCI_REG8(0x3c17), 0x00 },
	{ CCI_REG8(0x0112), 0x0a },
	{ CCI_REG8(0x0113), 0x0a },
	{ CCI_REG8(0x0114), 0x01 },
	{ CCI_REG8(0x0820), 0x03 },
	{ CCI_REG8(0x0821), 0x6c },
	{ CCI_REG8(0x0822), 0x00 },
	{ CCI_REG8(0x0823), 0x00 },
	{ CCI_REG8(0x3929), 0x0f },
	{ CCI_REG8(0x3941), 0x0b },
	{ CCI_REG8(0x3942), 0x41 },
	{ CCI_REG8(0x3c0a), 0x05 },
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
	{ CCI_REG8(0x0101), 0x00 },
	{ CCI_REG8(0x0340), 0x07 },
	{ CCI_REG8(0x0341), 0xee },
	{ CCI_REG8(0x0342), 0x0c },
	{ CCI_REG8(0x0343), 0x28 },
	{ CCI_REG8(0x0200), 0x0b },
	{ CCI_REG8(0x0201), 0x9c },
	{ CCI_REG8(0x0202), 0x00 },
	{ CCI_REG8(0x0203), 0x02 },
	{ CCI_REG8(0x30b8), 0x2e },
	{ CCI_REG8(0x30ba), 0x36 },
};

/* Bin group[idx=420]: stream on = sync mode then standby-release, both
 * 8-bit, in exactly this order. */
static const struct cci_reg_sequence s5k5e9_stream_on_seq[] = {
	{ CCI_REG8(0x0101), 0x03 },
	{ CCI_REG8(0x0100), 0x01 },
};

struct s5k5e9_reg_list {
	const struct cci_reg_sequence *regs;
	unsigned int num_regs;
};

struct s5k5e9_mode {
	u32 width;
	u32 height;
	u32 hts;
	u32 vts;
	u32 link_freq_idx;
	const struct s5k5e9_reg_list reg_list;
};

static const struct s5k5e9_mode s5k5e9_supported_modes[] = {
	{
		.width = 2592,
		.height = 1944,
		.hts = 3112,
		.vts = 2030,
		.link_freq_idx = S5K5E9_LF_IDX_ALL,
		.reg_list = {
			.regs = s5k5e9_mode_2592x1944_regs,
			.num_regs = ARRAY_SIZE(s5k5e9_mode_2592x1944_regs),
		},
	},
};

struct s5k5e9 {
	struct device *dev;
	struct regmap *regmap;
	struct clk *mclk;
	struct gpio_desc *reset_gpio;
	struct regulator *vdda;		/* analog 2.8V = pm8008i L4 */
	struct regulator *vddd;		/* digital 1.2V = pm8008j L1 */
	struct regulator *vddio;	/* I/O 1.8V    = pm8008i L6 */

	struct v4l2_subdev sd;
	struct media_pad pad;

	struct v4l2_ctrl_handler ctrl_handler;
	struct v4l2_ctrl *link_freq;
	struct v4l2_ctrl *pixel_rate;
	struct v4l2_ctrl *hblank;
	struct v4l2_ctrl *vblank;
	struct v4l2_ctrl *exposure;
	struct v4l2_ctrl *analog_gain;

	const struct s5k5e9_mode *mode;
};

static int s5k5e9_set_ctrl(struct v4l2_ctrl *ctrl)
{
	struct s5k5e9 *s5k5e9 = container_of(ctrl->handler, struct s5k5e9,
					     ctrl_handler);
	const struct s5k5e9_mode *mode = s5k5e9->mode;
	s64 exposure_max;
	int ret;

	switch (ctrl->id) {
	case V4L2_CID_VBLANK:
		exposure_max = mode->height + ctrl->val -
			       S5K5E9_EXPOSURE_MARGIN;
		__v4l2_ctrl_modify_range(s5k5e9->exposure,
					 s5k5e9->exposure->minimum,
					 exposure_max,
					 s5k5e9->exposure->step,
					 s5k5e9->exposure->default_value);
		break;
	case V4L2_CID_HBLANK:
		break;
	case V4L2_CID_LINK_FREQ:
		break;
	}

	if (!pm_runtime_get_if_active(s5k5e9->dev))
		return 0;

	switch (ctrl->id) {
	case V4L2_CID_EXPOSURE:
		ret = cci_write(s5k5e9->regmap, S5K5E9_REG_EXPOSURE,
				ctrl->val, NULL);
		break;
	case V4L2_CID_ANALOGUE_GAIN:
		ret = cci_write(s5k5e9->regmap, S5K5E9_REG_ANALOG_GAIN,
				ctrl->val, NULL);
		break;
	case V4L2_CID_VBLANK:
		ret = cci_write(s5k5e9->regmap, S5K5E9_REG_VTS,
				ctrl->val + mode->height, NULL);
		break;
	case V4L2_CID_HBLANK:
		ret = cci_write(s5k5e9->regmap, S5K5E9_REG_HTS,
				ctrl->val + mode->width, NULL);
		break;
	default:
		/* Not a hardware register ctrl — never poison the streamon
		 * ctrl walk (r103 lesson, see s5k3p9sx.c). */
		ret = 0;
		break;
	}

	pm_runtime_put(s5k5e9->dev);

	return ret;
}

static const struct v4l2_ctrl_ops s5k5e9_ctrl_ops = {
	.s_ctrl = s5k5e9_set_ctrl,
};

static inline u64 s5k5e9_freq_to_pixel_rate(const u64 freq)
{
	return div_u64(freq * 2 * S5K5E9_DATA_LANES, 10);
}

static int s5k5e9_init_controls(struct s5k5e9 *s5k5e9)
{
	struct v4l2_ctrl_handler *ctrl_hdlr = &s5k5e9->ctrl_handler;
	const struct s5k5e9_mode *mode = s5k5e9->mode;
	s64 pixel_rate, hblank, vblank, exposure_max;
	struct v4l2_ctrl *ctrl;
	u32 orientation = V4L2_CAMERA_ORIENTATION_BACK, rotation = 270;

	v4l2_ctrl_handler_init(ctrl_hdlr, 9);

	s5k5e9->link_freq = v4l2_ctrl_new_int_menu(ctrl_hdlr,
					&s5k5e9_ctrl_ops, V4L2_CID_LINK_FREQ,
					ARRAY_SIZE(s5k5e9_link_freq_menu) - 1,
					mode->link_freq_idx,
					s5k5e9_link_freq_menu);

	pixel_rate = s5k5e9_freq_to_pixel_rate(
			s5k5e9_link_freq_menu[mode->link_freq_idx]);
	s5k5e9->pixel_rate = v4l2_ctrl_new_std(ctrl_hdlr, &s5k5e9_ctrl_ops,
						V4L2_CID_PIXEL_RATE,
						0, pixel_rate, 1, pixel_rate);
	if (s5k5e9->pixel_rate)
		s5k5e9->pixel_rate->flags |= V4L2_CTRL_FLAG_READ_ONLY;

	hblank = mode->hts - mode->width;
	s5k5e9->hblank = v4l2_ctrl_new_std(ctrl_hdlr, &s5k5e9_ctrl_ops,
					   V4L2_CID_HBLANK, hblank,
					   S5K5E9_VTS_MAX - mode->width, 1,
					   hblank);

	vblank = mode->vts - mode->height;
	s5k5e9->vblank = v4l2_ctrl_new_std(ctrl_hdlr, &s5k5e9_ctrl_ops,
					   V4L2_CID_VBLANK, vblank,
					   S5K5E9_VTS_MAX - mode->height,
					   1, vblank);

	exposure_max = mode->vts - S5K5E9_EXPOSURE_MARGIN;
	s5k5e9->exposure = v4l2_ctrl_new_std(ctrl_hdlr, &s5k5e9_ctrl_ops,
					     V4L2_CID_EXPOSURE,
					     S5K5E9_EXPOSURE_MIN,
					     exposure_max,
					     S5K5E9_EXPOSURE_STEP,
					     mode->vts / 2);

	s5k5e9->analog_gain = v4l2_ctrl_new_std(ctrl_hdlr, &s5k5e9_ctrl_ops,
						V4L2_CID_ANALOGUE_GAIN,
						S5K5E9_ANALOG_GAIN_MIN,
						S5K5E9_ANALOG_GAIN_MAX,
						S5K5E9_ANALOG_GAIN_STEP,
						S5K5E9_ANALOG_GAIN_MIN);

	/*
	 * Mounting-info ctrls (GD2/GN5 shape): libcamera's CameraSensor
	 * reads only their defaults — expose read-only with NULL ops.
	 * Rear depth sensor, same yaw180 x roll90 family as GN5/3P9.
	 */
	device_property_read_u32(s5k5e9->dev, "orientation", &orientation);
	device_property_read_u32(s5k5e9->dev, "rotation", &rotation);

	ctrl = v4l2_ctrl_new_std_menu(ctrl_hdlr, NULL,
				      V4L2_CID_CAMERA_ORIENTATION,
				      V4L2_CAMERA_ORIENTATION_EXTERNAL, 0,
				      orientation);
	if (ctrl)
		ctrl->flags |= V4L2_CTRL_FLAG_READ_ONLY;

	ctrl = v4l2_ctrl_new_std(ctrl_hdlr, NULL,
				 V4L2_CID_CAMERA_SENSOR_ROTATION,
				 0, 359, 1, rotation);
	if (ctrl)
		ctrl->flags |= V4L2_CTRL_FLAG_READ_ONLY;

	if (ctrl_hdlr->error)
		return ctrl_hdlr->error;

	s5k5e9->sd.ctrl_handler = ctrl_hdlr;

	return 0;
}

/* Kernel-log register snapshots (GD2 diagnostic shape, 8-bit-aware). */
static void s5k5e9_dbg_state(struct s5k5e9 *s5k5e9, const char *when)
{
	static const struct {
		const char *name;
		unsigned int addr;
	} regs[] = {
		{ "stream",	CCI_REG8(0x0100) },
		{ "sync",	CCI_REG8(0x0101) },
		{ "mipi_fmt",	CCI_REG8(0x0112) },
		{ "mipi_lanes",	CCI_REG8(0x0114) },
		{ "mclk",	CCI_REG16(0x0136) },
		{ "fll",	CCI_REG16(0x0340) },
		{ "llp",	CCI_REG16(0x0342) },
	};
	unsigned int val;
	u64 v64;
	int i;

	for (i = 0; i < ARRAY_SIZE(regs); i++) {
		if (cci_read(s5k5e9->regmap, regs[i].addr, &v64, NULL) == 0) {
			val = (unsigned int)v64;
			dev_info(s5k5e9->dev,
				 "state[%s] %s(0x%04x)=0x%0*x (%u-bit)\n",
				 when, regs[i].name,
				 (unsigned int)CCI_REG_ADDR(regs[i].addr),
				 (int)CCI_REG_WIDTH_BYTES(regs[i].addr) * 2,
				 val,
				 (unsigned int)CCI_REG_WIDTH(regs[i].addr));
		}
	}
}

static int s5k5e9_enable_streams(struct v4l2_subdev *sd,
				 struct v4l2_subdev_state *state, u32 pad,
				 u64 streams_mask)
{
	struct s5k5e9 *s5k5e9 = to_s5k5e9(sd);
	const struct s5k5e9_reg_list *reg_list = &s5k5e9->mode->reg_list;
	int ret;

	ret = pm_runtime_resume_and_get(s5k5e9->dev);
	if (ret)
		return ret;

	/* Vendor init (bin g454, plain direct writes, no delays). */
	cci_multi_reg_write(s5k5e9->regmap, s5k5e9_init_seq,
			    ARRAY_SIZE(s5k5e9_init_seq), &ret);
	if (ret)
		goto error;

	cci_multi_reg_write(s5k5e9->regmap, reg_list->regs,
			    reg_list->num_regs, &ret);
	if (ret)
		goto error;

	ret = __v4l2_ctrl_handler_setup(s5k5e9->sd.ctrl_handler);
	if (ret)
		goto error;

	/* Stock settle gap before the standby->stream transition (see
	 * settle_ms above). */
	msleep(settle_ms);

	/* Stream on: verbatim bin g420 — sync mode FIRST, then 0x0100=1,
	 * both 8-bit. Never merge into one 16-bit write. */
	cci_multi_reg_write(s5k5e9->regmap, s5k5e9_stream_on_seq,
			    ARRAY_SIZE(s5k5e9_stream_on_seq), &ret);
	if (ret)
		goto error;

	if (dbg_state) {
		usleep_range(5 * USEC_PER_MSEC, 6 * USEC_PER_MSEC);
		s5k5e9_dbg_state(s5k5e9, "post-streamon+5ms");
		msleep(2000);
		s5k5e9_dbg_state(s5k5e9, "post-streamon+2s");
	}

	return 0;

error:
	dev_err(s5k5e9->dev, "failed to start streaming: %d\n", ret);
	pm_runtime_put_autosuspend(s5k5e9->dev);

	return ret;
}

static int s5k5e9_disable_streams(struct v4l2_subdev *sd,
				  struct v4l2_subdev_state *state, u32 pad,
				  u64 streams_mask)
{
	struct s5k5e9 *s5k5e9 = to_s5k5e9(sd);
	int ret;

	ret = cci_write(s5k5e9->regmap, S5K5E9_REG_MODE_SELECT,
			S5K5E9_MODE_STANDBY, NULL);
	if (ret)
		dev_err(s5k5e9->dev, "failed to stop streaming: %d\n", ret);

	pm_runtime_put_autosuspend(s5k5e9->dev);

	return ret;
}

static void s5k5e9_update_pad_format(struct s5k5e9 *s5k5e9,
				     const struct s5k5e9_mode *mode,
				     struct v4l2_mbus_framefmt *fmt)
{
	fmt->code = s5k5e9_mbus_format;
	fmt->width = mode->width;
	fmt->height = mode->height;
	fmt->field = V4L2_FIELD_NONE;
	fmt->colorspace = V4L2_COLORSPACE_RAW;
	fmt->ycbcr_enc = V4L2_YCBCR_ENC_DEFAULT;
	fmt->quantization = V4L2_QUANTIZATION_FULL_RANGE;
	fmt->xfer_func = V4L2_XFER_FUNC_NONE;
}

static int s5k5e9_set_pad_format(struct v4l2_subdev *sd,
				 const struct v4l2_subdev_client_info *ci,
				 struct v4l2_subdev_state *state,
				 struct v4l2_subdev_format *fmt)
{
	struct s5k5e9 *s5k5e9 = to_s5k5e9(sd);
	s64 hblank, vblank, exposure_max;
	const struct s5k5e9_mode *mode;
	u64 new_pixel_rate;

	mode = v4l2_find_nearest_size(s5k5e9_supported_modes,
				      ARRAY_SIZE(s5k5e9_supported_modes),
				      width, height,
				      fmt->format.width, fmt->format.height);

	s5k5e9_update_pad_format(s5k5e9, mode, &fmt->format);

	if (fmt->which == V4L2_SUBDEV_FORMAT_TRY) {
		struct v4l2_mbus_framefmt *framefmt;

		framefmt = v4l2_subdev_state_get_format(state, fmt->pad);
		*framefmt = fmt->format;
	} else {
		s5k5e9->mode = mode;
		new_pixel_rate = s5k5e9_freq_to_pixel_rate(
			s5k5e9_link_freq_menu[mode->link_freq_idx]);
		__v4l2_ctrl_modify_range(s5k5e9->pixel_rate, new_pixel_rate,
					 new_pixel_rate, 1, new_pixel_rate);

		hblank = mode->hts - mode->width;
		__v4l2_ctrl_modify_range(s5k5e9->hblank, hblank, hblank, 1,
					 hblank);

		vblank = mode->vts - mode->height;
		__v4l2_ctrl_modify_range(s5k5e9->vblank, vblank,
					 S5K5E9_VTS_MAX - mode->height, 1,
					 vblank);

		exposure_max = mode->vts - S5K5E9_EXPOSURE_MARGIN;
		__v4l2_ctrl_modify_range(s5k5e9->exposure,
					 s5k5e9->exposure->minimum,
					 exposure_max,
					 s5k5e9->exposure->step,
					 s5k5e9->exposure->default_value);
	}

	return 0;
}

static int s5k5e9_enum_mbus_code(struct v4l2_subdev *sd,
				 struct v4l2_subdev_state *state,
				 struct v4l2_subdev_mbus_code_enum *code)
{
	if (code->index)
		return -EINVAL;

	code->code = s5k5e9_mbus_format;

	return 0;
}

static int s5k5e9_enum_frame_size(struct v4l2_subdev *sd,
				  struct v4l2_subdev_state *state,
				  struct v4l2_subdev_frame_size_enum *fse)
{
	if (fse->index >= ARRAY_SIZE(s5k5e9_supported_modes))
		return -EINVAL;

	if (fse->code != s5k5e9_mbus_format)
		return -EINVAL;

	fse->min_width = s5k5e9_supported_modes[fse->index].width;
	fse->max_width = fse->min_width;
	fse->min_height = s5k5e9_supported_modes[fse->index].height;
	fse->max_height = fse->min_height;

	return 0;
}

static int s5k5e9_get_selection(struct v4l2_subdev *sd,
				const struct v4l2_subdev_client_info *ci,
				struct v4l2_subdev_state *state,
				struct v4l2_subdev_selection *sel)
{
	struct s5k5e9 *s5k5e9 = to_s5k5e9(sd);

	if (sel->which != V4L2_SUBDEV_FORMAT_ACTIVE)
		return -EINVAL;

	switch (sel->target) {
	case V4L2_SEL_TGT_CROP:
	case V4L2_SEL_TGT_CROP_BOUNDS:
		sel->r.left = 0;
		sel->r.top = 0;
		sel->r.width = s5k5e9->mode->width;
		sel->r.height = s5k5e9->mode->height;
		return 0;
	default:
		return -EINVAL;
	}
}

static int s5k5e9_init_state(struct v4l2_subdev *sd,
			     struct v4l2_subdev_state *state)
{
	struct s5k5e9 *s5k5e9 = to_s5k5e9(sd);
	struct v4l2_mbus_framefmt *fmt;

	fmt = v4l2_subdev_state_get_format(state, 0);
	s5k5e9_update_pad_format(s5k5e9, &s5k5e9_supported_modes[0], fmt);

	return 0;
}

static const struct v4l2_subdev_video_ops s5k5e9_video_ops = {
	.s_stream = v4l2_subdev_s_stream_helper,
};

static const struct v4l2_subdev_pad_ops s5k5e9_pad_ops = {
	.enum_mbus_code = s5k5e9_enum_mbus_code,
	.enum_frame_size = s5k5e9_enum_frame_size,
	.get_selection = s5k5e9_get_selection,
	.get_fmt = v4l2_subdev_get_fmt,
	.set_fmt = s5k5e9_set_pad_format,
	.enable_streams = s5k5e9_enable_streams,
	.disable_streams = s5k5e9_disable_streams,
};

static const struct v4l2_subdev_ops s5k5e9_subdev_ops = {
	.video = &s5k5e9_video_ops,
	.pad = &s5k5e9_pad_ops,
};

static const struct v4l2_subdev_internal_ops s5k5e9_internal_ops = {
	.init_state = s5k5e9_init_state,
};

static const struct media_entity_operations s5k5e9_subdev_entity_ops = {
	.link_validate = v4l2_subdev_link_validate,
};

/* Diagnostics kept from the GD2 bring-up (see s5kgd2sp03.c). */
static bool keep_power;
module_param(keep_power, bool, 0444);

static bool no_probe;
module_param(no_probe, bool, 0444);

static int s5k5e9_identify_sensor(struct s5k5e9 *s5k5e9)
{
	u64 val;
	int ret, i;

	dev_dbg(s5k5e9->dev, "identify: probing chip id\n");
	for (i = 0; i < 3; i++) {
		ret = cci_read(s5k5e9->regmap, S5K5E9_REG_CHIP_ID, &val, NULL);
		dev_info(s5k5e9->dev,
			 "identify try %d: read 0x0000 -> ret=%d val=%#llx\n",
			 i, ret, ret ? 0 : val);
		if (!ret)
			break;
		usleep_range(50000, 60000);
	}
	if (ret) {
		dev_err(s5k5e9->dev, "failed to read chip id: %d\n", ret);
		return ret;
	}

	if (val != S5K5E9_CHIP_ID) {
		dev_err(s5k5e9->dev, "chip id mismatch: %llx!=%x\n", val,
			S5K5E9_CHIP_ID);
		return -ENODEV;
	}

	return 0;
}

static int s5k5e9_check_hwcfg(struct s5k5e9 *s5k5e9)
{
	struct fwnode_handle *fwnode = dev_fwnode(s5k5e9->dev), *ep;
	struct v4l2_fwnode_endpoint bus_cfg = {
		.bus = {
			.mipi_csi2 = {
				.num_data_lanes = S5K5E9_DATA_LANES,
			},
		},
		.bus_type = V4L2_MBUS_CSI2_DPHY,
	};
	unsigned long freq_bitmap;
	int ret;

	if (!fwnode)
		return -ENODEV;

	ep = fwnode_graph_get_next_endpoint(fwnode, NULL);
	if (!ep)
		return -EINVAL;

	ret = v4l2_fwnode_endpoint_alloc_parse(ep, &bus_cfg);
	fwnode_handle_put(ep);
	if (ret)
		return ret;

	if (bus_cfg.bus.mipi_csi2.num_data_lanes != S5K5E9_DATA_LANES) {
		dev_err(s5k5e9->dev, "Invalid number of data lanes: %u\n",
			bus_cfg.bus.mipi_csi2.num_data_lanes);
		ret = -EINVAL;
		goto endpoint_free;
	}

	ret = v4l2_link_freq_to_bitmap(s5k5e9->dev,
				       bus_cfg.link_frequencies,
				       bus_cfg.nr_of_link_frequencies,
				       s5k5e9_link_freq_menu,
				       ARRAY_SIZE(s5k5e9_link_freq_menu),
				       &freq_bitmap);

endpoint_free:
	v4l2_fwnode_endpoint_free(&bus_cfg);

	return ret;
}

static int s5k5e9_power_on(struct device *dev)
{
	struct v4l2_subdev *sd = dev_get_drvdata(dev);
	struct s5k5e9 *s5k5e9 = to_s5k5e9(sd);
	int ret;

	/*
	 * Stock bin powerSetting: rst-low 1ms -> vio 1ms -> vdig 1ms ->
	 * vana -> mclk 19.2MHz 10ms -> rst-high 18ms. Same shape as GD2
	 * (proven mainline order: clock then reset release); i2c settle
	 * waits out the vendor 18ms with margin.
	 */
	ret = regulator_enable(s5k5e9->vddio);
	if (ret)
		return ret;

	ret = regulator_enable(s5k5e9->vddd);
	if (ret)
		goto disable_vddio;

	ret = regulator_enable(s5k5e9->vdda);
	if (ret)
		goto disable_vddd;

	usleep_range(5000, 6000);

	ret = clk_prepare_enable(s5k5e9->mclk);
	if (ret)
		goto disable_vdda;

	gpiod_set_value_cansleep(s5k5e9->reset_gpio, 0);
	usleep_range(20000, 25000);

	return 0;

disable_vdda:
	regulator_disable(s5k5e9->vdda);
disable_vddd:
	regulator_disable(s5k5e9->vddd);
disable_vddio:
	regulator_disable(s5k5e9->vddio);

	return ret;
}

static int s5k5e9_power_off(struct device *dev)
{
	struct v4l2_subdev *sd = dev_get_drvdata(dev);
	struct s5k5e9 *s5k5e9 = to_s5k5e9(sd);

	gpiod_set_value_cansleep(s5k5e9->reset_gpio, 1);

	clk_disable_unprepare(s5k5e9->mclk);

	regulator_disable(s5k5e9->vdda);
	regulator_disable(s5k5e9->vddd);
	regulator_disable(s5k5e9->vddio);

	return 0;
}

static int s5k5e9_probe(struct i2c_client *client)
{
	struct s5k5e9 *s5k5e9;
	unsigned long freq;
	int ret;

	s5k5e9 = devm_kzalloc(&client->dev, sizeof(*s5k5e9), GFP_KERNEL);
	if (!s5k5e9)
		return -ENOMEM;

	s5k5e9->dev = &client->dev;
	v4l2_i2c_subdev_init(&s5k5e9->sd, client, &s5k5e9_subdev_ops);

	s5k5e9->regmap = devm_cci_regmap_init_i2c(client, 16);
	if (IS_ERR(s5k5e9->regmap))
		return dev_err_probe(s5k5e9->dev, PTR_ERR(s5k5e9->regmap),
				     "failed to init CCI\n");

	s5k5e9->mclk = devm_v4l2_sensor_clk_get(s5k5e9->dev, NULL);
	if (IS_ERR(s5k5e9->mclk))
		return dev_err_probe(s5k5e9->dev, PTR_ERR(s5k5e9->mclk),
				     "failed to get MCLK clock\n");

	freq = clk_get_rate(s5k5e9->mclk);
	if (freq != S5K5E9_MCLK_FREQ_19MHZ)
		return dev_err_probe(s5k5e9->dev, -EINVAL,
				     "MCLK clock frequency %lu is not supported\n",
				     freq);

	ret = s5k5e9_check_hwcfg(s5k5e9);
	if (ret)
		return dev_err_probe(s5k5e9->dev, ret,
				     "failed to check HW configuration\n");

	s5k5e9->reset_gpio = devm_gpiod_get_optional(s5k5e9->dev, "reset",
						     GPIOD_OUT_HIGH);
	if (IS_ERR(s5k5e9->reset_gpio))
		return dev_err_probe(s5k5e9->dev,
				     PTR_ERR(s5k5e9->reset_gpio),
				     "cannot get reset GPIO\n");

	s5k5e9->vdda = devm_regulator_get_optional(s5k5e9->dev, "vdda");
	if (IS_ERR(s5k5e9->vdda))
		return dev_err_probe(s5k5e9->dev, PTR_ERR(s5k5e9->vdda),
				     "cannot get vdda regulator\n");

	s5k5e9->vddd = devm_regulator_get_optional(s5k5e9->dev, "vddd");
	if (IS_ERR(s5k5e9->vddd))
		return dev_err_probe(s5k5e9->dev, PTR_ERR(s5k5e9->vddd),
				     "cannot get vddd regulator\n");

	s5k5e9->vddio = devm_regulator_get_optional(s5k5e9->dev, "vddio");
	if (IS_ERR(s5k5e9->vddio))
		return dev_err_probe(s5k5e9->dev, PTR_ERR(s5k5e9->vddio),
				     "cannot get vddio regulator\n");

	/* The sensor must be powered on to read the CHIP_ID register */
	ret = s5k5e9_power_on(s5k5e9->dev);
	if (ret)
		return ret;

	if (!no_probe) {
		ret = s5k5e9_identify_sensor(s5k5e9);
		if (ret) {
			dev_err_probe(s5k5e9->dev, ret, "failed to find sensor\n");
			goto power_off;
		}
	} else {
		dev_err(s5k5e9->dev,
			"no_probe=1: skipping chip-id, holding full power state\n");
	}

	s5k5e9->mode = &s5k5e9_supported_modes[0];
	ret = s5k5e9_init_controls(s5k5e9);
	if (ret) {
		dev_err_probe(s5k5e9->dev, ret, "failed to init controls\n");
		goto power_off;
	}

	s5k5e9->sd.state_lock = s5k5e9->ctrl_handler.lock;
	s5k5e9->sd.internal_ops = &s5k5e9_internal_ops;
	s5k5e9->sd.flags |= V4L2_SUBDEV_FL_HAS_DEVNODE;
	s5k5e9->sd.entity.ops = &s5k5e9_subdev_entity_ops;
	s5k5e9->sd.entity.function = MEDIA_ENT_F_CAM_SENSOR;
	s5k5e9->pad.flags = MEDIA_PAD_FL_SOURCE;

	ret = media_entity_pads_init(&s5k5e9->sd.entity, 1, &s5k5e9->pad);
	if (ret) {
		dev_err_probe(s5k5e9->dev, ret,
			      "failed to init media entity pads\n");
		goto v4l2_ctrl_handler_free;
	}

	ret = v4l2_subdev_init_finalize(&s5k5e9->sd);
	if (ret < 0) {
		dev_err_probe(s5k5e9->dev, ret,
			      "failed to init v4l2 subdev\n");
		goto media_entity_cleanup;
	}

	pm_runtime_set_active(s5k5e9->dev);
	pm_runtime_enable(s5k5e9->dev);

	ret = v4l2_async_register_subdev_sensor(&s5k5e9->sd);
	if (ret < 0) {
		dev_err_probe(s5k5e9->dev, ret,
			      "failed to register V4L2 subdev\n");
		goto subdev_cleanup;
	}

	pm_runtime_set_autosuspend_delay(s5k5e9->dev,
					 no_probe ? -1 : 1000);
	pm_runtime_use_autosuspend(s5k5e9->dev);
	pm_runtime_idle(s5k5e9->dev);

	return 0;

subdev_cleanup:
	v4l2_subdev_cleanup(&s5k5e9->sd);
	pm_runtime_disable(s5k5e9->dev);
	pm_runtime_set_suspended(s5k5e9->dev);

media_entity_cleanup:
	media_entity_cleanup(&s5k5e9->sd.entity);

v4l2_ctrl_handler_free:
	v4l2_ctrl_handler_free(s5k5e9->sd.ctrl_handler);

power_off:
	if (!keep_power)
		s5k5e9_power_off(s5k5e9->dev);
	else
		dev_err(s5k5e9->dev,
			"keep_power=1: rails/MCLK left ON for i2cdetect diagnostics\n");

	return ret;
}

static void s5k5e9_remove(struct i2c_client *client)
{
	struct v4l2_subdev *sd = i2c_get_clientdata(client);
	struct s5k5e9 *s5k5e9 = to_s5k5e9(sd);

	v4l2_async_unregister_subdev(sd);
	v4l2_subdev_cleanup(sd);
	media_entity_cleanup(&sd->entity);
	v4l2_ctrl_handler_free(sd->ctrl_handler);
	pm_runtime_disable(s5k5e9->dev);

	if (!pm_runtime_status_suspended(s5k5e9->dev)) {
		s5k5e9_power_off(s5k5e9->dev);
		pm_runtime_set_suspended(s5k5e9->dev);
	}
}

static const struct dev_pm_ops s5k5e9_pm_ops = {
	SET_RUNTIME_PM_OPS(s5k5e9_power_off, s5k5e9_power_on, NULL)
};

static const struct of_device_id s5k5e9_of_match[] = {
	{ .compatible = "samsung,s5k5e9yx04" },
	{ /* sentinel */ }
};
MODULE_DEVICE_TABLE(of, s5k5e9_of_match);

static struct i2c_driver s5k5e9_i2c_driver = {
	.driver = {
		.name = "s5k5e9yx04",
		.pm = &s5k5e9_pm_ops,
		.of_match_table = s5k5e9_of_match,
	},
	.probe = s5k5e9_probe,
	.remove = s5k5e9_remove,
};

module_i2c_driver(s5k5e9_i2c_driver);

MODULE_AUTHOR("Nura Meizu 20 porting crew");
MODULE_DESCRIPTION("Samsung S5K5E9YX04 image sensor driver");
MODULE_LICENSE("GPL");
