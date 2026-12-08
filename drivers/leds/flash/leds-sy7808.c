// SPDX-License-Identifier: GPL-2.0-or-later
/*
 * Silergy SY7808 flash LED driver.
 *
 * Bring-up provenance (Meizu 20 m2381 dual ring-flash, 2026-11-27): register
 * map, mode bits and current-code formulas were reverse-engineered from the
 * stock camera.ko (si,sy7808 functions, symbols unstripped):
 *   init (first claim):    01<-00, 0a<-0f, 03/04/05/06/07/08<-00
 *   torch enable:          01 |= 0x0C | channels        (bit2 torch + bit3 rail)
 *   flash enable:          01 |= 0x08 | channels + strobe arm 05 |= 0x80
 *   disable:               01 &= ~channels; 05 &= ~0x80; full off -> 01<-00
 *   torch current code:    clamp(mA*100/1758, 1..60) - 1  -> 06/07/08
 *   flash current code:    clamp(mA*1000/35175, 1..30) - 1 -> 03/04
 *   channels:              bit0 = LED1, bit1 = LED2
 * Board truth (stock FDT): two chips at i2c hubs 3 and 2, addr 0x63, LED
 * current is supplied by the chip-internal boost (the "anode mystery" of the
 * S2 ring flash: no PMIC rail carries it). Chip enable = tlmm gpio49 (stock
 * qcom,camera-flash0/1/2 FLASH_STROBE line, shared by both chips; stock pins
 * cam_flash_rear_active = output-high from probe onward — without it the
 * chips hold on I2C, verified 2026-11-27: 0x63 NACK on both hub buses while
 * pm8008/retimer on the same buses ACK fine). The line is optional in the
 * driver: first probed chip claims it, the second relies on it already
 * being high (probe deferral bridges any order gap).
 * SAFETY: gpio49's exact on-chip function (EN vs FLEN strobe input) is not
 * pinned by RE — raising it may trigger a flash burst on hardware strobe
 * designs. Point-on tests run with the user present only.
 *
 * Software-strobe timeout like stock camx (duration-ms 400): the chip has no
 * duration register; the driver arms 0x05 bit7 and schedules auto-off.
 */

#include <linux/delay.h>
#include <linux/gpio/consumer.h>
#include <linux/hrtimer.h>
#include <linux/i2c.h>
#include <linux/ktime.h>
#include <linux/led-class-flash.h>
#include <linux/leds.h>
#include <linux/math.h>
#include <linux/math64.h>
#include <linux/module.h>
#include <linux/mutex.h>
#include <linux/regmap.h>
#include <linux/slab.h>
#include <linux/sysfs.h>
#include <linux/workqueue.h>

#define SY7808_REG_ENABLE		0x01
#define SY7808_REG_FLASH_I_LED1		0x03
#define SY7808_REG_FLASH_I_LED2		0x04
#define SY7808_REG_STROBE		0x05
#define SY7808_REG_TORCH_I_LED1		0x06
#define SY7808_REG_TORCH_I_LED2		0x07
#define SY7808_REG_TORCH_I_JOINT	0x08
#define SY7808_REG_CFG			0x0a

/* mode field bits[3:2] — r150 user-space i2c matrix arbitration (live):
 * 0x8 = torch, 0xC = flash.  The 133-round REA verdict ("torch = 0xC,
 * flash = 0x8") was INVERTED: mode 0xC written without 0x05 bit7 is
 * auto-cleared by the chip (flash mode requires the third-sink arm),
 * and 0xC + bit7 (r150 first patch) = flash armed waiting for the
 * strobe line => everything dark.  m2391 stock source agrees
 * (enable(): mode==2 -> |=8, else |=12). */
#define SY7808_MODE_FLASH		(BIT(2) | BIT(3))
#define SY7808_MODE_TORCH		BIT(3)
#define SY7808_MODE_MASK		(BIT(2) | BIT(3))
#define SY7808_CH_MASK			GENMASK(1, 0)
#define SY7808_CH_ALL			SY7808_CH_MASK

/* 0x05 is dual-field (m2391 stock source + live 6/6-arbitrated):
 * bit7 = third-sink (LED3) enable — stock enable() channels&4 path
 * sets it in BOTH torch and flash; bits[6:0] = LED3 current in
 * torch-granularity code (torch currents for LED1/2 live in
 * 0x06/07/08, "JOINT" = LED3 torch code). */
#define SY7808_LED3_EN			BIT(7)
#define SY7808_FLASH_I_LED3_MASK	GENMASK(6, 0)

#define SY7808_TORCH_STEPS_MAX		60
#define SY7808_FLASH_STEPS_MAX		30

/* code = clamp(level_mA*100/1758, 1..60) - 1  => 1 code step ~ 17.58 mA */
#define SY7808_TORCH_STEP_UA		17580U
/* code = clamp(level_mA*1000/35175, 1..30) - 1 => 1 code step ~ 35.175 mA */
#define SY7808_FLASH_STEP_UA		35175U

#define SY7808_TIMEOUT_DEFAULT_MS	400U
#define SY7808_TIMEOUT_MAX_MS		1000U

#define SY7808_RAMP_MAX_MS		10000U
#define SY7808_RAMP_MIN_STEP_NS		(1U * NSEC_PER_MSEC)

struct sy7808 {
	struct device *dev;
	struct regmap *regmap;
	struct mutex mutex;

	struct gpio_desc *enable_gpio;
	struct led_classdev_flash fled;
	struct delayed_work strobe_off_work;
	struct hrtimer ramp_timer;
	struct work_struct ramp_work;
	u32 strobe_timeout_ms;
	u32 flash_max_ua;
	u32 torch_max_ua;
	u32 ramp_ms;
	u64 ramp_start_ns;
	u64 ramp_duration_ns;
	u8 cur_brightness;
	u8 ramp_start;
	u8 ramp_target;
	bool ramp_active;
	bool strobe_active;
};

static struct sy7808 *flcdev_to_sy7808(struct led_classdev_flash *fled)
{
	return container_of(fled, struct sy7808, fled);
}

static const struct regmap_config sy7808_regmap_config = {
	.reg_bits = 8,
	.val_bits = 8,
	.max_register = SY7808_REG_CFG,
};

/* ---- stock init sequence (RE: sy7808_init first-claim branch) ---- */
static int sy7808_chip_init(struct sy7808 *chip)
{
	static const struct {
		u8 reg;
		u8 val;
	} seq[] = {
		{ SY7808_REG_ENABLE, 0x00 },
		{ SY7808_REG_CFG, 0x0f },
		{ SY7808_REG_FLASH_I_LED1, 0x00 },
		{ SY7808_REG_FLASH_I_LED2, 0x00 },
		{ SY7808_REG_STROBE, 0x00 },
		{ SY7808_REG_TORCH_I_LED1, 0x00 },
		{ SY7808_REG_TORCH_I_LED2, 0x00 },
		{ SY7808_REG_TORCH_I_JOINT, 0x00 },
	};
	int i, ret;

	for (i = 0; i < ARRAY_SIZE(seq); i++) {
		ret = regmap_write(chip->regmap, seq[i].reg, seq[i].val);
		if (ret)
			return ret;
	}
	return 0;
}

static int sy7808_apply_torch_locked(struct sy7808 *chip, u8 brightness)
{
	/* code = clamp(level, 1..60) - 1, brightness 0 = off */
	u8 code = brightness ?
		  clamp_t(unsigned int, brightness, 1U, SY7808_TORCH_STEPS_MAX) - 1 : 0;
	int ret;

	if (brightness) {
		ret = regmap_write(chip->regmap, SY7808_REG_TORCH_I_LED1, code);
		if (ret)
			return ret;
		ret = regmap_write(chip->regmap, SY7808_REG_TORCH_I_LED2, code);
		if (ret)
			return ret;
		ret = regmap_write(chip->regmap, SY7808_REG_TORCH_I_JOINT, code);
		if (ret)
			return ret;

		if (!chip->cur_brightness) {
			ret = regmap_update_bits(chip->regmap, SY7808_REG_ENABLE,
						 SY7808_MODE_MASK | SY7808_CH_MASK,
						 SY7808_MODE_TORCH | SY7808_CH_ALL);
			if (ret)
				return ret;
		}
		/* stock enable() channels&4 form (live 6/6 verdict):
		 * third sink = 0x05 bit7 + torch code in 0x05[6:0] */
		ret = regmap_write(chip->regmap, SY7808_REG_STROBE,
				   SY7808_LED3_EN | code);
		if (ret)
			return ret;
	} else {
		ret = regmap_update_bits(chip->regmap, SY7808_REG_ENABLE,
					 SY7808_MODE_MASK | SY7808_CH_MASK, 0);
		if (ret)
			return ret;
		ret = regmap_write(chip->regmap, SY7808_REG_STROBE, 0);
		if (ret)
			return ret;
		ret = regmap_write(chip->regmap, SY7808_REG_TORCH_I_LED1, 0);
		if (ret)
			return ret;
		ret = regmap_write(chip->regmap, SY7808_REG_TORCH_I_LED2, 0);
		if (ret)
			return ret;
		ret = regmap_write(chip->regmap, SY7808_REG_TORCH_I_JOINT, 0);
		if (ret)
			return ret;
	}

	chip->cur_brightness = brightness;
	dev_dbg(chip->dev, "torch: brightness=%u code=%u\n", brightness, code);
	return 0;
}

static enum hrtimer_restart sy7808_ramp_timer_fn(struct hrtimer *timer)
{
	struct sy7808 *chip = container_of(timer, struct sy7808, ramp_timer);

	queue_work(system_highpri_wq, &chip->ramp_work);
	return HRTIMER_NORESTART;
}

static void sy7808_ramp_work_fn(struct work_struct *work)
{
	struct sy7808 *chip = container_of(work, struct sy7808, ramp_work);
	unsigned int total_steps, intervals, cur_done, done_steps;
	u64 elapsed, next_step_ns, delay_ns;
	u8 next;
	int ret;

	mutex_lock(&chip->mutex);

	if (!chip->ramp_active || chip->strobe_active)
		goto unlock;

	total_steps = abs((int)chip->ramp_target - (int)chip->ramp_start);
	if (total_steps < 2 || chip->cur_brightness == chip->ramp_target) {
		chip->ramp_active = false;
		goto unlock;
	}

	intervals = total_steps - 1;
	cur_done = abs((int)chip->cur_brightness - (int)chip->ramp_start);
	elapsed = ktime_get_ns() - chip->ramp_start_ns;

	if (elapsed >= chip->ramp_duration_ns) {
		done_steps = total_steps;
	} else {
		done_steps = 1U + (unsigned int)div64_u64(elapsed * intervals,
							  chip->ramp_duration_ns);
		if (done_steps <= cur_done)
			done_steps = cur_done + 1;
		if (done_steps > total_steps)
			done_steps = total_steps;
	}

	if (chip->ramp_target > chip->ramp_start)
		next = chip->ramp_start + done_steps;
	else
		next = chip->ramp_start - done_steps;

	ret = sy7808_apply_torch_locked(chip, next);
	if (ret) {
		dev_err(chip->dev, "ramp step to %u failed: %d\n", next, ret);
		chip->ramp_active = false;
		goto unlock;
	}

	if (chip->cur_brightness == chip->ramp_target) {
		chip->ramp_active = false;
		goto unlock;
	}

	/* Schedule exact next step based on wall clock; zero timer when idle. */
	elapsed = ktime_get_ns() - chip->ramp_start_ns;
	next_step_ns = div64_u64((u64)done_steps * chip->ramp_duration_ns, intervals);
	if (next_step_ns > elapsed)
		delay_ns = max_t(u64, next_step_ns - elapsed, SY7808_RAMP_MIN_STEP_NS);
	else
		delay_ns = SY7808_RAMP_MIN_STEP_NS;

	hrtimer_start(&chip->ramp_timer, ns_to_ktime(delay_ns), HRTIMER_MODE_REL);

unlock:
	mutex_unlock(&chip->mutex);
}

static int sy7808_torch_brightness_set(struct led_classdev *lcdev,
				       enum led_brightness brightness)
{
	struct led_classdev_flash *fled = lcdev_to_flcdev(lcdev);
	struct sy7808 *chip = flcdev_to_sy7808(fled);
	unsigned int total_steps;
	u8 first;
	u64 delay_ns;
	int ret;

	mutex_lock(&chip->mutex);

	if (chip->strobe_active) {
		dev_warn(chip->dev, "torch rejected: strobe active\n");
		ret = -EBUSY;
		goto unlock;
	}

	if (brightness > lcdev->max_brightness) {
		ret = -EINVAL;
		goto unlock;
	}

	chip->ramp_active = false;
	hrtimer_cancel(&chip->ramp_timer);

	total_steps = abs((int)brightness - (int)chip->cur_brightness);
	if (!chip->ramp_ms || total_steps < 2) {
		ret = sy7808_apply_torch_locked(chip, brightness);
		goto unlock;
	}

	chip->ramp_start = chip->cur_brightness;
	chip->ramp_target = brightness;
	chip->ramp_start_ns = ktime_get_ns();
	chip->ramp_duration_ns = (u64)chip->ramp_ms * NSEC_PER_MSEC;

	first = (brightness > chip->ramp_start) ?
		chip->ramp_start + 1 : chip->ramp_start - 1;
	ret = sy7808_apply_torch_locked(chip, first);
	if (ret)
		goto unlock;

	chip->ramp_active = true;
	delay_ns = max_t(u64, div64_u64(chip->ramp_duration_ns, total_steps - 1),
			 SY7808_RAMP_MIN_STEP_NS);
	hrtimer_start(&chip->ramp_timer, ns_to_ktime(delay_ns), HRTIMER_MODE_REL);

unlock:
	mutex_unlock(&chip->mutex);
	return ret;
}

static int sy7808_flash_brightness_set(struct led_classdev_flash *fled, u32 brightness)
{
	struct sy7808 *chip = flcdev_to_sy7808(fled);
	struct led_flash_setting *s = &fled->brightness;
	unsigned int level_ua = (brightness - s->min) * SY7808_FLASH_STEP_UA;
	u8 code;
	int ret;

	code = clamp(level_ua / SY7808_FLASH_STEP_UA, 1U, SY7808_FLASH_STEPS_MAX) - 1;

	mutex_lock(&chip->mutex);
	ret = regmap_write(chip->regmap, SY7808_REG_FLASH_I_LED1, code);
	if (!ret)
		ret = regmap_write(chip->regmap, SY7808_REG_FLASH_I_LED2, code);
	if (!ret)
		/* stock set_duty flash branch: 0x05[6:0] = LED3 flash current,
		 * torch-granularity 60-step code (bit7 armed later in strobe_set) */
		ret = regmap_update_bits(chip->regmap, SY7808_REG_STROBE,
					 SY7808_FLASH_I_LED3_MASK,
					 clamp(level_ua / SY7808_TORCH_STEP_UA,
					       1U, SY7808_TORCH_STEPS_MAX) - 1);
	mutex_unlock(&chip->mutex);

	return ret;
}

static void sy7808_strobe_off_work(struct work_struct *w)
{
	struct delayed_work *dw = to_delayed_work(w);
	struct sy7808 *chip = container_of(dw, struct sy7808, strobe_off_work);
	int ret;

	mutex_lock(&chip->mutex);
	ret = regmap_update_bits(chip->regmap, SY7808_REG_ENABLE,
				 SY7808_MODE_MASK | SY7808_CH_MASK, 0);
	if (!ret)
		ret = regmap_update_bits(chip->regmap, SY7808_REG_STROBE,
					 SY7808_LED3_EN, 0);
	chip->strobe_active = false;
	mutex_unlock(&chip->mutex);

	if (ret)
		dev_err(chip->dev, "strobe auto-off failed: %d\n", ret);
}

static int sy7808_strobe_set(struct led_classdev_flash *fled, bool state)
{
	struct sy7808 *chip = flcdev_to_sy7808(fled);
	int ret;

	mutex_lock(&chip->mutex);

	if (state) {
		chip->ramp_active = false;
		hrtimer_cancel(&chip->ramp_timer);
		chip->cur_brightness = 0;

		/* stock enable order: third-sink arm (0x05 bit7) first, then
		 * flash mode + channels in 01 (flash auto-clears without bit7) */
		ret = regmap_update_bits(chip->regmap, SY7808_REG_STROBE,
					 SY7808_LED3_EN, SY7808_LED3_EN);
		if (ret)
			goto unlock;
		ret = regmap_update_bits(chip->regmap, SY7808_REG_ENABLE,
					 SY7808_MODE_MASK | SY7808_CH_MASK,
					 SY7808_MODE_FLASH | SY7808_CH_ALL);
		if (ret)
			goto unlock;

		chip->strobe_active = true;
		schedule_delayed_work(&chip->strobe_off_work,
				      msecs_to_jiffies(chip->strobe_timeout_ms));
	} else {
		cancel_delayed_work_sync(&chip->strobe_off_work);
		ret = regmap_update_bits(chip->regmap, SY7808_REG_ENABLE,
					 SY7808_MODE_MASK | SY7808_CH_MASK, 0);
		if (!ret)
			ret = regmap_update_bits(chip->regmap, SY7808_REG_STROBE,
						 SY7808_LED3_EN, 0);
		chip->strobe_active = false;
	}

unlock:
	mutex_unlock(&chip->mutex);
	return ret;
}

static int sy7808_strobe_get(struct led_classdev_flash *fled, bool *state)
{
	struct sy7808 *chip = flcdev_to_sy7808(fled);

	mutex_lock(&chip->mutex);
	*state = chip->strobe_active;
	mutex_unlock(&chip->mutex);

	return 0;
}

static int sy7808_timeout_set(struct led_classdev_flash *fled, u32 timeout)
{
	struct sy7808 *chip = flcdev_to_sy7808(fled);
	struct led_flash_setting *s = &fled->timeout;

	chip->strobe_timeout_ms = timeout / USEC_PER_MSEC;
	s->val = chip->strobe_timeout_ms * USEC_PER_MSEC;

	return 0;
}

static const struct led_flash_ops sy7808_flash_ops = {
	.flash_brightness_set = sy7808_flash_brightness_set,
	.strobe_set = sy7808_strobe_set,
	.strobe_get = sy7808_strobe_get,
	.timeout_set = sy7808_timeout_set,
};

static void sy7808_init_flash_settings(struct sy7808 *chip)
{
	struct led_flash_setting *s;

	s = &chip->fled.brightness;
	s->min = 1;
	s->max = clamp(chip->flash_max_ua / SY7808_FLASH_STEP_UA, 1U,
		       SY7808_FLASH_STEPS_MAX);
	s->step = 1;
	s->val = s->min;

	s = &chip->fled.timeout;
	s->min = 32000;
	s->max = chip->strobe_timeout_ms * USEC_PER_MSEC;
	s->step = 1000;
	s->val = s->max;
}

static ssize_t ramp_ms_show(struct device *dev,
			    struct device_attribute *attr, char *buf)
{
	struct led_classdev *lcdev = dev_get_drvdata(dev);
	struct sy7808 *chip = flcdev_to_sy7808(lcdev_to_flcdev(lcdev));
	u32 val;

	mutex_lock(&chip->mutex);
	val = chip->ramp_ms;
	mutex_unlock(&chip->mutex);

	return sysfs_emit(buf, "%u\n", val);
}

static ssize_t ramp_ms_store(struct device *dev,
			     struct device_attribute *attr,
			     const char *buf, size_t size)
{
	struct led_classdev *lcdev = dev_get_drvdata(dev);
	struct sy7808 *chip = flcdev_to_sy7808(lcdev_to_flcdev(lcdev));
	u32 val;
	int ret;

	ret = kstrtou32(buf, 10, &val);
	if (ret)
		return ret;
	if (val > SY7808_RAMP_MAX_MS)
		return -EINVAL;

	mutex_lock(&chip->mutex);
	chip->ramp_ms = val;
	if (!val && chip->ramp_active) {
		chip->ramp_active = false;
		hrtimer_cancel(&chip->ramp_timer);
		if (!chip->strobe_active)
			sy7808_apply_torch_locked(chip, chip->ramp_target);
	}
	mutex_unlock(&chip->mutex);

	return size;
}
static DEVICE_ATTR_RW(ramp_ms);

static struct attribute *sy7808_ramp_attrs[] = {
	&dev_attr_ramp_ms.attr,
	NULL,
};

static const struct attribute_group sy7808_ramp_group = {
	.attrs = sy7808_ramp_attrs,
};

static void sy7808_devm_stop(void *data)
{
	struct sy7808 *chip = data;

	mutex_lock(&chip->mutex);
	chip->ramp_active = false;
	mutex_unlock(&chip->mutex);

	hrtimer_cancel(&chip->ramp_timer);
	cancel_work_sync(&chip->ramp_work);
	hrtimer_cancel(&chip->ramp_timer);
	cancel_delayed_work_sync(&chip->strobe_off_work);

	/* full off like stock disable tail */
	regmap_write(chip->regmap, SY7808_REG_ENABLE, 0x00);
	regmap_write(chip->regmap, SY7808_REG_STROBE, 0x00);
}

static void sy7808_devm_remove_ramp_group(void *data)
{
	struct sy7808 *chip = data;

	sysfs_remove_group(&chip->fled.led_cdev.dev->kobj, &sy7808_ramp_group);
}

static int sy7808_probe(struct i2c_client *client)
{
	struct device *dev = &client->dev;
	struct led_init_data init_data = {};
	struct fwnode_handle *child;
	struct sy7808 *chip;
	int ret;

	child = device_get_next_child_node(dev, NULL);
	if (!child)
		return dev_err_probe(dev, -EINVAL, "No LED node\n");

	chip = devm_kzalloc(dev, sizeof(*chip), GFP_KERNEL);
	if (!chip) {
		fwnode_handle_put(child);
		return -ENOMEM;
	}

	chip->dev = dev;
	mutex_init(&chip->mutex);
	INIT_DELAYED_WORK(&chip->strobe_off_work, sy7808_strobe_off_work);
	INIT_WORK(&chip->ramp_work, sy7808_ramp_work_fn);
	hrtimer_setup(&chip->ramp_timer, sy7808_ramp_timer_fn,
		      CLOCK_MONOTONIC, HRTIMER_MODE_REL);

	chip->flash_max_ua = 1000000;
	chip->torch_max_ua = 300000;
	chip->strobe_timeout_ms = SY7808_TIMEOUT_DEFAULT_MS;
	device_property_read_u32(dev, "flash-max-microamp", &chip->flash_max_ua);
	device_property_read_u32(dev, "led-max-microamp", &chip->torch_max_ua);
	/* timeout limit: prefer the led child's flash-max-timeout-ms */
	fwnode_property_read_u32(child, "flash-max-timeout-ms",
				 &chip->strobe_timeout_ms);
	chip->strobe_timeout_ms = min(chip->strobe_timeout_ms, SY7808_TIMEOUT_MAX_MS);

	chip->regmap = devm_regmap_init_i2c(client, &sy7808_regmap_config);
	if (IS_ERR(chip->regmap)) {
		fwnode_handle_put(child);
		return dev_err_probe(dev, PTR_ERR(chip->regmap),
				     "Failed to allocate register map\n");
	}

	/* shared EN line (stock FLASH_STROBE gpio49): first probed chip
	 * claims and raises it; the second finds it already high. */
	chip->enable_gpio = devm_gpiod_get_optional(dev, "enable", GPIOD_OUT_HIGH);
	ret = PTR_ERR_OR_ZERO(chip->enable_gpio);
	if (ret) {
		fwnode_handle_put(child);
		return dev_err_probe(dev, ret, "Failed to request enable gpio\n");
	}
	if (chip->enable_gpio)
		usleep_range(200, 300);

	ret = sy7808_chip_init(chip);
	if (ret) {
		fwnode_handle_put(child);
		return dev_err_probe(dev, ret, "Chip init failed\n");
	}

	ret = devm_add_action_or_reset(dev, sy7808_devm_stop, chip);
	if (ret) {
		fwnode_handle_put(child);
		return ret;
	}

	chip->fled.led_cdev.max_brightness =
		clamp(chip->torch_max_ua / SY7808_TORCH_STEP_UA, 1U,
		      SY7808_TORCH_STEPS_MAX);
	chip->fled.led_cdev.brightness_set_blocking = sy7808_torch_brightness_set;
	chip->fled.led_cdev.flags |= LED_DEV_CAP_FLASH;
	chip->fled.ops = &sy7808_flash_ops;
	sy7808_init_flash_settings(chip);

	init_data.fwnode = child;
	ret = devm_led_classdev_flash_register_ext(dev, &chip->fled, &init_data);
	fwnode_handle_put(child);
	if (ret)
		return dev_err_probe(dev, ret, "Couldn't register flash led\n");

	ret = sysfs_create_group(&chip->fled.led_cdev.dev->kobj, &sy7808_ramp_group);
	if (ret)
		return dev_err_probe(dev, ret, "Couldn't create ramp_ms sysfs\n");

	ret = devm_add_action_or_reset(dev, sy7808_devm_remove_ramp_group, chip);
	if (ret)
		return ret;

	i2c_set_clientdata(client, chip);
	dev_info(dev, "SY7808 flash led registered (torch max %u, flash max %u steps)\n",
		 chip->fled.led_cdev.max_brightness, chip->fled.brightness.max);

	return 0;
}

static const struct of_device_id sy7808_leds_match[] = {
	{ .compatible = "silergy,sy7808" },
	{ .compatible = "si,sy7808" },
	{}
};
MODULE_DEVICE_TABLE(of, sy7808_leds_match);

static struct i2c_driver sy7808_driver = {
	.driver = {
		.name = "sy7808",
		.of_match_table = sy7808_leds_match,
	},
	.probe = sy7808_probe,
};
module_i2c_driver(sy7808_driver);

MODULE_AUTHOR("nura-meizu-m2381");
MODULE_DESCRIPTION("Silergy SY7808 flash LED driver");
MODULE_LICENSE("GPL");
