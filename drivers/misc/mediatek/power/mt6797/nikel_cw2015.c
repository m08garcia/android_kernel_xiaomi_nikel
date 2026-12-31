/*
 * nikel (Xiaomi Redmi Note 4 MTK): CellWise CW2015 fuel gauge.
 *
 * Stock binds the CW2015 at I2C bus 1, address 0x62 through the DT node
 * "mediatek,chargepump" (driver name "CW2015"). The gauge is powered by the
 * battery itself, so it keeps the battery profile and its running state that
 * stock loaded into it. This driver normally only READS:
 *   0x00 VERSION, 0x02/0x03 VCELL, 0x04/0x05 SOC, 0x08 CONFIG, 0x0A MODE,
 *   0x10..0x4F battery profile (logged once, as a backup copy).
 *
 * Auto-recovery: if the CW2015 gets stuck reporting 0.00% while VCELL is
 * clearly healthy (>= 3600 mV), it triggers a hardware Quick-Start
 * (MODE 0x30 -> 0x00) without touching the stored 64-byte battery profile,
 * rate-limited to at most once every 5 minutes.
 *
 * nikel_cw2015_get_soc() is called by battery_meter.c (the reported SOC of
 * MediaTek's classic battery meter) and by the FG20 helpers
 * (battery_meter_fg_20.c / battery_common_fg_20.c) if that alternative
 * meter is ever selected. It returns the gauge's percentage only when the
 * gauge is awake and reports a loaded profile; otherwise it returns an
 * error and MediaTek's own gauge percentage is used, as before.
 *
 * This program is free software; you can redistribute it and/or modify
 * it under the terms of the GNU General Public License version 2 as
 * published by the Free Software Foundation.
 *
 * Adapted for this tree from the GPL-2.0 read-only driver in
 * burnutec/Redmi-Note-4-nikel-on-Lineage-Os-15.1; the DT compatible is
 * "nikel,cw2015" here because mediatek,chargepump is already claimed by
 * the LM3697 backlight driver in this kernel.
 */

#include <linux/delay.h>
#include <linux/errno.h>
#include <linux/i2c.h>
#include <linux/module.h>
#include <linux/mutex.h>
#include <linux/jiffies.h>
#include <linux/of.h>

#define CW_NAME			"nikel_cw2015"

#define CW_REG_VERSION		0x00
#define CW_REG_VCELL		0x02	/* 14 bit, 305 uV per LSB */
#define CW_REG_SOC		0x04	/* integer percent; 0x05 = 1/256 percent */
#define CW_REG_CONFIG		0x08	/* bit 1: UFG, battery profile loaded */
#define CW_REG_MODE		0x0A	/* bits 7:6 = 11: sleep, 0x30: Quick-Start */
#define CW_REG_BATINFO		0x10
#define CW_BATINFO_SIZE		64

#define CW_CONFIG_UFG		0x02
#define CW_MODE_SLEEP_MASK	0xC0
#define CW_MODE_QUICK_START	0x30
#define CW_MODE_NORMAL		0x00

#define CW_LOG_INTERVAL		(60 * HZ)
#define CW_QSTART_VCELL_MV	3600
#define CW_QSTART_COOLDOWN	(5 * 60 * HZ)

static struct i2c_client *cw_client;
static DEFINE_MUTEX(cw_lock);
static unsigned long cw_next_log;
static unsigned long cw_next_qstart;
static int cw_last_state = -100;	/* last reason logged, to avoid repeats */

static int cw_read(u8 reg)
{
	return i2c_smbus_read_byte_data(cw_client, reg);
}

static int cw_write(u8 reg, u8 val)
{
	return i2c_smbus_write_byte_data(cw_client, reg, val);
}

static int cw_read_vcell_mv(void)
{
	int vh = cw_read(CW_REG_VCELL);
	int vl = cw_read(CW_REG_VCELL + 1);

	if (vh < 0 || vl < 0)
		return -1;
	return ((((vh & 0x3f) << 8) | vl) * 305) / 1000;
}

/* log why the gauge value is not used, but only when the reason changes */
static void cw_state(int state, const char *why, int val)
{
	if (state != cw_last_state) {
		pr_info(CW_NAME ": %s (0x%02x), using MediaTek gauge\n", why, val & 0xff);
		cw_last_state = state;
	}
}

int nikel_cw2015_get_soc(int *soc, int mtk_soc)
{
	int mode, config, s, s_frac, vcell, ret = -ENODEV;

	if (!cw_client)
		return -ENODEV;

	mutex_lock(&cw_lock);

	mode = cw_read(CW_REG_MODE);
	if (mode < 0) {
		cw_state(1, "MODE read failed", mode);
		ret = -EIO;
		goto out;
	}
	if ((mode & CW_MODE_SLEEP_MASK) == CW_MODE_SLEEP_MASK) {
		cw_state(2, "gauge is in sleep mode", mode);
		ret = -EAGAIN;
		goto out;
	}
	config = cw_read(CW_REG_CONFIG);
	if (config < 0 || !(config & CW_CONFIG_UFG)) {
		cw_state(3, "no battery profile loaded (CONFIG)", config);
		ret = -EINVAL;
		goto out;
	}
	s = cw_read(CW_REG_SOC);
	if (s < 0 || s > 100) {
		cw_state(4, "SOC invalid", s);
		ret = -EINVAL;
		goto out;
	}
	s_frac = cw_read(CW_REG_SOC + 1);

	/*
	 * Recover from a stuck CW2015 reporting 0.00% despite a healthy cell
	 * voltage (>= 3.60 V). Quick-Start recalculates SOC from VCELL using
	 * the existing 64-byte profile in 0x10..0x4F without erasing it.
	 */
	if (s == 0 && s_frac == 0) {
		vcell = cw_read_vcell_mv();
		if (vcell >= CW_QSTART_VCELL_MV &&
		    time_after_eq(jiffies, cw_next_qstart)) {
			pr_warn(CW_NAME ": stuck at 0.00%% (vcell=%d mV), triggering Quick-Start\n",
				vcell);
			if (cw_write(CW_REG_MODE, CW_MODE_QUICK_START) >= 0) {
				msleep(50);
				cw_write(CW_REG_MODE, CW_MODE_NORMAL);
			}
			cw_next_qstart = jiffies + CW_QSTART_COOLDOWN;
			cw_state(5, "triggered Quick-Start recovery", 0);
			ret = -EAGAIN;
			goto out;
		}
	}

	*soc = s;
	ret = 0;
	if (cw_last_state != 0) {
		pr_info(CW_NAME ": gauge valid, percentage now from CW2015\n");
		cw_last_state = 0;
	}

	if (time_after_eq(jiffies, cw_next_log)) {
		vcell = cw_read_vcell_mv();
		pr_info(CW_NAME ": soc cw=%d.%02d%% (mtk=%d%%) vcell=%d mV\n",
			s, s_frac < 0 ? 0 : (s_frac * 100) >> 8, mtk_soc, vcell);
		cw_next_log = jiffies + CW_LOG_INTERVAL;
	}
out:
	mutex_unlock(&cw_lock);
	return ret;
}

static void cw_dump_profile(struct i2c_client *client)
{
	u8 info[CW_BATINFO_SIZE];
	int i, v;

	for (i = 0; i < CW_BATINFO_SIZE; i++) {
		v = i2c_smbus_read_byte_data(client, CW_REG_BATINFO + i);
		if (v < 0) {
			pr_err(CW_NAME ": profile read failed at 0x%02x (%d)\n",
			       CW_REG_BATINFO + i, v);
			return;
		}
		info[i] = v;
	}
	for (i = 0; i < CW_BATINFO_SIZE; i += 16)
		pr_info(CW_NAME ": profile[%02d] %16ph\n", i, info + i);
}

static int cw_probe(struct i2c_client *client, const struct i2c_device_id *id)
{
	int version, config, mode;

	version = i2c_smbus_read_byte_data(client, CW_REG_VERSION);
	if (version < 0) {
		pr_err(CW_NAME ": no answer at %d-%04x (%d)\n",
		       i2c_adapter_id(client->adapter), client->addr, version);
		return -ENODEV;
	}
	config = i2c_smbus_read_byte_data(client, CW_REG_CONFIG);
	mode = i2c_smbus_read_byte_data(client, CW_REG_MODE);
	pr_info(CW_NAME ": found at %d-%04x: version 0x%02x, config 0x%02x, mode 0x%02x\n",
		i2c_adapter_id(client->adapter), client->addr, version & 0xff, config & 0xff, mode & 0xff);
	cw_dump_profile(client);

	mutex_lock(&cw_lock);
	cw_client = client;
	cw_next_log = jiffies;
	cw_next_qstart = jiffies;
	mutex_unlock(&cw_lock);
	return 0;
}

static int cw_remove(struct i2c_client *client)
{
	mutex_lock(&cw_lock);
	cw_client = NULL;
	mutex_unlock(&cw_lock);
	return 0;
}

static const struct i2c_device_id cw_id[] = { { "CW2015", 0 }, { } };
MODULE_DEVICE_TABLE(i2c, cw_id);

static const struct of_device_id cw_dt_match[] = {
	{ .compatible = "nikel,cw2015" },
	{ },
};
MODULE_DEVICE_TABLE(of, cw_dt_match);

static struct i2c_driver cw_driver = {
	.driver = {
		.name = "CW2015",
		.of_match_table = cw_dt_match,
	},
	.probe = cw_probe,
	.remove = cw_remove,
	.id_table = cw_id,
};

module_i2c_driver(cw_driver);

MODULE_DESCRIPTION("nikel CW2015 fuel gauge with stuck-0% Quick-Start recovery");
MODULE_LICENSE("GPL v2");
