// SPDX-License-Identifier: GPL-2.0-only
/*
 * TI BQ25970 / BQ25968 / SC8551 / NU2105 2:1 switched-capacitor charge pump
 * driver with mainline TCPM USB-PD PPS direct-charge manager.
 *
 * Register map and vendor quirks derived from TI / Xiaomi SM8250 bq2597x driver.
 */

#include <linux/bits.h>
#include <linux/delay.h>
#include <linux/device.h>
#include <linux/err.h>
#include <linux/i2c.h>
#include <linux/interrupt.h>
#include <linux/kernel.h>
#include <linux/minmax.h>
#include <linux/module.h>
#include <linux/mutex.h>
#include <linux/notifier.h>
#include <linux/of.h>
#include <linux/power_supply.h>
#include <linux/regmap.h>
#include <linux/string.h>
#include <linux/workqueue.h>

/* Registers */
#define BQ2597X_REG_00			0x00 /* BAT_OVP */
#define BQ2597X_BAT_OVP_DIS		BIT(7)
#define BQ2597X_BAT_OVP_MASK		GENMASK(5, 0)
#define BQ2597X_BAT_OVP_BASE		3475
#define SC8551_BAT_OVP_BASE		3500
#define BQ2597X_BAT_OVP_LSB		25

#define BQ2597X_REG_01			0x01 /* BAT_OVP_ALM */
#define BQ2597X_BAT_OVP_ALM_DIS		BIT(7)

#define BQ2597X_REG_02			0x02 /* BAT_OCP */
#define BQ2597X_BAT_OCP_DIS		BIT(7)

#define BQ2597X_REG_03			0x03 /* BAT_OCP_ALM */
#define BQ2597X_BAT_OCP_ALM_DIS		BIT(7)

#define BQ2597X_REG_04			0x04 /* BAT_UCP_ALM */
#define BQ2597X_BAT_UCP_ALM_DIS		BIT(7)

#define BQ2597X_REG_05			0x05 /* AC_OVP */
#define BQ2597X_AC_OVP_MASK		GENMASK(2, 0)
#define BQ2597X_AC_OVP_BASE		11

#define BQ2597X_REG_06			0x06 /* BUS_OVP */
#define BQ2597X_BUS_OVP_MASK		GENMASK(6, 0)
#define BQ2597X_BUS_OVP_BASE		5950
#define BQ2597X_BUS_OVP_LSB		50

#define BQ2597X_REG_07			0x07 /* BUS_OVP_ALM */
#define BQ2597X_BUS_OVP_ALM_DIS		BIT(7)
#define BQ2597X_BUS_OVP_ALM_MASK	GENMASK(6, 0)
#define BQ2597X_BUS_OVP_ALM_BASE	6000
#define BQ2597X_BUS_OVP_ALM_LSB		50

#define BQ2597X_REG_08			0x08 /* BUS_OCP */
#define BQ2597X_BUS_OCP_DIS		BIT(7)
#define BQ2597X_BUS_OCP_MASK		GENMASK(3, 0)
#define BQ2597X_BUS_OCP_BASE		1000
#define BQ2597X_BUS_OCP_LSB		250

#define BQ2597X_REG_09			0x09 /* BUS_OCP_ALM */
#define BQ2597X_BUS_OCP_ALM_DIS		BIT(7)
#define BQ2597X_BUS_OCP_ALM_MASK	GENMASK(6, 0)
#define BQ2597X_BUS_OCP_ALM_LSB		50

#define BQ2597X_REG_0A			0x0A /* CONVERTER_STATE */
#define BQ2597X_TSBUS_DIS		BIT(2)
#define BQ2597X_TSBAT_DIS		BIT(1)
#define BQ2597X_TDIE_DIS		BIT(0)

#define BQ2597X_REG_0B			0x0B /* CONTROL */
#define BQ2597X_REG_RST			BIT(7)
#define BQ2597X_WATCHDOG_DIS		BIT(2)
#define BQ2597X_WATCHDOG_MASK		GENMASK(1, 0)
#define BQ2597X_WATCHDOG_5S		2
#define BQ2597X_WATCHDOG_30S		3

#define BQ2597X_REG_0C			0x0C /* CHG_CTRL */
#define BQ2597X_CHG_EN			BIT(7)
#define BQ2597X_IBUS_UCP_EN		BIT(2)

#define BQ2597X_REG_0D			0x0D /* INT_STAT */
#define BQ2597X_REG_0E			0x0E /* INT_FLAG */
#define BQ2597X_REG_0F			0x0F /* INT_MASK */
#define BQ2597X_REG_10			0x10 /* FLT_STAT */
#define BQ2597X_REG_11			0x11 /* FLT_FLAG */
#define BQ2597X_REG_12			0x12 /* FLT_MASK */

#define BQ2597X_FLT_BAT_OVP		BIT(7)
#define BQ2597X_FLT_BAT_OCP		BIT(6)
#define BQ2597X_FLT_BUS_OVP		BIT(5)
#define BQ2597X_FLT_BUS_OCP		BIT(4)
#define BQ2597X_FLT_CRITICAL_MASK	(BQ2597X_FLT_BAT_OVP | \
					 BQ2597X_FLT_BUS_OVP | \
					 BQ2597X_FLT_BUS_OCP)

#define BQ2597X_REG_13			0x13 /* PART_INFO */
#define BQ25970_DEV_ID			0x10
#define BQ25968_DEV_ID			0x16
#define SC8551_DEV_ID			0x00
#define SC8551A_DEV_ID			0x51
#define NU2105_DEV_ID			0xC0

#define BQ2597X_REG_14			0x14 /* ADC_CTRL */
#define BQ2597X_ADC_EN			BIT(7)
#define BQ2597X_ADC_AVG			BIT(5)
#define BQ2597X_ADC_SAMPLE_13BITS	(2 << 2)
#define BQ2597X_IBUS_ADC_DIS		BIT(0)

#define BQ2597X_REG_15			0x15 /* ADC_FN_DIS */
#define BQ2597X_VBUS_ADC_DIS		BIT(7)
#define BQ2597X_VAC_ADC_DIS		BIT(6)
#define BQ2597X_VOUT_ADC_DIS		BIT(5)
#define BQ2597X_VBAT_ADC_DIS		BIT(4)
#define BQ2597X_IBAT_ADC_DIS		BIT(3)
#define BQ2597X_TSBUS_ADC_DIS		BIT(2)
#define BQ2597X_TSBAT_ADC_DIS		BIT(1)
#define BQ2597X_TDIE_ADC_DIS		BIT(0)

#define BQ2597X_REG_ADC_BASE		0x16
#define BQ2597X_REG_2B			0x2B
#define BQ2597X_SS_TIMEOUT_MASK		GENMASK(7, 5)
#define BQ2597X_SS_TIMEOUT_1500MS	(6 << 5)
#define BQ2597X_IBUS_UCP_RISE_MASK	BIT(2)
#define BQ2597X_IBAT_SNS_RES_MASK	BIT(1)

#define SC8551_REG_34			0x34

/* SC8551 ADC LSBs (scaled by 1e7) */
#define SC8551_IBUS_ADC_LSB		15625000ULL
#define SC8551_VBUS_ADC_LSB		37500000ULL
#define SC8551_VAC_ADC_LSB		50000000ULL
#define SC8551_VOUT_ADC_LSB		12500000ULL
#define SC8551_VBAT_ADC_LSB		12575000ULL

/* TCPM power_supply ONLINE values (from drivers/usb/typec/tcpm/tcpm.c) */
#define TCPM_PSY_FIXED_ONLINE		1
#define TCPM_PSY_PPS_ONLINE		2

/* PPS policy manager safety limits */
#define PPS_POLL_INTERVAL_MS		1000
#define PPS_ENTRY_VBAT_MIN_MV		3500
#define PPS_ENTRY_VBAT_MAX_MV		4360
#define PPS_TAPER_VBAT_MV		4380
#define PPS_EXIT_VBAT_MV		4425
#define PPS_TEMP_MIN_DECI_C		150	/* 15.0 C */
#define PPS_TEMP_WARM_DECI_C		390	/* 39.0 C */
#define PPS_TEMP_HOT_DECI_C		420	/* 42.0 C */
#define PPS_TEMP_MAX_DECI_C		450	/* 45.0 C */
#define PPS_MAX_IBUS_MA			3000	/* ~27-30W into 2:1 CP */
#define PPS_WARM_IBUS_MA		2200
#define PPS_HOT_IBUS_MA			1500
#define PPS_START_IBUS_MA		1000
#define PPS_TAPER_EXIT_IBUS_MA		800
#define PPS_VBUS_MAX_MV			10000
#define PPS_VBUS_STEP_MV		40
#define PPS_VBUS_FINE_STEP_MV		20
#define MAIN_CHG_PPS_ICL_UA		100000
#define MAIN_CHG_RESTORE_ICL_UA		3000000

enum bq25970_adc_chan {
	ADC_IBUS = 0,
	ADC_VBUS,
	ADC_VAC,
	ADC_VOUT,
	ADC_VBAT,
};

enum bq25970_vendor {
	VENDOR_BQ25970 = 0,
	VENDOR_BQ25968,
	VENDOR_SC8551,
	VENDOR_NU2105,
};

struct bq25970_cfg {
	u32 bat_ovp_mv;
	u32 bus_ovp_mv;
	u32 bus_ovp_alm_mv;
	u32 bus_ocp_ma;
	u32 bus_ocp_alm_ma;
	u32 ac_ovp_v;
};

struct bq25970_dev {
	struct device *dev;
	struct i2c_client *client;
	struct regmap *regmap;
	struct power_supply *psy;
	struct mutex lock;

	enum bq25970_vendor vendor;
	const char *model_name;
	struct bq25970_cfg cfg;

	struct power_supply *batt_psy;
	struct power_supply *main_psy;
	struct power_supply *tcpm_psy;
	struct notifier_block psy_nb;

	struct delayed_work pps_work;
	bool cp_active;
	bool fault_latched;
	int pps_vreq_mv;
	int pps_ireq_ma;
	int taper_low_cnt;
};

static const u64 sc8551_adc_lsb[] = {
	[ADC_IBUS] = SC8551_IBUS_ADC_LSB,
	[ADC_VBUS] = SC8551_VBUS_ADC_LSB,
	[ADC_VAC]  = SC8551_VAC_ADC_LSB,
	[ADC_VOUT] = SC8551_VOUT_ADC_LSB,
	[ADC_VBAT] = SC8551_VBAT_ADC_LSB,
};

static const struct regmap_config bq25970_regmap_config = {
	.reg_bits = 8,
	.val_bits = 8,
	.max_register = 0x36,
};

static int bq25970_read_adc(struct bq25970_dev *bq, enum bq25970_adc_chan chan,
			    int *val_m)
{
	u8 buf[2];
	s16 raw;
	int ret;

	ret = regmap_bulk_read(bq->regmap, BQ2597X_REG_ADC_BASE + (chan << 1),
			       buf, sizeof(buf));
	if (ret < 0)
		return ret;

	raw = (s16)((buf[0] << 8) | buf[1]);
	if (raw < 0)
		raw = 0;

	if (bq->vendor == VENDOR_SC8551)
		*val_m = div_u64((u64)raw * sc8551_adc_lsb[chan], 10000000ULL);
	else
		*val_m = raw;

	return 0;
}

static int bq25970_set_adc_enable(struct bq25970_dev *bq, bool enable)
{
	int ret;

	if (enable) {
		/* Enable IBUS, VBUS, VAC, VBAT; disable unused channels */
		ret = regmap_write(bq->regmap, BQ2597X_REG_15,
				   BQ2597X_VOUT_ADC_DIS |
				   BQ2597X_IBAT_ADC_DIS |
				   BQ2597X_TSBUS_ADC_DIS |
				   BQ2597X_TSBAT_ADC_DIS |
				   BQ2597X_TDIE_ADC_DIS);
		if (ret < 0)
			return ret;

		if (bq->vendor == VENDOR_SC8551)
			regmap_write(bq->regmap, SC8551_REG_34, 0x01);

		return regmap_write(bq->regmap, BQ2597X_REG_14,
				    BQ2597X_ADC_EN | BQ2597X_ADC_AVG |
				    BQ2597X_ADC_SAMPLE_13BITS);
	}

	return regmap_update_bits(bq->regmap, BQ2597X_REG_14,
				  BQ2597X_ADC_EN, 0);
}

static int bq25970_set_wdt(struct bq25970_dev *bq, bool enable)
{
	if (enable)
		return regmap_update_bits(bq->regmap, BQ2597X_REG_0B,
					  BQ2597X_WATCHDOG_DIS |
					  BQ2597X_WATCHDOG_MASK,
					  BQ2597X_WATCHDOG_5S);

	return regmap_update_bits(bq->regmap, BQ2597X_REG_0B,
				  BQ2597X_WATCHDOG_DIS, BQ2597X_WATCHDOG_DIS);
}

static int bq25970_set_chg_enable(struct bq25970_dev *bq, bool enable)
{
	return regmap_update_bits(bq->regmap, BQ2597X_REG_0C,
				  BQ2597X_CHG_EN,
				  enable ? BQ2597X_CHG_EN : 0);
}

static bool bq25970_is_chg_enabled(struct bq25970_dev *bq)
{
	unsigned int val = 0;

	if (regmap_read(bq->regmap, BQ2597X_REG_0C, &val) < 0)
		return false;

	return !!(val & BQ2597X_CHG_EN);
}

static int bq25970_detect_device(struct bq25970_dev *bq)
{
	unsigned int val = 0;
	int ret;

	ret = regmap_read(bq->regmap, BQ2597X_REG_13, &val);
	if (ret < 0)
		return ret;

	if (val == SC8551_DEV_ID || val == SC8551A_DEV_ID) {
		bq->vendor = VENDOR_SC8551;
		bq->model_name = "SC8551";
	} else if (val == NU2105_DEV_ID) {
		bq->vendor = VENDOR_NU2105;
		bq->model_name = "NU2105";
	} else if (val == BQ25968_DEV_ID) {
		bq->vendor = VENDOR_BQ25968;
		bq->model_name = "BQ25968";
	} else {
		bq->vendor = VENDOR_BQ25970;
		bq->model_name = "BQ25970";
	}

	dev_info(bq->dev, "detected %s charge pump (dev_id=0x%02x)\n",
		 bq->model_name, val);
	return 0;
}

static int bq25970_init_device(struct bq25970_dev *bq)
{
	u32 bat_base, v;
	unsigned int dummy;
	int ret;

	/* Ensure charge pump is disabled before configuring thresholds */
	ret = bq25970_set_chg_enable(bq, false);
	if (ret < 0)
		return ret;

	if (bq->vendor == VENDOR_NU2105) {
		static const struct reg_sequence nu2105_seq[] = {
			{ 0x05, 0x01 }, { 0x00, 0x3d }, { 0x01, 0x34 },
			{ 0x02, 0x3c }, { 0x03, 0x37 }, { 0x04, 0x28 },
			{ 0x05, 0x1d }, { 0x06, 0x51 }, { 0x07, 0x46 },
			{ 0x08, 0x0c }, { 0x09, 0x4c }, { 0x0B, 0x44 },
			{ 0x0C, 0x17 }, { 0x0F, 0x01 }, { 0x12, 0x0e },
			{ 0x14, 0xa8 }, { 0x15, 0x06 }, { 0x28, 0x28 },
			{ 0x29, 0x28 }, { 0x2A, 0xc8 }, { 0x2B, 0xe4 },
			{ 0x2C, 0x00 }, { 0x2D, 0x00 }, { 0x2E, 0x18 },
			{ 0x2F, 0x20 },
		};
		regmap_multi_reg_write(bq->regmap, nu2105_seq,
				       ARRAY_SIZE(nu2105_seq));
	}

	bq25970_set_wdt(bq, false);

	/* Soft-start timeout 1500ms, IBUS UCP 300mA, 2mOhm sense resistor */
	regmap_update_bits(bq->regmap, BQ2597X_REG_2B,
			   BQ2597X_SS_TIMEOUT_MASK | BQ2597X_IBUS_UCP_RISE_MASK |
			   BQ2597X_IBAT_SNS_RES_MASK,
			   BQ2597X_SS_TIMEOUT_1500MS);
	regmap_update_bits(bq->regmap, BQ2597X_REG_0C,
			   BQ2597X_IBUS_UCP_EN, BQ2597X_IBUS_UCP_EN);

	/* BAT OVP (enabled) */
	bat_base = (bq->vendor == VENDOR_SC8551) ?
		   SC8551_BAT_OVP_BASE : BQ2597X_BAT_OVP_BASE;
	v = clamp_t(u32, bq->cfg.bat_ovp_mv, bat_base, bat_base + 63 * 25);
	v = (v - bat_base) / BQ2597X_BAT_OVP_LSB;
	regmap_write(bq->regmap, BQ2597X_REG_00, v & BQ2597X_BAT_OVP_MASK);

	/* Disable unused BAT alarms/OCP/UCP (matches alioth DTS) */
	regmap_update_bits(bq->regmap, BQ2597X_REG_01,
			   BQ2597X_BAT_OVP_ALM_DIS, BQ2597X_BAT_OVP_ALM_DIS);
	regmap_update_bits(bq->regmap, BQ2597X_REG_02,
			   BQ2597X_BAT_OCP_DIS, BQ2597X_BAT_OCP_DIS);
	regmap_update_bits(bq->regmap, BQ2597X_REG_03,
			   BQ2597X_BAT_OCP_ALM_DIS, BQ2597X_BAT_OCP_ALM_DIS);
	regmap_update_bits(bq->regmap, BQ2597X_REG_04,
			   BQ2597X_BAT_UCP_ALM_DIS, BQ2597X_BAT_UCP_ALM_DIS);

	/* AC OVP */
	v = clamp_t(u32, bq->cfg.ac_ovp_v, 11, 17) - BQ2597X_AC_OVP_BASE;
	regmap_update_bits(bq->regmap, BQ2597X_REG_05,
			   BQ2597X_AC_OVP_MASK, v);

	/* BUS OVP & alarm */
	v = clamp_t(u32, bq->cfg.bus_ovp_mv, 5950, 12300);
	v = (v - BQ2597X_BUS_OVP_BASE) / BQ2597X_BUS_OVP_LSB;
	regmap_write(bq->regmap, BQ2597X_REG_06, v & BQ2597X_BUS_OVP_MASK);

	v = clamp_t(u32, bq->cfg.bus_ovp_alm_mv, 6000, 12350);
	v = (v - BQ2597X_BUS_OVP_ALM_BASE) / BQ2597X_BUS_OVP_ALM_LSB;
	regmap_write(bq->regmap, BQ2597X_REG_07, v & BQ2597X_BUS_OVP_ALM_MASK);

	/* BUS OCP & alarm */
	v = clamp_t(u32, bq->cfg.bus_ocp_ma, 1000, 4750);
	v = (v - BQ2597X_BUS_OCP_BASE) / BQ2597X_BUS_OCP_LSB;
	regmap_write(bq->regmap, BQ2597X_REG_08, v & BQ2597X_BUS_OCP_MASK);

	v = clamp_t(u32, bq->cfg.bus_ocp_alm_ma, 0, 6350) /
	    BQ2597X_BUS_OCP_ALM_LSB;
	regmap_write(bq->regmap, BQ2597X_REG_09, v & BQ2597X_BUS_OCP_ALM_MASK);

	/* Disable external thermistors not populated on alioth */
	regmap_update_bits(bq->regmap, BQ2597X_REG_0A,
			   BQ2597X_TSBUS_DIS | BQ2597X_TSBAT_DIS |
			   BQ2597X_TDIE_DIS,
			   BQ2597X_TSBUS_DIS | BQ2597X_TSBAT_DIS |
			   BQ2597X_TDIE_DIS);

	/* Mask noisy non-critical interrupts */
	regmap_write(bq->regmap, BQ2597X_REG_0F, 0xC9);
	regmap_write(bq->regmap, BQ2597X_REG_12, 0x47);

	/* Clear latched flags */
	regmap_read(bq->regmap, BQ2597X_REG_0E, &dummy);
	regmap_read(bq->regmap, BQ2597X_REG_11, &dummy);

	return bq25970_set_adc_enable(bq, false);
}

static int bq25970_match_tcpm_psy(struct power_supply *psy, void *data)
{
	struct power_supply **out = data;

	if (psy && psy->desc && psy->desc->name &&
	    strstarts(psy->desc->name, "tcpm-source-psy-")) {
		*out = power_supply_get_by_name(psy->desc->name);
		return *out ? 1 : 0;
	}
	return 0;
}

static void bq25970_resolve_supplies(struct bq25970_dev *bq)
{
	if (!bq->batt_psy)
		bq->batt_psy = power_supply_get_by_name("qcom-battery");
	if (!bq->main_psy)
		bq->main_psy = power_supply_get_by_name("pm8150b-charger");
	if (!bq->tcpm_psy)
		power_supply_for_each_psy(&bq->tcpm_psy,
					  bq25970_match_tcpm_psy);
}

static void bq25970_stop_pps_locked(struct bq25970_dev *bq, const char *reason)
{
	union power_supply_propval val;

	if (!bq->cp_active)
		return;

	dev_info(bq->dev, "stopping PPS charge pump (%s)\n", reason);

	bq25970_set_chg_enable(bq, false);
	bq25970_set_wdt(bq, false);
	bq25970_set_adc_enable(bq, false);
	bq->cp_active = false;
	bq->taper_low_cnt = 0;

	if (bq->tcpm_psy) {
		val.intval = TCPM_PSY_FIXED_ONLINE;
		power_supply_set_property(bq->tcpm_psy,
					  POWER_SUPPLY_PROP_ONLINE, &val);
	}

	if (bq->main_psy) {
		val.intval = MAIN_CHG_RESTORE_ICL_UA;
		power_supply_set_property(bq->main_psy,
					  POWER_SUPPLY_PROP_CURRENT_MAX, &val);
	}

	power_supply_changed(bq->psy);
}

static int bq25970_thermal_ibus_cap_ma(int temp_deci_c)
{
	if (temp_deci_c < PPS_TEMP_MIN_DECI_C ||
	    temp_deci_c >= PPS_TEMP_MAX_DECI_C)
		return 0;
	if (temp_deci_c >= PPS_TEMP_HOT_DECI_C)
		return PPS_HOT_IBUS_MA;
	if (temp_deci_c >= PPS_TEMP_WARM_DECI_C)
		return PPS_WARM_IBUS_MA;
	return PPS_MAX_IBUS_MA;
}

static int bq25970_start_pps_locked(struct bq25970_dev *bq, int vbat_mv,
				    int pps_min_mv, int pps_max_mv,
				    int target_ma)
{
	union power_supply_propval val;
	int vreq_mv, vbus_mv = 0;
	unsigned int flt = 0;
	int ret;

	vreq_mv = clamp(2 * vbat_mv + 200,
			max(pps_min_mv, 7000),
			min(pps_max_mv, PPS_VBUS_MAX_MV));
	vreq_mv = (vreq_mv / 20) * 20;

	/* Step main PMIC charger aside while keeping VBUS online */
	val.intval = MAIN_CHG_PPS_ICL_UA;
	ret = power_supply_set_property(bq->main_psy,
					POWER_SUPPLY_PROP_CURRENT_MAX, &val);
	if (ret < 0)
		return ret;

	/* Switch TCPM to PPS mode and request initial voltage/current */
	val.intval = TCPM_PSY_PPS_ONLINE;
	ret = power_supply_set_property(bq->tcpm_psy,
					POWER_SUPPLY_PROP_ONLINE, &val);
	if (ret < 0)
		goto err_restore_main;

	val.intval = vreq_mv * 1000;
	ret = power_supply_set_property(bq->tcpm_psy,
					POWER_SUPPLY_PROP_VOLTAGE_NOW, &val);
	if (ret < 0)
		goto err_exit_pps;

	val.intval = min(target_ma, PPS_START_IBUS_MA) * 1000;
	ret = power_supply_set_property(bq->tcpm_psy,
					POWER_SUPPLY_PROP_CURRENT_NOW, &val);
	if (ret < 0)
		goto err_exit_pps;

	ret = bq25970_set_adc_enable(bq, true);
	if (ret < 0)
		goto err_exit_pps;

	msleep(200);

	ret = bq25970_read_adc(bq, ADC_VBUS, &vbus_mv);
	if (ret < 0 || vbus_mv < 2 * vbat_mv || vbus_mv > 2 * vbat_mv + 900) {
		dev_warn(bq->dev,
			 "PPS VBUS settle mismatch: vbus=%dmV vbat=%dmV\n",
			 vbus_mv, vbat_mv);
		ret = -EAGAIN;
		goto err_disable_adc;
	}

	/* Clear latched flags, arm 5s HW watchdog, enable 2:1 charge pump */
	regmap_read(bq->regmap, BQ2597X_REG_0E, &flt);
	regmap_read(bq->regmap, BQ2597X_REG_11, &flt);
	bq25970_set_wdt(bq, true);

	ret = bq25970_set_chg_enable(bq, true);
	if (ret < 0)
		goto err_disable_wdt;

	bq->cp_active = true;
	bq->pps_vreq_mv = vreq_mv;
	bq->pps_ireq_ma = min(target_ma, PPS_START_IBUS_MA);
	bq->taper_low_cnt = 0;

	dev_info(bq->dev,
		 "PPS charge pump active: vbat=%dmV vbus=%dmV target=%dmA\n",
		 vbat_mv, vbus_mv, target_ma);
	power_supply_changed(bq->psy);
	return 0;

err_disable_wdt:
	bq25970_set_wdt(bq, false);
err_disable_adc:
	bq25970_set_adc_enable(bq, false);
err_exit_pps:
	val.intval = TCPM_PSY_FIXED_ONLINE;
	power_supply_set_property(bq->tcpm_psy, POWER_SUPPLY_PROP_ONLINE, &val);
err_restore_main:
	val.intval = MAIN_CHG_RESTORE_ICL_UA;
	power_supply_set_property(bq->main_psy,
				  POWER_SUPPLY_PROP_CURRENT_MAX, &val);
	return ret;
}

static void bq25970_pps_work(struct work_struct *work)
{
	struct bq25970_dev *bq =
		container_of(work, struct bq25970_dev, pps_work.work);
	union power_supply_propval usb_type = {}, main_online = {};
	union power_supply_propval vbat = {}, temp = {};
	union power_supply_propval pps_vmax = {}, pps_vmin = {}, pps_imax = {};
	union power_supply_propval req;
	int vbat_mv, temp_dc, thermal_cap_ma, target_ma;
	int ibus_ma = 0, vbus_mv = 0, new_vreq;
	unsigned int flt_stat = 0, flt_flag = 0;

	mutex_lock(&bq->lock);

	bq25970_resolve_supplies(bq);
	if (!bq->batt_psy || !bq->main_psy || !bq->tcpm_psy)
		goto unlock;

	if (power_supply_get_property(bq->main_psy, POWER_SUPPLY_PROP_ONLINE,
				      &main_online) < 0 || !main_online.intval) {
		bq->fault_latched = false;
		bq25970_stop_pps_locked(bq, "usb offline");
		goto unlock;
	}

	if (power_supply_get_property(bq->tcpm_psy, POWER_SUPPLY_PROP_USB_TYPE,
				      &usb_type) < 0 ||
	    (usb_type.intval != POWER_SUPPLY_USB_TYPE_PD_PPS &&
	     usb_type.intval != POWER_SUPPLY_USB_TYPE_PD_PPS_SPR_AVS)) {
		bq25970_stop_pps_locked(bq, "not PPS");
		goto unlock;
	}

	if (bq->fault_latched) {
		bq25970_stop_pps_locked(bq, "fault latched");
		goto unlock;
	}

	if (power_supply_get_property(bq->batt_psy,
				      POWER_SUPPLY_PROP_VOLTAGE_NOW, &vbat) < 0 ||
	    power_supply_get_property(bq->batt_psy,
				      POWER_SUPPLY_PROP_TEMP, &temp) < 0) {
		bq25970_stop_pps_locked(bq, "battery read failed");
		goto unlock;
	}

	if (power_supply_get_property(bq->tcpm_psy,
				      POWER_SUPPLY_PROP_VOLTAGE_MAX, &pps_vmax) < 0 ||
	    power_supply_get_property(bq->tcpm_psy,
				      POWER_SUPPLY_PROP_VOLTAGE_MIN, &pps_vmin) < 0 ||
	    power_supply_get_property(bq->tcpm_psy,
				      POWER_SUPPLY_PROP_CURRENT_MAX, &pps_imax) < 0) {
		bq25970_stop_pps_locked(bq, "tcpm caps read failed");
		goto unlock;
	}

	vbat_mv = vbat.intval / 1000;
	temp_dc = temp.intval;
	thermal_cap_ma = bq25970_thermal_ibus_cap_ma(temp_dc);
	target_ma = min(pps_imax.intval / 1000, thermal_cap_ma);

	if (pps_vmax.intval < 9000000 || target_ma < 1500) {
		bq25970_stop_pps_locked(bq, "thermal or adapter limit");
		goto reschedule_slow;
	}

	if (!bq->cp_active) {
		if (vbat_mv < PPS_ENTRY_VBAT_MIN_MV ||
		    vbat_mv > PPS_ENTRY_VBAT_MAX_MV)
			goto reschedule_slow;

		if (bq25970_start_pps_locked(bq, vbat_mv,
					     pps_vmin.intval / 1000,
					     pps_vmax.intval / 1000,
					     target_ma) == 0)
			schedule_delayed_work(&bq->pps_work,
					      msecs_to_jiffies(PPS_POLL_INTERVAL_MS));
		else
			goto reschedule_slow;
		goto unlock;
	}

	/* Active charge-pump regulation & safety checks */
	regmap_read(bq->regmap, BQ2597X_REG_10, &flt_stat);
	regmap_read(bq->regmap, BQ2597X_REG_11, &flt_flag);
	if ((flt_stat | flt_flag) & BQ2597X_FLT_CRITICAL_MASK) {
		dev_err(bq->dev, "HW fault stat=0x%02x flag=0x%02x\n",
			flt_stat, flt_flag);
		bq->fault_latched = true;
		bq25970_stop_pps_locked(bq, "hardware fault");
		goto unlock;
	}

	if (!bq25970_is_chg_enabled(bq)) {
		bq25970_stop_pps_locked(bq, "converter disabled by HW");
		goto reschedule_slow;
	}

	if (vbat_mv >= PPS_EXIT_VBAT_MV) {
		bq25970_stop_pps_locked(bq, "vbat reached taper ceiling");
		goto unlock;
	}

	/* Reading ADC also pets the 5s I2C watchdog */
	bq25970_read_adc(bq, ADC_IBUS, &ibus_ma);
	bq25970_read_adc(bq, ADC_VBUS, &vbus_mv);

	/* Update PPS current limit if thermal cap changed or ramping up */
	if (bq->pps_ireq_ma != target_ma) {
		bq->pps_ireq_ma = min(target_ma, bq->pps_ireq_ma + 500);
		if (bq->pps_ireq_ma > target_ma)
			bq->pps_ireq_ma = target_ma;
		req.intval = bq->pps_ireq_ma * 1000;
		power_supply_set_property(bq->tcpm_psy,
					  POWER_SUPPLY_PROP_CURRENT_NOW, &req);
	}

	new_vreq = bq->pps_vreq_mv;
	if (vbat_mv >= PPS_TAPER_VBAT_MV) {
		/* CV taper phase: hold/reduce voltage, exit when current drops */
		if (vbat_mv > 4400)
			new_vreq -= PPS_VBUS_FINE_STEP_MV;

		if (ibus_ma < PPS_TAPER_EXIT_IBUS_MA) {
			if (++bq->taper_low_cnt >= 3) {
				bq25970_stop_pps_locked(bq, "taper complete");
				goto unlock;
			}
		} else {
			bq->taper_low_cnt = 0;
		}
	} else {
		/* CC phase: track 2*Vbat and smoothly step toward target_ma */
		bq->taper_low_cnt = 0;
		if (ibus_ma < target_ma - 150)
			new_vreq += PPS_VBUS_STEP_MV;
		else if (ibus_ma > target_ma + 100)
			new_vreq -= PPS_VBUS_STEP_MV;
	}

	new_vreq = clamp(new_vreq,
			 max(pps_vmin.intval / 1000, 2 * vbat_mv + 80),
			 min(pps_vmax.intval / 1000, PPS_VBUS_MAX_MV));
	new_vreq = (new_vreq / 20) * 20;

	if (new_vreq != bq->pps_vreq_mv) {
		req.intval = new_vreq * 1000;
		if (power_supply_set_property(bq->tcpm_psy,
					      POWER_SUPPLY_PROP_VOLTAGE_NOW,
					      &req) == 0)
			bq->pps_vreq_mv = new_vreq;
	}

	schedule_delayed_work(&bq->pps_work,
			      msecs_to_jiffies(PPS_POLL_INTERVAL_MS));
	goto unlock;

reschedule_slow:
	schedule_delayed_work(&bq->pps_work, msecs_to_jiffies(5000));
unlock:
	mutex_unlock(&bq->lock);
}

static irqreturn_t bq25970_irq_handler(int irq, void *data)
{
	struct bq25970_dev *bq = data;
	unsigned int flt_flag = 0, int_flag = 0;

	regmap_read(bq->regmap, BQ2597X_REG_0E, &int_flag);
	regmap_read(bq->regmap, BQ2597X_REG_11, &flt_flag);

	if (flt_flag & BQ2597X_FLT_CRITICAL_MASK) {
		dev_err(bq->dev, "IRQ critical fault: flt=0x%02x int=0x%02x\n",
			flt_flag, int_flag);
		mutex_lock(&bq->lock);
		bq->fault_latched = true;
		bq25970_stop_pps_locked(bq, "IRQ fault");
		mutex_unlock(&bq->lock);
	}

	return IRQ_HANDLED;
}

static int bq25970_psy_notifier(struct notifier_block *nb,
				unsigned long event, void *data)
{
	struct bq25970_dev *bq = container_of(nb, struct bq25970_dev, psy_nb);
	struct power_supply *psy = data;

	if (event != PSY_EVENT_PROP_CHANGED || !psy || !psy->desc)
		return NOTIFY_OK;

	if (!strcmp(psy->desc->name, "pm8150b-charger") ||
	    strstarts(psy->desc->name, "tcpm-source-psy-"))
		mod_delayed_work(system_dfl_wq, &bq->pps_work,
				 msecs_to_jiffies(500));

	return NOTIFY_OK;
}

static enum power_supply_property bq25970_psy_props[] = {
	POWER_SUPPLY_PROP_MANUFACTURER,
	POWER_SUPPLY_PROP_MODEL_NAME,
	POWER_SUPPLY_PROP_ONLINE,
	POWER_SUPPLY_PROP_STATUS,
	POWER_SUPPLY_PROP_HEALTH,
	POWER_SUPPLY_PROP_VOLTAGE_NOW,
	POWER_SUPPLY_PROP_CURRENT_NOW,
};

static int bq25970_psy_get_prop(struct power_supply *psy,
				enum power_supply_property psp,
				union power_supply_propval *val)
{
	struct bq25970_dev *bq = power_supply_get_drvdata(psy);
	int adc_val = 0;

	switch (psp) {
	case POWER_SUPPLY_PROP_MANUFACTURER:
		val->strval = (bq->vendor == VENDOR_SC8551) ? "Southchip" :
			      (bq->vendor == VENDOR_NU2105) ? "NuVolta" :
			      "Texas Instruments";
		return 0;
	case POWER_SUPPLY_PROP_MODEL_NAME:
		val->strval = bq->model_name;
		return 0;
	case POWER_SUPPLY_PROP_ONLINE:
		val->intval = bq->cp_active ? 1 : 0;
		return 0;
	case POWER_SUPPLY_PROP_STATUS:
		val->intval = bq->cp_active ? POWER_SUPPLY_STATUS_CHARGING :
					      POWER_SUPPLY_STATUS_NOT_CHARGING;
		return 0;
	case POWER_SUPPLY_PROP_HEALTH:
		val->intval = bq->fault_latched ? POWER_SUPPLY_HEALTH_OVERVOLTAGE :
						  POWER_SUPPLY_HEALTH_GOOD;
		return 0;
	case POWER_SUPPLY_PROP_VOLTAGE_NOW:
		if (bq->cp_active && bq25970_read_adc(bq, ADC_VBUS, &adc_val) == 0)
			val->intval = adc_val * 1000;
		else
			val->intval = 0;
		return 0;
	case POWER_SUPPLY_PROP_CURRENT_NOW:
		if (bq->cp_active && bq25970_read_adc(bq, ADC_IBUS, &adc_val) == 0)
			val->intval = adc_val * 1000;
		else
			val->intval = 0;
		return 0;
	default:
		return -EINVAL;
	}
}

static const struct power_supply_desc bq25970_psy_desc = {
	.name = "bq2597x-standalone",
	.type = POWER_SUPPLY_TYPE_MAINS,
	.properties = bq25970_psy_props,
	.num_properties = ARRAY_SIZE(bq25970_psy_props),
	.get_property = bq25970_psy_get_prop,
};

static void bq25970_parse_dt(struct bq25970_dev *bq)
{
	struct device_node *np = bq->dev->of_node;

	bq->cfg.bat_ovp_mv = 4525;
	bq->cfg.bus_ovp_mv = 12000;
	bq->cfg.bus_ovp_alm_mv = 11000;
	bq->cfg.bus_ocp_ma = 3750;
	bq->cfg.bus_ocp_alm_ma = 3500;
	bq->cfg.ac_ovp_v = 14;

	of_property_read_u32(np, "ti,bq2597x,bat-ovp-threshold",
			     &bq->cfg.bat_ovp_mv);
	of_property_read_u32(np, "ti,bq2597x,bus-ovp-threshold",
			     &bq->cfg.bus_ovp_mv);
	of_property_read_u32(np, "ti,bq2597x,bus-ovp-alarm-threshold",
			     &bq->cfg.bus_ovp_alm_mv);
	of_property_read_u32(np, "ti,bq2597x,bus-ocp-threshold",
			     &bq->cfg.bus_ocp_ma);
	of_property_read_u32(np, "ti,bq2597x,bus-ocp-alarm-threshold",
			     &bq->cfg.bus_ocp_alm_ma);
	of_property_read_u32(np, "ti,bq2597x,ac-ovp-threshold",
			     &bq->cfg.ac_ovp_v);
}

static int bq25970_probe(struct i2c_client *client)
{
	struct power_supply_config psy_cfg = {};
	struct bq25970_dev *bq;
	int ret;

	bq = devm_kzalloc(&client->dev, sizeof(*bq), GFP_KERNEL);
	if (!bq)
		return -ENOMEM;

	bq->dev = &client->dev;
	bq->client = client;
	mutex_init(&bq->lock);
	i2c_set_clientdata(client, bq);

	bq->regmap = devm_regmap_init_i2c(client, &bq25970_regmap_config);
	if (IS_ERR(bq->regmap))
		return dev_err_probe(bq->dev, PTR_ERR(bq->regmap),
				     "failed to init regmap\n");

	ret = bq25970_detect_device(bq);
	if (ret < 0)
		return dev_err_probe(bq->dev, ret,
				     "failed to detect charge pump\n");

	bq25970_parse_dt(bq);

	ret = bq25970_init_device(bq);
	if (ret < 0)
		return dev_err_probe(bq->dev, ret,
				     "failed to init charge pump\n");

	psy_cfg.drv_data = bq;
	psy_cfg.fwnode = dev_fwnode(bq->dev);
	bq->psy = devm_power_supply_register(bq->dev, &bq25970_psy_desc,
					     &psy_cfg);
	if (IS_ERR(bq->psy))
		return dev_err_probe(bq->dev, PTR_ERR(bq->psy),
				     "failed to register power supply\n");

	INIT_DELAYED_WORK(&bq->pps_work, bq25970_pps_work);

	if (client->irq > 0) {
		ret = devm_request_threaded_irq(bq->dev, client->irq, NULL,
						bq25970_irq_handler,
						IRQF_TRIGGER_FALLING | IRQF_ONESHOT,
						"bq25970-irq", bq);
		if (ret < 0)
			dev_warn(bq->dev, "failed to request irq %d: %d\n",
				 client->irq, ret);
	}

	bq->psy_nb.notifier_call = bq25970_psy_notifier;
	ret = power_supply_reg_notifier(&bq->psy_nb);
	if (ret < 0)
		return ret;

	schedule_delayed_work(&bq->pps_work, msecs_to_jiffies(2000));
	return 0;
}

static void bq25970_remove(struct i2c_client *client)
{
	struct bq25970_dev *bq = i2c_get_clientdata(client);

	power_supply_unreg_notifier(&bq->psy_nb);
	cancel_delayed_work_sync(&bq->pps_work);

	mutex_lock(&bq->lock);
	bq25970_stop_pps_locked(bq, "driver remove");
	mutex_unlock(&bq->lock);

	if (bq->batt_psy)
		power_supply_put(bq->batt_psy);
	if (bq->main_psy)
		power_supply_put(bq->main_psy);
	if (bq->tcpm_psy)
		power_supply_put(bq->tcpm_psy);
}

static void bq25970_shutdown(struct i2c_client *client)
{
	struct bq25970_dev *bq = i2c_get_clientdata(client);

	cancel_delayed_work_sync(&bq->pps_work);
	mutex_lock(&bq->lock);
	bq25970_stop_pps_locked(bq, "shutdown");
	mutex_unlock(&bq->lock);
}

static const struct of_device_id bq25970_of_match[] = {
	{ .compatible = "ti,bq25970" },
	{ .compatible = "ti,bq2597x-standalone" },
	{ }
};
MODULE_DEVICE_TABLE(of, bq25970_of_match);

static const struct i2c_device_id bq25970_id[] = {
	{ "bq25970" },
	{ "bq2597x-standalone" },
	{ }
};
MODULE_DEVICE_TABLE(i2c, bq25970_id);

static struct i2c_driver bq25970_driver = {
	.driver = {
		.name = "bq25970-charger",
		.of_match_table = bq25970_of_match,
	},
	.probe = bq25970_probe,
	.remove = bq25970_remove,
	.shutdown = bq25970_shutdown,
	.id_table = bq25970_id,
};
module_i2c_driver(bq25970_driver);

MODULE_DESCRIPTION("TI BQ25970 / SC8551 / NU2105 Charge Pump Driver");
MODULE_LICENSE("GPL");
