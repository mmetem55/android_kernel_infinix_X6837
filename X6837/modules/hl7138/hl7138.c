// SPDX-License-Identifier: GPL-2.0
/*
 * HL7138 / HL7139 switched-capacitor (divider) charger driver.
 *
 * Reconstructed from the Transsion X6837 hl7138.ko (version 1.0.7_MTK, author
 * ShuFan Lee <shufan_lee@richtek.com>).  Register accesses, retry policy,
 * log strings and the descriptor tables are taken from the binary; names of
 * helper functions that survive in the symbol table are kept verbatim.
 *
 * Needs the Transsion flavour of charger_class (extra charger_ops members).
 */

#include <linux/module.h>
#include <linux/init.h>
#include <linux/delay.h>
#include <linux/err.h>
#include <linux/i2c.h>
#include <linux/interrupt.h>
#include <linux/kthread.h>
#include <linux/mutex.h>
#include <linux/of.h>
#include <linux/of_gpio.h>
#include <linux/gpio/consumer.h>
#include <linux/pm_runtime.h>
#include <linux/pm_wakeup.h>
#include <linux/slab.h>
#include <linux/string.h>
#include <linux/sysfs.h>
#include <linux/wait.h>
#include <linux/workqueue.h>

#include "charger_class.h"

#define HL7138_DRV_VERSION	"1.0.7_MTK"

/* Chip types, read back from DEVICE_ID/reg 0x06 bits [2:1] */
enum hl7138_type {
	HL7138_TYPE_STANDALONE,
	HL7138_TYPE_STANDALONE1,
	HL7138_TYPE_SLAVE,
	HL7138_TYPE_MASTER,
	HL7138_TYPE_MAX,
};

/* DEVICE_ID[3:0]: this driver binds to both of them */
#define HL7138_ID_A		3
#define HL7138_ID_B		10

#define HL7138_REG_DEVICE_ID	0x00
#define HL7138_REG_INT_MASK	0x02
#define HL7138_REG_DEV_INFO	0x06
#define HL7138_REG_VBATOVP	0x08
#define HL7138_REG_IBATOCP	0x0A
#define HL7138_REG_VBUSOVP	0x0B
#define HL7138_REG_IBUSOCP	0x0E
#define HL7138_REG_CTRL_12	0x12
#define HL7138_REG_UCP		0x13
#define HL7138_REG_WDT		0x14
#define HL7138_REG_DPDM_15	0x15
#define HL7138_REG_DPDM_16	0x16
#define HL7138_REG_DPDM_19	0x19
#define HL7138_REG_DPDM_1A	0x1A
#define HL7138_REG_ADC_EN	0x40
#define HL7138_REG_PROT_A0	0xA0
#define HL7138_REG_PROT_A7	0xA7

#define HL7138_CHG_EN		0x80	/* reg 0x12 */
#define HL7138_ADC_EN		0x01	/* reg 0x40 */
#define HL7138_WDT_DIS		0x08	/* reg 0x14 */

/* number of interrupt status registers and their layout */
#define HL7138_NR_STAT_REGS	5
#define HL7138_NR_IRQS		22
#define HL7138_I2C_RETRIES	5

/* bits of chip->status / chip->irq_pending, one per hl7138_irq_tbl entry */
#define HL7138_STS_VIN_OVP	BIT(4)
#define HL7138_STS_VBAT_OVP	BIT(8)
#define HL7138_STS_VOUT_OVP	BIT(9)
#define HL7138_STS_IIN_OCP	BIT(13)
#define HL7138_STS_FET_SHORT	BIT(17)
#define HL7138_STS_CFLY_SHORT	BIT(18)
#define HL7138_STS_CHG_ERR	(HL7138_STS_VIN_OVP | HL7138_STS_VBAT_OVP | \
				 HL7138_STS_VOUT_OVP | HL7138_STS_IIN_OCP | \
				 HL7138_STS_FET_SHORT | HL7138_STS_CFLY_SHORT)

/* bits of chip->notify_flags (consumed by the notify thread) */
#define HL7138_NOTIFY_IBUSUCP	BIT(0)
#define HL7138_NOTIFY_IBUSOCP	BIT(1)
#define HL7138_NOTIFY_VBUSOVP	BIT(2)
#define HL7138_NOTIFY_IBATOCP	BIT(3)
#define HL7138_NOTIFY_VBATOVP	BIT(4)
#define HL7138_NOTIFY_VOUTOVP	BIT(5)
#define HL7138_NOTIFY_VDROVP	BIT(6)

/* devicetree driven defaults + overrides, 0x58 bytes in the binary */
struct hl7138_desc {
	const char *chg_name;		/* 0x00 */
	const char *rm_name;		/* 0x08 */
	u8 rm_slave_addr;		/* 0x10 */
	u32 vbatovp;			/* 0x14, uV */
	u32 ibatocp;			/* 0x18, uA */
	u32 vbusovp;			/* 0x1c, uV */
	u32 ibusocp;			/* 0x20, uA */
	u32 unk_24;			/* 0x24, default 11000000, not referenced */
	u32 wdt;			/* 0x28, us */
	u32 unk_2c;			/* 0x2c, default 1, not referenced */
	u32 gpp_conf;			/* 0x30 */
	bool state_chg_i_masked;	/* 0x34 */
	bool reg_i_masked;	/* 0x35 */
	bool ts_temp_i_masked;	/* 0x36 */
	bool v_ok_i_masked;	/* 0x37 */
	bool cur_i_masked;	/* 0x38 */
	bool short_i_masked;	/* 0x39 */
	bool wdog_i_masked;	/* 0x3a */
	bool protocol_i_masked;	/* 0x3b */
	bool charge_mode;	/* 0x3c */
	bool vbat_reg_dis;	/* 0x3d */
	bool ibat_reg_dis;	/* 0x3e */
	bool iin_reg_dis;	/* 0x3f */
	bool track_ov_dis;	/* 0x40 */
	bool track_uv_dis;	/* 0x41 */
	bool vbatovp_dis;	/* 0x42 */
	bool ibatocp_dis;	/* 0x43 */
	bool ibusocp_dis;	/* 0x44 */
	bool wdt_dis;	/* 0x45 */
	u8 unk_46[4];	/* 0x46, not referenced */
	bool voutovp_dis;	/* 0x4a */
	bool ibusadc_dis;	/* 0x4b */
	bool vbusadc_dis;	/* 0x4c */
	u8 unk_4d[1];	/* 0x4d, not referenced */
	bool voutadc_dis;	/* 0x4e */
	bool vbatadc_dis;	/* 0x4f */
	bool ibatadc_dis;	/* 0x50 */
	u8 unk_51[2];	/* 0x51, not referenced */
	bool tdieadc_dis;	/* 0x53 */
	u8 unk_54[4];	/* 0x54, not referenced */
};

struct hl7138_chip {
	struct device *dev;
	struct i2c_client *client;
	struct mutex io_lock;
	struct mutex adc_lock;
	struct mutex stat_lock;
	struct work_struct state_work;
	struct mutex hm_lock;
	struct mutex suspend_lock;
	struct mutex notify_lock;
	struct charger_device *chg_dev;
	struct charger_properties chg_props;
	struct hl7138_desc *desc;
	struct gpio_desc *irq_gpio;
	int ta_i2c_gpio;
	struct task_struct *notify_task;
	int irq;
	u32 notify_flags;
	u32 rfc_control_type;
	u8 rev;
	u32 irq_pending;
	u32 status;
	u32 type;
	u8 wdt_flag;		/* WDT currently armed (reg 0x14 bit3 clear) */
	u8 chg_en;
	bool notify_disable;
	bool leve_shift_disable;
	wait_queue_head_t wq;
	u32 id;
	int rfc_resetting;
};

struct hl7138_desc_prop {
	const char *name;
	size_t offset;
	u8 reg;
	u8 shift;
	u8 mask;
	u8 (*toreg)(u32 val);
	u8 add;
};

struct hl7138_irq_desc {
	const char *name;
	int (*handler)(struct hl7138_chip *chip);
	u8 idx_set;	/* index into the values read from hl7138_reg_sf[] */
	u8 idx_clr;
	u8 mask_set;
	u8 mask_clr;
	u32 bit;
};

static const char * const hl7138_type_name[HL7138_TYPE_MAX] = {
	"standalone", "standalone", "slave", "master",
};

static const struct hl7138_desc hl7138_desc_defval = {
	.chg_name = "divider_charger",
	.rm_name = "hl7138",
	.rm_slave_addr = 0x66,
	.vbatovp = 4350000,
	.ibatocp = 8100000,
	.vbusovp = 8900000,
	.ibusocp = 4250000,
	.unk_24 = 11000000,
	.wdt = 500000,
	.unk_2c = 1,
	.gpp_conf = 1,
	.state_chg_i_masked = true,
	.reg_i_masked = true,
	.ts_temp_i_masked = true,
	.v_ok_i_masked = true,
	.cur_i_masked = true,
	.short_i_masked = true,
	.wdog_i_masked = true,
	.protocol_i_masked = true,
	.vbat_reg_dis = true,
	.ibat_reg_dis = true,
	.iin_reg_dis = true,
	.track_ov_dis = true,
	.track_uv_dis = true,
};

/* status registers read by __hl7138_update_status(), in table index order */
static const u8 hl7138_reg_sf[HL7138_NR_STAT_REGS] = { 0x01, 0x03, 0x04, 0x05, 0x06 };

static const char * const hl7138_adc_name[] = {
	"Vbus", "Ibus", "Vbat", "Ibat", "VTS", "Vout", "TDie",
};

/* hardware ADC index -> accuracy (uV/uA/mdegC as the vendor driver reports) */
static const u32 hl7138_adc_accuracy_tbl[] = {
	35000, 150000, 20000, 200000, 35000, 20000, 4,
};

/* ADC data registers: 'B', 'D', 'F', 'H', 'J', 'L', 'N' */
static const u8 hl7138_adc_reg[] = "BDFHJLN";

#define HL7138_ADC_VALID_MASK	0x63d	/* channels 0,2,3,4,5,9,10 */

/* charger_class adc_channel -> hardware ADC index */
static const u8 hl7138_adc_map[ADC_CHANNEL_VTS + 1] = {
	[ADC_CHANNEL_VBUS]	= 0,
	[ADC_CHANNEL_VBAT]	= 2,
	[ADC_CHANNEL_IBUS]	= 1,
	[ADC_CHANNEL_IBAT]	= 3,
	[ADC_CHANNEL_TEMP_JC]	= 6,
	[ADC_CHANNEL_VOUT]	= 5,
	[ADC_CHANNEL_VTS]	= 4,
};

/* ---------------------------------------------------------------------- */
/* raw I2C access.  *_i2c_read8/write8 expect chip->io_lock to be held.     */
/* ---------------------------------------------------------------------- */

static int __hl7138_i2c_write8(struct hl7138_chip *chip, u8 reg, u8 data)
{
	int i, ret = 0;

	for (i = 0; i < HL7138_I2C_RETRIES; i++) {
		pm_stay_awake(chip->dev);
		mutex_lock(&chip->suspend_lock);
		ret = i2c_smbus_write_i2c_block_data(chip->client, reg, 1,
						     &data);
		mutex_unlock(&chip->suspend_lock);
		pm_relax(chip->dev);
		if (ret >= 0)
			return 0;
		usleep_range(10, 15);
	}
	dev_err(chip->dev, "%s I2CW[0x%02X] = 0x%02X fail\n", __func__, reg,
		data);
	return ret;
}

static int __hl7138_i2c_read8(struct hl7138_chip *chip, u8 reg, u8 *data)
{
	int i, ret = 0;

	for (i = 0; i < HL7138_I2C_RETRIES; i++) {
		pm_stay_awake(chip->dev);
		mutex_lock(&chip->suspend_lock);
		ret = i2c_smbus_read_i2c_block_data(chip->client, reg, 1, data);
		mutex_unlock(&chip->suspend_lock);
		pm_relax(chip->dev);
		if (ret >= 0)
			return 0;
		usleep_range(10, 15);
	}
	dev_err(chip->dev, "%s I2CR[0x%02X] fail\n", __func__, reg);
	return ret;
}

/* read-modify-write of one register: reg = (reg & ~clr) | set */
static int hl7138_modify(struct hl7138_chip *chip, u8 reg, u8 clr, u8 set)
{
	u8 data = 0;
	int ret;

	mutex_lock(&chip->io_lock);
	ret = __hl7138_i2c_read8(chip, reg, &data);
	if (ret >= 0) {
		data = (data & ~clr) | set;
		ret = __hl7138_i2c_write8(chip, reg, data);
	}
	mutex_unlock(&chip->io_lock);
	return ret < 0 ? ret : 0;
}

static int hl7138_set_bits(struct hl7138_chip *chip, u8 reg, u8 mask)
{
	return hl7138_modify(chip, reg, 0, mask);
}

static int hl7138_clr_bits(struct hl7138_chip *chip, u8 reg, u8 mask)
{
	return hl7138_modify(chip, reg, mask, 0);
}

static int hl7138_write(struct hl7138_chip *chip, u8 reg, u8 data)
{
	int ret;

	mutex_lock(&chip->io_lock);
	ret = __hl7138_i2c_write8(chip, reg, data);
	mutex_unlock(&chip->io_lock);
	return ret;
}

static int hl7138_read(struct hl7138_chip *chip, u8 reg, u8 *data)
{
	int ret;

	mutex_lock(&chip->io_lock);
	ret = __hl7138_i2c_read8(chip, reg, data);
	mutex_unlock(&chip->io_lock);
	return ret;
}

/* ---------------------------------------------------------------------- */
/* unit conversions                                                        */
/* ---------------------------------------------------------------------- */

static u8 hl7138_vbatovp_toreg(u32 uV)
{
	if (uV < 4000001)
		return 0;
	if (uV < 4600000)
		return (uV - 4000000) / 10000;
	return 0x3c;
}

static u8 hl7138_ibatocp_toreg(u32 uA)
{
	if (uA < 2000001)
		return 0;
	if (uA < 6600000)
		return (uA - 1900000) / 100000;
	return 0x2e;
}

static u8 hl7138_vbusovp_toreg(u32 uV)
{
	if (uV < 4000001)
		return 0;
	if (uV < 19000000)
		return (uV - 3000000) / 1000000;
	return 0xf;
}

static u8 hl7138_ibusocp_toreg(u32 uA)
{
	if (uA < 1000001)
		return 0;
	if (uA < 3500000)
		return (uA - 950000) / 50000;
	return 0x32;
}

static u8 hl7138_wdt_toreg(u32 us)
{
	if (us < 500000)
		return 0;
	if (us < 1000000)
		return 1;
	if (us < 2000000)
		return 2;
	if (us < 5000000)
		return 3;
	if (us < 10000000)
		return 4;
	if (us < 20000000)
		return 5;
	if (us < 40000000)
		return 6;
	return 7;
}

/* ---------------------------------------------------------------------- */
/* descriptor tables (reg/shift/mask of every devicetree property)         */
/* ---------------------------------------------------------------------- */

static const struct hl7138_desc_prop hl7138_dtprops_u32[] = {
	{ "vbatovp", offsetof(struct hl7138_desc, vbatovp), 0x08, 0, 0x3F, hl7138_vbatovp_toreg, 0 },
	{ "ibatocp", offsetof(struct hl7138_desc, ibatocp), 0x0A, 0, 0x3F, hl7138_ibatocp_toreg, 0 },
	{ "vbusovp", offsetof(struct hl7138_desc, vbusovp), 0x0B, 0, 0x0F, hl7138_vbusovp_toreg, 0 },
	{ "ibusocp", offsetof(struct hl7138_desc, ibusocp), 0x0E, 0, 0x3F, hl7138_ibusocp_toreg, 0 },
	{ "wdt", offsetof(struct hl7138_desc, wdt), 0x14, 0, 0x07, hl7138_wdt_toreg, 0 },
	{ "gpp_conf", offsetof(struct hl7138_desc, gpp_conf), 0x15, 0, 0x03, NULL, 0 },
};

static const struct hl7138_desc_prop hl7138_dtprops_bool[] = {
	{ "state_chg_i_masked", offsetof(struct hl7138_desc, state_chg_i_masked), 0x02, 7, 0x80, NULL, 0 },
	{ "reg_i_masked", offsetof(struct hl7138_desc, reg_i_masked), 0x02, 6, 0x40, NULL, 0 },
	{ "ts_temp_i_masked", offsetof(struct hl7138_desc, ts_temp_i_masked), 0x02, 5, 0x20, NULL, 0 },
	{ "v_ok_i_masked", offsetof(struct hl7138_desc, v_ok_i_masked), 0x02, 4, 0x10, NULL, 0 },
	{ "cur_i_masked", offsetof(struct hl7138_desc, cur_i_masked), 0x02, 3, 0x08, NULL, 0 },
	{ "short_i_masked", offsetof(struct hl7138_desc, short_i_masked), 0x02, 2, 0x04, NULL, 0 },
	{ "wdog_i_masked", offsetof(struct hl7138_desc, wdog_i_masked), 0x02, 1, 0x02, NULL, 0 },
	{ "protocol_i_masked", offsetof(struct hl7138_desc, protocol_i_masked), 0x02, 0, 0x01, NULL, 0 },
	{ "charge_mode", offsetof(struct hl7138_desc, charge_mode), 0x15, 7, 0x80, NULL, 0 },
	{ "vbat_reg_dis", offsetof(struct hl7138_desc, vbat_reg_dis), 0x11, 7, 0x80, NULL, 0 },
	{ "ibat_reg_dis", offsetof(struct hl7138_desc, ibat_reg_dis), 0x11, 6, 0x40, NULL, 0 },
	{ "iin_reg_dis", offsetof(struct hl7138_desc, iin_reg_dis), 0x10, 6, 0x40, NULL, 0 },
	{ "vbatovp_dis", offsetof(struct hl7138_desc, vbatovp_dis), 0x08, 7, 0x80, NULL, 0 },
	{ "ibatocp_dis", offsetof(struct hl7138_desc, ibatocp_dis), 0x0A, 7, 0x80, NULL, 0 },
	{ "ibusocp_dis", offsetof(struct hl7138_desc, ibusocp_dis), 0x0E, 7, 0x80, NULL, 0 },
	{ "track_ov_dis", offsetof(struct hl7138_desc, track_ov_dis), 0x16, 7, 0x80, NULL, 0 },
	{ "track_uv_dis", offsetof(struct hl7138_desc, track_uv_dis), 0x16, 6, 0x40, NULL, 0 },
	{ "wdt_dis", offsetof(struct hl7138_desc, wdt_dis), 0x14, 3, 0x08, NULL, 0 },
	{ "voutovp_dis", offsetof(struct hl7138_desc, voutovp_dis), 0x13, 5, 0x20, NULL, 0 },
	{ "ibusadc_dis", offsetof(struct hl7138_desc, ibusadc_dis), 0x41, 6, 0x40, NULL, 0 },
	{ "tdieadc_dis", offsetof(struct hl7138_desc, tdieadc_dis), 0x41, 2, 0x04, NULL, 0 },
	{ "ibatadc_dis", offsetof(struct hl7138_desc, ibatadc_dis), 0x41, 4, 0x10, NULL, 0 },
	{ "vbatadc_dis", offsetof(struct hl7138_desc, vbatadc_dis), 0x41, 5, 0x20, NULL, 0 },
	{ "voutadc_dis", offsetof(struct hl7138_desc, voutadc_dis), 0x41, 1, 0x02, NULL, 0 },
	{ "vbusadc_dis", offsetof(struct hl7138_desc, vbusadc_dis), 0x41, 7, 0x80, NULL, 0 },
};

/* ---------------------------------------------------------------------- */
/* interrupt handling                                                      */
/* ---------------------------------------------------------------------- */

/* queue a notification for the notify thread */
static void hl7138_queue_notify(struct hl7138_chip *chip, u32 flag)
{
	dev_info(chip->dev, "notify disable = %d\n", chip->notify_disable);
	if (!chip->notify_disable) {
		mutex_lock(&chip->notify_lock);
		chip->notify_flags |= flag;
		mutex_unlock(&chip->notify_lock);
	}
}

static int hl7138_state_chg_sts_irq_handler(struct hl7138_chip *chip)
{
	dev_info(chip->dev, "%s\n", __func__);
	return 0;
}

static int hl7138_reg_sts_irq_handler(struct hl7138_chip *chip)
{
	dev_info(chip->dev, "%s\n", __func__);
	return 0;
}

static int hl7138_ts_temp_sts_irq_handler(struct hl7138_chip *chip)
{
	dev_info(chip->dev, "%s %d\n", __func__, (chip->status >> 2) & 1);
	return 0;
}

static int hl7138_v_not_ok_sts_irq_handler(struct hl7138_chip *chip)
{
	dev_info(chip->dev, "%s\n", __func__);
	return 0;
}

static int hl7138_vin_ovp_sts_irq_handler(struct hl7138_chip *chip)
{
	dev_info(chip->dev, "%s\n", __func__);
	hl7138_queue_notify(chip, HL7138_NOTIFY_VBUSOVP);
	return 0;
}

static int hl7138_vin_uvlo_sts_irq_handler(struct hl7138_chip *chip)
{
	dev_info(chip->dev, "%s\n", __func__);
	return 0;
}

static int hl7138_track_ov_sts_irq_handler(struct hl7138_chip *chip)
{
	dev_info(chip->dev, "%s\n", __func__);
	return 0;
}

static int hl7138_track_uv_sts_irq_handler(struct hl7138_chip *chip)
{
	dev_info(chip->dev, "%s %d\n", __func__, (chip->status >> 7) & 1);
	return 0;
}

static int hl7138_vbat_ovp_sts_irq_handler(struct hl7138_chip *chip)
{
	dev_info(chip->dev, "%s %d\n", __func__, (chip->status >> 8) & 1);
	hl7138_queue_notify(chip, HL7138_NOTIFY_VBATOVP);
	return 0;
}

static int hl7138_vout_ovp_sts_irq_handler(struct hl7138_chip *chip)
{
	dev_info(chip->dev, "%s\n", __func__);
	hl7138_queue_notify(chip, HL7138_NOTIFY_VOUTOVP);
	return 0;
}

static int hl7138_pmic_qual_sts_irq_handler(struct hl7138_chip *chip)
{
	dev_info(chip->dev, "%s\n", __func__);
	return 0;
}

static int hl7138_vubs_uv_sts_irq_handler(struct hl7138_chip *chip)
{
	dev_info(chip->dev, "%s\n", __func__);
	return 0;
}

static int hl7138_cur_sts_irq_handler(struct hl7138_chip *chip)
{
	dev_info(chip->dev, "%s %d\n", __func__, (chip->status >> 12) & 1);
	return 0;
}

static int hl7138_iin_ocp_sts_irq_handler(struct hl7138_chip *chip)
{
	dev_info(chip->dev, "%s %d\n", __func__, (chip->status >> 13) & 1);
	hl7138_queue_notify(chip, HL7138_NOTIFY_IBUSOCP);
	return 0;
}

static int hl7138_ibat_ocp_sts_irq_handler(struct hl7138_chip *chip)
{
	dev_info(chip->dev, "%s\n", __func__);
	hl7138_queue_notify(chip, HL7138_NOTIFY_IBATOCP);
	return 0;
}

static int hl7138_iin_ucp_sts_irq_handler(struct hl7138_chip *chip)
{
	dev_info(chip->dev, "%s\n", __func__);
	hl7138_queue_notify(chip, HL7138_NOTIFY_IBUSUCP);
	return 0;
}

static int hl7138_short_sts_irq_handler(struct hl7138_chip *chip)
{
	dev_info(chip->dev, "%s\n", __func__);
	return 0;
}

static int hl7138_fet_short_sts_irq_handler(struct hl7138_chip *chip)
{
	dev_info(chip->dev, "%s\n", __func__);
	return 0;
}

static int hl7138_cfly_short_sts_irq_handler(struct hl7138_chip *chip)
{
	dev_info(chip->dev, "%s\n", __func__);
	return 0;
}

static int hl7138_wdog_sts_irq_handler(struct hl7138_chip *chip)
{
	dev_info(chip->dev, "%s\n", __func__);
	return 0;
}

static int hl7138_dev_mode_sts_irq_handler(struct hl7138_chip *chip)
{
	dev_info(chip->dev, "%s\n", __func__);
	return 0;
}

static int hl7138_thsd_sts_irq_handler(struct hl7138_chip *chip)
{
	dev_info(chip->dev, "%s\n", __func__);
	return 0;
}

/*
 * Note: fet_short_sts is bit 7 in the vendor table, the same bit as
 * track_uv_sts (bit 17 would be the "natural" value).  Kept as found.
 */
static const struct hl7138_irq_desc hl7138_irq_map_tbl[HL7138_NR_IRQS] = {
	{ "state_chg_sts", hl7138_state_chg_sts_irq_handler, 0, 1, 0x80, 0xC0, 0 },
	{ "reg_sts", hl7138_reg_sts_irq_handler, 0, 1, 0x40, 0x3C, 1 },
	{ "ts_temp_sts", hl7138_ts_temp_sts_irq_handler, 0, 1, 0x20, 0x02, 2 },
	{ "v_not_ok_sts", hl7138_v_not_ok_sts_irq_handler, 0, 2, 0x10, 0x10, 3 },
	{ "vin_ovp_sts", hl7138_vin_ovp_sts_irq_handler, 3, 3, 0x80, 0x80, 4 },
	{ "vin_uvlo_sts", hl7138_vin_uvlo_sts_irq_handler, 3, 3, 0x40, 0x40, 5 },
	{ "track_ov_sts", hl7138_track_ov_sts_irq_handler, 3, 3, 0x20, 0x20, 6 },
	{ "track_uv_sts", hl7138_track_uv_sts_irq_handler, 3, 3, 0x10, 0x10, 7 },
	{ "vbat_ovp_sts", hl7138_vbat_ovp_sts_irq_handler, 3, 3, 0x08, 0x08, 8 },
	{ "vout_ovp_sts", hl7138_vout_ovp_sts_irq_handler, 3, 3, 0x04, 0x04, 9 },
	{ "pmic_qual_sts", hl7138_pmic_qual_sts_irq_handler, 3, 3, 0x02, 0x02, 10 },
	{ "vubs_uv_sts", hl7138_vubs_uv_sts_irq_handler, 3, 3, 0x01, 0x01, 11 },
	{ "cur_sts", hl7138_cur_sts_irq_handler, 0, 2, 0x08, 0x08, 12 },
	{ "iin_ocp_sts", hl7138_iin_ocp_sts_irq_handler, 4, 4, 0x80, 0x80, 13 },
	{ "ibat_ocp_sts", hl7138_ibat_ocp_sts_irq_handler, 4, 4, 0x40, 0x40, 14 },
	{ "iin_ucp_sts", hl7138_iin_ucp_sts_irq_handler, 4, 4, 0x20, 0x20, 15 },
	{ "short_sts", hl7138_short_sts_irq_handler, 0, 2, 0x04, 0x04, 16 },
	{ "fet_short_sts", hl7138_fet_short_sts_irq_handler, 4, 4, 0x10, 0x10, 7 },
	{ "cfly_short_sts", hl7138_cfly_short_sts_irq_handler, 4, 4, 0x08, 0x08, 18 },
	{ "wdog_sts", hl7138_wdog_sts_irq_handler, 0, 2, 0x02, 0x02, 19 },
	{ "dev_mode_sts", hl7138_dev_mode_sts_irq_handler, 4, 4, 0x06, 0x06, 20 },
	{ "thsd_sts", hl7138_thsd_sts_irq_handler, 4, 4, 0x01, 0x01, 21 },
};

static void __hl7138_update_status(struct hl7138_chip *chip)
{
	u8 buf[HL7138_NR_STAT_REGS] = { 0 };
	u32 status = chip->status;
	int i;

	for (i = 0; i < HL7138_NR_STAT_REGS; i++) {
		mutex_lock(&chip->io_lock);
		__hl7138_i2c_read8(chip, hl7138_reg_sf[i], &buf[i]);
		mutex_unlock(&chip->io_lock);
	}

	for (i = 0; i < HL7138_NR_IRQS; i++) {
		const struct hl7138_irq_desc *e = &hl7138_irq_map_tbl[i];
		u32 bit = BIT(e->bit);

		if (e->mask_set & buf[e->idx_set])
			chip->irq_pending |= bit;
		if (e->mask_clr & buf[e->idx_clr])
			status |= bit;
		else
			status &= ~bit;
	}
	chip->status = status;
}

static void hl7138_state_update_handler(struct work_struct *work)
{
	struct hl7138_chip *chip = container_of(work, struct hl7138_chip,
						state_work);
	int i;

	mutex_lock(&chip->stat_lock);
	__hl7138_update_status(chip);
	for (i = 0; i < HL7138_NR_IRQS; i++) {
		const struct hl7138_irq_desc *e = &hl7138_irq_map_tbl[i];

		if (chip->irq_pending & BIT(e->bit))
			e->handler(chip);
	}
	chip->irq_pending = 0;
	wake_up_interruptible(&chip->wq);
	mutex_unlock(&chip->stat_lock);
}

static irqreturn_t hl7138_irq_handler(int irq, void *data)
{
	struct hl7138_chip *chip = data;

	queue_work(system_wq, &chip->state_work);
	return IRQ_HANDLED;
}

static int hl7138_notify_task_threadfn(void *data)
{
	struct hl7138_chip *chip = data;

	while (!kthread_should_stop()) {
		wait_event_interruptible(chip->wq, chip->notify_flags ||
					 kthread_should_stop());
		if (kthread_should_stop())
			break;

		mutex_lock(&chip->notify_lock);
		if (chip->notify_flags & HL7138_NOTIFY_IBUSUCP) {
			chip->notify_flags &= ~HL7138_NOTIFY_IBUSUCP;
			mutex_unlock(&chip->notify_lock);
			charger_dev_notify(chip->chg_dev,
					   CHARGER_DEV_NOTIFY_IBUSUCP_FALL);
			mutex_lock(&chip->notify_lock);
		}
		if (chip->notify_flags & HL7138_NOTIFY_IBUSOCP) {
			chip->notify_flags &= ~HL7138_NOTIFY_IBUSOCP;
			mutex_unlock(&chip->notify_lock);
			charger_dev_notify(chip->chg_dev,
					   CHARGER_DEV_NOTIFY_IBUSOCP);
			mutex_lock(&chip->notify_lock);
		}
		if (chip->notify_flags & HL7138_NOTIFY_VBUSOVP) {
			chip->notify_flags &= ~HL7138_NOTIFY_VBUSOVP;
			mutex_unlock(&chip->notify_lock);
			charger_dev_notify(chip->chg_dev,
					   CHARGER_DEV_NOTIFY_VBUS_OVP);
			mutex_lock(&chip->notify_lock);
		}
		if (chip->notify_flags & HL7138_NOTIFY_IBATOCP) {
			chip->notify_flags &= ~HL7138_NOTIFY_IBATOCP;
			mutex_unlock(&chip->notify_lock);
			charger_dev_notify(chip->chg_dev,
					   CHARGER_DEV_NOTIFY_IBATOCP);
			mutex_lock(&chip->notify_lock);
		}
		if (chip->notify_flags & HL7138_NOTIFY_VBATOVP) {
			chip->notify_flags &= ~HL7138_NOTIFY_VBATOVP;
			mutex_unlock(&chip->notify_lock);
			charger_dev_notify(chip->chg_dev,
					   CHARGER_DEV_NOTIFY_BAT_OVP);
			mutex_lock(&chip->notify_lock);
		}
		if (chip->notify_flags & HL7138_NOTIFY_VOUTOVP) {
			chip->notify_flags &= ~HL7138_NOTIFY_VOUTOVP;
			mutex_unlock(&chip->notify_lock);
			charger_dev_notify(chip->chg_dev,
					   CHARGER_DEV_NOTIFY_VOUTOVP);
			mutex_lock(&chip->notify_lock);
		}
		if (chip->notify_flags & HL7138_NOTIFY_VDROVP) {
			chip->notify_flags &= ~HL7138_NOTIFY_VDROVP;
			mutex_unlock(&chip->notify_lock);
			charger_dev_notify(chip->chg_dev,
					   CHARGER_DEV_NOTIFY_VDROVP);
			mutex_lock(&chip->notify_lock);
		}
		mutex_unlock(&chip->notify_lock);
	}
	return 0;
}

/* ---------------------------------------------------------------------- */
/* sysfs                                                                   */
/* ---------------------------------------------------------------------- */

static ssize_t hl7138_show_reg(struct device *dev,
			       struct device_attribute *attr, char *buf)
{
	struct hl7138_chip *chip = dev_get_drvdata(dev);
	ssize_t len = 0;
	u8 data = 0;
	u32 reg;

	for (reg = 0x00; reg < 0x1b; reg++) {
		hl7138_read(chip, reg, &data);
		len += sysfs_emit_at(buf, len, "reg:0x%02X=0x%02X\n", reg,
				     data);
		dev_info(chip->dev, "%s 0x%x=0x%x\n", __func__, reg, data);
	}
	for (reg = 0x40; reg < 0x50; reg++) {
		hl7138_read(chip, reg, &data);
		len += sysfs_emit_at(buf, len, "reg:0x%02X=0x%02X\n", reg,
				     data);
		dev_info(chip->dev, "%s 0x%x=0x%x\n", __func__, reg, data);
	}
	return len;
}

static ssize_t hl7138_store_reg(struct device *dev,
				struct device_attribute *attr,
				const char *buf, size_t count)
{
	struct hl7138_chip *chip = dev_get_drvdata(dev);
	u32 val[2] = { 0, 0 };

	if (sscanf(buf, "%x %x", &val[0], &val[1]) == 2 &&
	    (val[0] < 0x1b || (val[0] & 0xfffffff0) == 0x40)) {
		hl7138_write(chip, val[0], val[1]);
		dev_info(chip->dev, "%s 0x%x=0x%x\n", __func__, val[0],
			 val[1]);
	}
	return count;
}

static DEVICE_ATTR(show_reg, 0664, hl7138_show_reg, hl7138_store_reg);

/* ---------------------------------------------------------------------- */
/* D+/D- / rfc handling                                                    */
/* ---------------------------------------------------------------------- */

static void hl7138_en_rfc_detect(struct hl7138_chip *chip)
{
	hl7138_clr_bits(chip, HL7138_REG_DPDM_19, 0x01);
	hl7138_set_bits(chip, HL7138_REG_DPDM_1A, 0xc0);
	hl7138_set_bits(chip, HL7138_REG_DPDM_16, 0x38);
	hl7138_set_bits(chip, HL7138_REG_DPDM_16, 0x07);
	hl7138_set_bits(chip, HL7138_REG_DPDM_19, 0x80);
	hl7138_set_bits(chip, HL7138_REG_DPDM_1A, 0x20);
}

static int hl7138_rfc_reset(struct charger_device *chg_dev)
{
	struct hl7138_chip *chip = charger_get_data(chg_dev);
	u8 data = 0;
	int ret;

	dev_info(chip->dev, "%s %d\n", __func__, __LINE__);
	if (chip->rfc_resetting)
		return 0;
	chip->rfc_resetting = 1;

	hl7138_write(chip, HL7138_REG_DPDM_19, 0xfa);
	hl7138_write(chip, HL7138_REG_DPDM_19, 0x00);
	hl7138_write(chip, HL7138_REG_DPDM_1A, 0x00);
	ret = hl7138_write(chip, HL7138_REG_ADC_EN, 0x00);

	hl7138_read(chip, HL7138_REG_DPDM_15, &data);
	dev_info(chip->dev, "%s 0x%x = 0x%x\n", __func__,
		 HL7138_REG_DPDM_15, data);
	if (data & 0xfc) {
		dev_info(chip->dev, "%s DPDM_CFG 0 = %d\n", __func__, 1);
		hl7138_clr_bits(chip, HL7138_REG_DPDM_15, 0x04);
		hl7138_read(chip, HL7138_REG_DPDM_15, &data);
		dev_info(chip->dev, "%s DPDM_CFG 1 = %d\n", __func__,
			 data > 3);
	}

	chip->rfc_resetting = 0;
	return ret < 0 ? ret : 0;
}

static void __hl7138_set_dp_dm(struct hl7138_chip *chip, u32 dp, u32 dm,
			       bool detect)
{
	if (dm == 0 && dp == 0 && chip->chg_dev) {
		hl7138_rfc_reset(chip->chg_dev);
		return;
	}

	if (detect)
		hl7138_en_rfc_detect(chip);

	if (chip->rfc_control_type == 3) {
		dev_info(chip->dev, "%s hl7138 write reg[0x1a] for 0x20\n",
			 __func__);
		hl7138_write(chip, HL7138_REG_DPDM_1A, 0x20);
	}

	/* D+ : reg 0x19 bits [6:5] */
	switch (dp) {
	case DPDM_CTRL_HZ:
		hl7138_modify(chip, HL7138_REG_DPDM_19, 0x60, 0x00);
		break;
	case DPDM_CTRL_0V:
		hl7138_modify(chip, HL7138_REG_DPDM_19, 0x60, 0x20);
		break;
	case DPDM_CTRL_0_6V:
		hl7138_modify(chip, HL7138_REG_DPDM_19, 0x60, 0x40);
		break;
	case DPDM_CTRL_3_3V:
		hl7138_set_bits(chip, HL7138_REG_DPDM_19, 0x02);
		hl7138_set_bits(chip, HL7138_REG_DPDM_19, 0x60);
		break;
	default:
		break;
	}

	/* D- : reg 0x19 bits [4:3] */
	switch (dm) {
	case DPDM_CTRL_HZ:
		hl7138_modify(chip, HL7138_REG_DPDM_19, 0x18, 0x00);
		break;
	case DPDM_CTRL_0V:
		hl7138_modify(chip, HL7138_REG_DPDM_19, 0x18, 0x08);
		break;
	case DPDM_CTRL_0_6V:
		hl7138_modify(chip, HL7138_REG_DPDM_19, 0x18, 0x10);
		break;
	case DPDM_CTRL_3_3V:
		hl7138_set_bits(chip, HL7138_REG_DPDM_19, 0x18);
		break;
	default:
		break;
	}
}

static int hl7138_set_dp_dm(struct charger_device *chg_dev,
			    enum dpdm_ctrl_status dp, enum dpdm_ctrl_status dm,
			    bool detect)
{
	struct hl7138_chip *chip = charger_get_data(chg_dev);

	__hl7138_set_dp_dm(chip, dp, dm, detect);
	dev_info(chip->dev, "%s %d/%d\n", __func__, dp, dm);
	return 0;
}

static int hl7138_get_dp_dm(struct charger_device *chg_dev, bool is_dp)
{
	struct hl7138_chip *chip = charger_get_data(chg_dev);
	u8 data = 0, mask = is_dp ? 0x02 : 0x01;
	int ret;

	ret = hl7138_read(chip, HL7138_REG_DPDM_1A, &data);
	if (ret < 0)
		return ret;
	dev_info(chip->dev, "%s %s:%d\n", __func__, is_dp ? "dp" : "dm",
		 data & mask);
	return !!(data & mask);
}

/*
 * i2c_trans(true) leaves io_lock held on return, i2c_trans(false) releases
 * that hold first (and so unlocks an unlocked mutex when called without a
 * preceding true call).  This lock hand-over is how the vendor driver keeps
 * other register traffic away while the TA is being signalled; kept as is.
 */
static int hl7138_i2c_trans(struct charger_device *chg_dev, bool en)
{
	struct hl7138_chip *chip = charger_get_data(chg_dev);
	int ret;

	dev_info(chip->dev, "%s %d\n", __func__, en);
	if (!en) {
		mutex_unlock(&chip->io_lock);
		mutex_lock(&chip->io_lock);
		ret = __hl7138_i2c_write8(chip, HL7138_REG_DPDM_19, 0xfa);
		mutex_unlock(&chip->io_lock);
		if (ret >= 0)
			ret = 0;
	} else {
		mutex_lock(&chip->io_lock);
		if (chip->rfc_control_type == 3)
			ret = __hl7138_i2c_write8(chip, HL7138_REG_DPDM_19,
						  0xfa);
		else
			ret = __hl7138_i2c_write8(chip, HL7138_REG_DPDM_19,
						  0xfe);
		mutex_unlock(&chip->io_lock);
		mutex_lock(&chip->io_lock);
		if (ret >= 0)
			ret = 0;
	}
	udelay(100);
	return ret;
}

static int hl7138_adc_init(struct charger_device *chg_dev, bool en)
{
	return 0;
}

static int hl7138_reset_ucp(struct charger_device *chg_dev)
{
	struct hl7138_chip *chip = charger_get_data(chg_dev);
	u8 data = 0;
	int ret;

	dev_info(chip->dev, "%s %d\n", __func__, __LINE__);
	mutex_lock(&chip->io_lock);
	ret = __hl7138_i2c_read8(chip, HL7138_REG_UCP, &data);
	if (ret >= 0) {
		data &= 0x3f;
		ret = __hl7138_i2c_write8(chip, HL7138_REG_UCP, data);
	}
	mutex_unlock(&chip->io_lock);
	return ret < 0 ? -EINVAL : 0;
}

/* ---------------------------------------------------------------------- */
/* chip setup                                                              */
/* ---------------------------------------------------------------------- */

static int hl7138_internal_voltage_protection(struct hl7138_chip *chip)
{
	int ret;

	dev_info(chip->dev, "%s\n", __func__);
	ret = hl7138_write(chip, HL7138_REG_PROT_A0, 0xf9);
	if (ret < 0)
		return ret;
	ret = hl7138_write(chip, HL7138_REG_PROT_A0, 0x9f);
	if (ret < 0)
		return ret;
	ret = hl7138_write(chip, HL7138_REG_PROT_A7, 0x04);
	if (ret < 0)
		return ret;
	ret = hl7138_write(chip, HL7138_REG_PROT_A0, 0x00);
	return ret < 0 ? ret : 0;
}

static int hl7138_clear_status(struct hl7138_chip *chip)
{
	u8 data = 0;
	int reg, ret;

	dev_info(chip->dev, "%s\n", __func__);
	for (reg = 1; reg < 8; reg++) {
		ret = hl7138_read(chip, reg, &data);
		if (ret < 0)
			return ret;
	}
	return hl7138_write(chip, HL7138_REG_CTRL_12, 0x51);
}

/* program reg/shift/mask of one descriptor entry with the DT value */
static int hl7138_prop_write(struct hl7138_chip *chip,
			     const struct hl7138_desc_prop *p, u32 val)
{
	u8 mask = p->mask;

	return hl7138_modify(chip, p->reg, mask,
			     mask & (u8)((val + p->add) << (p->shift & 0x1f)));
}

static int __hl7138_init_chip(struct hl7138_chip *chip)
{
	struct hl7138_desc *desc;
	int i, ret;

	dev_info(chip->dev, "%s\n", __func__);

	if (chip->id == HL7138_ID_A) {
		ret = hl7138_clear_status(chip);
		if (ret < 0) {
			dev_err(chip->dev, "%s init chip fail(%d)\n", __func__,
				ret);
			return ret;
		}
	}

	hl7138_clr_bits(chip, HL7138_REG_DPDM_19, 0x01);
	hl7138_set_bits(chip, HL7138_REG_DPDM_1A, 0xc0);
	hl7138_set_bits(chip, HL7138_REG_DPDM_16, 0x38);
	hl7138_set_bits(chip, HL7138_REG_DPDM_16, 0x07);

	if (!chip->leve_shift_disable) {
		hl7138_set_bits(chip, HL7138_REG_DPDM_19, 0x80);
		hl7138_set_bits(chip, HL7138_REG_DPDM_1A, 0x20);
		dev_err(chip->dev,
			"%s leve_shift enable ,chip->leve_shift_disable =%d\n",
			__func__, chip->leve_shift_disable);
	}

	hl7138_modify(chip, HL7138_REG_CTRL_12, 0x78, 0x00);
	hl7138_set_bits(chip, HL7138_REG_CTRL_12, 0x04);

	desc = chip->desc;
	for (i = 0; i < ARRAY_SIZE(hl7138_dtprops_u32); i++) {
		const struct hl7138_desc_prop *p = &hl7138_dtprops_u32[i];
		u32 val = *(u32 *)((u8 *)desc + p->offset);

		if (p->toreg)
			val = p->toreg(val) & 0xff;
		ret = hl7138_prop_write(chip, p, val);
		if (ret < 0)
			return ret;
	}

	if (chip->id == HL7138_ID_A)
		hl7138_internal_voltage_protection(chip);

	for (i = 0; i < ARRAY_SIZE(hl7138_dtprops_bool); i++) {
		const struct hl7138_desc_prop *p = &hl7138_dtprops_bool[i];
		bool val = *((bool *)desc + p->offset);

		ret = hl7138_prop_write(chip, p, val);
		if (ret < 0)
			return ret;
	}

	chip->wdt_flag = !desc->wdt_dis;
	if (desc->wdt_dis)
		return 0;

	/* WDT is only armed while charging, park it until then */
	ret = hl7138_set_bits(chip, HL7138_REG_WDT, HL7138_WDT_DIS);
	if (ret < 0)
		return ret;
	chip->wdt_flag = 0;
	return 0;
}

/* ---------------------------------------------------------------------- */
/* charger_ops                                                             */
/* ---------------------------------------------------------------------- */

static int hl7138_plug_out(struct charger_device *chg_dev)
{
	struct hl7138_chip *chip = charger_get_data(chg_dev);
	u8 r02, r40;
	int i, j;

	dev_info(chip->dev, "%s\n", __func__);
	if (chip->id != HL7138_ID_A)
		return 0;

	r02 = r40 = 0;
	dev_info(chip->dev, "%s\n", "hl7138_reset_func");
	for (i = 0; i < 3; i++) {
		hl7138_write(chip, HL7138_REG_INT_MASK, 0x00);
		hl7138_write(chip, HL7138_REG_ADC_EN, 0x05);
		hl7138_write(chip, HL7138_REG_WDT, 0xc0);
		for (j = 0; j < 15; j++)
			mdelay(1);
		hl7138_read(chip, HL7138_REG_INT_MASK, &r02);
		hl7138_read(chip, HL7138_REG_ADC_EN, &r40);
		dev_info(chip->dev, "%s,reg[02]:%x,reg[40]:%x\n",
			 "hl7138_reset_func", r02, r40);
		if (r02 == 0xff && r40 == 0x00) {
			dev_info(chip->dev, "%s successfully\n",
				 "hl7138_reset_func");
			break;
		}
	}
	return 0;
}

static int hl7138_enable_chg(struct charger_device *chg_dev, bool en)
{
	struct hl7138_chip *chip = charger_get_data(chg_dev);
	u8 data = 0;
	int ret;

	dev_info(chip->dev, "%s %d\n", __func__, en);
	mutex_lock(&chip->adc_lock);

	if (chip->id == HL7138_ID_A) {
		hl7138_read(chip, HL7138_REG_PROT_A7, &data);
		dev_info(chip->dev, "%s reg[0xa7]:%x\n", __func__, data);
		if (data != 0x04) {
			ret = hl7138_internal_voltage_protection(chip);
			if (ret < 0) {
				dev_info(chip->dev,
					 "%s protection voltage fail\n",
					 __func__);
				goto out;
			}
		}
	}

	chip->chg_en = en;
	if (!en) {
		ret = hl7138_clr_bits(chip, HL7138_REG_CTRL_12, HL7138_CHG_EN);
		if (ret >= 0)
			ret = hl7138_clr_bits(chip, HL7138_REG_ADC_EN,
					      HL7138_ADC_EN);
		if (ret >= 0) {
			if (!chip->wdt_flag) {
				ret = 0;
			} else {
				ret = hl7138_set_bits(chip, HL7138_REG_WDT,
						      HL7138_WDT_DIS);
				if (ret >= 0) {
					ret = 0;
					chip->wdt_flag = 0;
				}
			}
		}
		goto out;
	}

	ret = hl7138_set_bits(chip, HL7138_REG_ADC_EN, HL7138_ADC_EN);
	if (ret < 0)
		goto out;
	mutex_unlock(&chip->adc_lock);

	usleep_range(12000, 15000);
	mutex_lock(&chip->stat_lock);
	__hl7138_update_status(chip);
	if (chip->status & HL7138_STS_CHG_ERR) {
		dev_err(chip->dev, "%s error(0x%08X,0x%08X,0x%08X)\n",
			__func__, chip->status, (u32)HL7138_STS_CHG_ERR, 0);
		mutex_unlock(&chip->stat_lock);
		return -EINVAL;
	}
	mutex_unlock(&chip->stat_lock);

	if (!chip->desc->wdt_dis && chip->wdt_flag != 1) {
		ret = hl7138_clr_bits(chip, HL7138_REG_WDT, HL7138_WDT_DIS);
		if (ret < 0)
			return ret;
		chip->wdt_flag = 1;
	}
	return hl7138_set_bits(chip, HL7138_REG_CTRL_12, HL7138_CHG_EN);

out:
	mutex_unlock(&chip->adc_lock);
	return ret;
}

static int hl7138_is_chg_enabled(struct charger_device *chg_dev, bool *en)
{
	struct hl7138_chip *chip = charger_get_data(chg_dev);
	u8 data = 0;
	int ret;

	if (chip->id == HL7138_ID_A) {
		hl7138_read(chip, HL7138_REG_PROT_A7, &data);
		dev_info(chip->dev, "%s reg[a7]:%x\n", __func__, data);
		if (data != 0x04)
			hl7138_internal_voltage_protection(chip);
	}

	data = 0;
	ret = hl7138_read(chip, HL7138_REG_CTRL_12, &data);
	if (ret < 0) {
		*en = false;
	} else {
		ret = 0;
		*en = data >> 7;
	}
	dev_info(chip->dev, "%s %d, ret(%d)\n", __func__, *en, ret);
	return ret;
}

static int hl7138_set_ibusocp(struct charger_device *chg_dev, u32 uA)
{
	struct hl7138_chip *chip = charger_get_data(chg_dev);
	u8 val = hl7138_ibusocp_toreg(uA);

	dev_info(chip->dev, "%s %d(0x%02X)\n", __func__, uA, val);
	return hl7138_modify(chip, HL7138_REG_IBUSOCP, 0x3f, val);
}

static int hl7138_set_vbusovp(struct charger_device *chg_dev, u32 uV)
{
	struct hl7138_chip *chip = charger_get_data(chg_dev);
	u8 val = hl7138_vbusovp_toreg(uV);

	dev_info(chip->dev, "%s %d(0x%02X)\n", __func__, uV, val);
	return hl7138_modify(chip, HL7138_REG_VBUSOVP, 0x0f, val);
}

static int hl7138_set_ibatocp(struct charger_device *chg_dev, u32 uA)
{
	struct hl7138_chip *chip = charger_get_data(chg_dev);
	u8 val = hl7138_ibatocp_toreg(uA);

	dev_info(chip->dev, "%s %d(0x%02X)\n", __func__, uA, val);
	return hl7138_modify(chip, HL7138_REG_IBATOCP, 0x3f, val);
}

static int hl7138_set_vbatovp(struct charger_device *chg_dev, u32 uV)
{
	struct hl7138_chip *chip = charger_get_data(chg_dev);
	u8 val = hl7138_vbatovp_toreg(uV);

	dev_info(chip->dev, "%s %d(0x%02X)\n", __func__, uV, val);
	return hl7138_modify(chip, HL7138_REG_VBATOVP, 0x3f, val);
}

static int hl7138_set_vbatovp_alarm(struct charger_device *chg_dev, u32 uV)
{
	return 0;
}

static int hl7138_set_vbusovp_alarm(struct charger_device *chg_dev, u32 uV)
{
	return 0;
}

static int hl7138_is_vbuslowerr(struct charger_device *chg_dev, bool *err)
{
	struct hl7138_chip *chip = charger_get_data(chg_dev);
	u8 data = 0;
	int ret;

	mutex_lock(&chip->adc_lock);
	ret = hl7138_set_bits(chip, HL7138_REG_ADC_EN, HL7138_ADC_EN);
	if (ret < 0)
		goto out;

	usleep_range(12000, 15000);
	ret = hl7138_read(chip, 0x05, &data);
	if (ret < 0) {
		*err = false;
	} else {
		ret = 0;
		*err = (data >> 4) & 1;
	}
	if (!chip->chg_en)
		hl7138_clr_bits(chip, HL7138_REG_ADC_EN, HL7138_ADC_EN);
out:
	mutex_unlock(&chip->adc_lock);
	return ret;
}

static int hl7138_init_chip(struct charger_device *chg_dev)
{
	struct hl7138_chip *chip = charger_get_data(chg_dev);
	u8 vbatovp = 0, ibatocp = 0, wdt = 0;
	int ret;

	dev_info(chip->dev, "%s\n", __func__);
	ret = hl7138_read(chip, HL7138_REG_VBATOVP, &vbatovp);
	if (ret < 0)
		return ret;
	vbatovp &= 0x3f;
	ret = hl7138_read(chip, HL7138_REG_IBATOCP, &ibatocp);
	if (ret < 0)
		return ret;
	ibatocp &= 0x3f;
	ret = hl7138_read(chip, HL7138_REG_WDT, &wdt);
	if (ret < 0)
		return ret;
	wdt &= 0x07;

	/* power-on defaults still in place: the chip has been reset */
	if (wdt == 0 || vbatovp == 0x22 || ibatocp == 0x3d) {
		dev_err(chip->dev, "%s chip reset happened, reinit\n",
			__func__);
		return __hl7138_init_chip(chip);
	}
	return 0;
}

/*
 * Returns the number of bytes read (2) when charging is on, like the vendor
 * driver does, not 0.
 */
static int __hl7138_get_adc(struct hl7138_chip *chip, unsigned int idx,
			    u32 *value)
{
	u8 buf[2] = { 0, 0 };
	u32 raw = 0x19;
	u32 lsb;
	int ret;

	mutex_lock(&chip->io_lock);
	pm_stay_awake(chip->dev);
	mutex_lock(&chip->suspend_lock);
	ret = i2c_smbus_read_i2c_block_data(chip->client, hl7138_adc_reg[idx],
					    2, buf);
	mutex_unlock(&chip->suspend_lock);
	pm_relax(chip->dev);
	mutex_unlock(&chip->io_lock);
	if (ret < 0)
		return ret;

	switch (idx) {
	case 0:
		raw = (buf[0] << 4) | (buf[1] & 0xf);
		lsb = 4000;
		break;
	case 1:
		raw = (buf[0] << 4) | (buf[1] & 0xf);
		lsb = 1100;
		break;
	case 2:
	case 5:
		raw = (buf[0] << 4) | (buf[1] & 0xf);
		lsb = 1250;
		break;
	case 3:
		raw = (buf[0] << 4) | (buf[1] & 0xf);
		lsb = 2200;
		break;
	case 4:
		/* VTS is not converted, the vendor driver reports 25 */
		lsb = 1;
		raw = 25;
		break;
	case 6:
		raw = buf[0];
		lsb = 1;
		break;
	default:
		dev_err(chip->dev, "%s %s fail(%d)\n", __func__,
			hl7138_adc_name[idx], -ENOTSUPP);
		return -ENOTSUPP;
	}

	*value = raw * lsb;
	dev_info(chip->dev, "%s %s %d\n", __func__, hl7138_adc_name[idx],
		 *value);
	return ret;
}

static int hl7138_get_adc(struct charger_device *chg_dev,
			  enum adc_channel chan, int *min, int *max)
{
	struct hl7138_chip *chip;
	u32 value = 0;
	int ret;

	if (chan > ADC_CHANNEL_VTS || !((HL7138_ADC_VALID_MASK >> chan) & 1))
		return -EINVAL;

	chip = charger_get_data(chg_dev);
	mutex_lock(&chip->adc_lock);
	ret = hl7138_set_bits(chip, HL7138_REG_ADC_EN, HL7138_ADC_EN);
	if (ret < 0)
		goto out;

	usleep_range(24000, 30000);
	ret = __hl7138_get_adc(chip, hl7138_adc_map[chan], &value);
	if (ret >= 0)
		*max = value;
	if (!chip->chg_en)
		ret = hl7138_clr_bits(chip, HL7138_REG_ADC_EN, HL7138_ADC_EN);
	if (min != max && ret >= 0)
		*min = *max;
out:
	mutex_unlock(&chip->adc_lock);
	return ret;
}

static int hl7138_get_adc_accuracy(struct charger_device *chg_dev,
				   enum adc_channel chan, int *min, int *max)
{
	if (chan > ADC_CHANNEL_VTS || !((HL7138_ADC_VALID_MASK >> chan) & 1))
		return -EINVAL;

	*min = *max = hl7138_adc_accuracy_tbl[hl7138_adc_map[chan]];
	return 0;
}

static const struct charger_ops hl7138_chg_ops = {
	.plug_out = hl7138_plug_out,
	.enable = hl7138_enable_chg,
	.is_enabled = hl7138_is_chg_enabled,
	.set_ibusocp = hl7138_set_ibusocp,
	.set_vbusovp = hl7138_set_vbusovp,
	.set_ibatocp = hl7138_set_ibatocp,
	.set_vbatovp = hl7138_set_vbatovp,
	.set_vbatovp_alarm = hl7138_set_vbatovp_alarm,
	.set_vbusovp_alarm = hl7138_set_vbusovp_alarm,
	.is_vbuslowerr = hl7138_is_vbuslowerr,
	.init_chip = hl7138_init_chip,
	.get_adc = hl7138_get_adc,
	.get_adc_accuracy = hl7138_get_adc_accuracy,
	.soft_reset = hl7138_rfc_reset,
	.set_dp_dm = hl7138_set_dp_dm,
	.get_dp_dm = hl7138_get_dp_dm,
	.i2c_trans = hl7138_i2c_trans,
	.init_adc = hl7138_adc_init,
	.reset_ucp = hl7138_reset_ucp,
};

/* ---------------------------------------------------------------------- */
/* probe / remove / pm                                                     */
/* ---------------------------------------------------------------------- */

static int hl7138_check_devinfo(struct i2c_client *client, u32 *id, u32 *rev,
				u32 *type)
{
	int ret;

	ret = i2c_smbus_read_byte_data(client, HL7138_REG_DEVICE_ID);
	dev_info(&client->dev, "%s ret=0x%x\n", __func__, ret);
	if (ret < 0)
		return ret;

	*id = ret & 0xf;
	if (*id != HL7138_ID_B && *id != HL7138_ID_A)
		return -ENODEV;
	*rev = (ret >> 4) & 0xf;

	ret = i2c_smbus_read_byte_data(client, HL7138_REG_DEV_INFO);
	if (ret < 0)
		return ret;
	*type = (ret >> 1) & 3;
	dev_info(&client->dev, "%s rev(0x%02X), type(%s)\n", __func__, *rev,
		 hl7138_type_name[*type]);
	return 0;
}

static int hl7138_parse_dt(struct hl7138_chip *chip)
{
	struct device_node *np = chip->dev->of_node, *child, *usb;
	struct hl7138_desc *desc;
	int i;

	if (!np)
		return -ENODEV;

	if (chip->type != HL7138_TYPE_SLAVE) {
		chip->irq_gpio = devm_gpiod_get(chip->dev, "hl7138,intr",
						GPIOD_IN);
		if (IS_ERR(chip->irq_gpio))
			return PTR_ERR(chip->irq_gpio);
		chip->ta_i2c_gpio = of_get_named_gpio(np, "ta_i2c_gpio", 0);
	}

	desc = devm_kzalloc(chip->dev, sizeof(*desc), GFP_KERNEL);
	if (!desc)
		return -ENOMEM;
	*desc = hl7138_desc_defval;

	if (of_property_read_string(np, "rm_name", &desc->rm_name) < 0)
		dev_info(chip->dev, "%s no rm name\n", __func__);
	if (of_property_read_u8(np, "rm_slave_addr", &desc->rm_slave_addr) < 0)
		dev_info(chip->dev, "%s no regmap slave addr\n", __func__);

	child = of_get_child_by_name(np, hl7138_type_name[chip->type]);
	if (!child) {
		dev_err(chip->dev, "%s no node(%s) found\n", __func__,
			hl7138_type_name[chip->type]);
		return -ENODEV;
	}

	if (of_property_read_string(child, "chg_name", &desc->chg_name) < 0)
		dev_info(chip->dev, "%s no chg name\n", __func__);
	chip->notify_disable = of_property_read_bool(child, "notify_disable");
	chip->leve_shift_disable = of_property_read_bool(child,
							 "leve_shift_disable");

	usb = of_find_node_by_name(NULL, "usb_control");
	if (!usb) {
		dev_err(chip->dev, "[%s] of_find_node_by_name fail\n",
			__func__);
	} else {
		of_property_read_u32(usb, "rfc_control_type",
				     &chip->rfc_control_type);
		dev_info(chip->dev, "[%s] rfc_control_type = %d\n", __func__,
			 chip->rfc_control_type);
	}

	of_property_read_u32(child, "vbatovp", &desc->vbatovp);
	of_property_read_u32(child, "ibatocp", &desc->ibatocp);
	of_property_read_u32(child, "vbusovp", &desc->vbusovp);
	of_property_read_u32(child, "ibusocp", &desc->ibusocp);
	of_property_read_u32(child, "wdt", &desc->wdt);
	of_property_read_u32(child, "gpp_conf", &desc->gpp_conf);

	/* every flag is true only when the property exists */
	for (i = 0; i < ARRAY_SIZE(hl7138_dtprops_bool); i++)
		*((bool *)desc + hl7138_dtprops_bool[i].offset) =
			of_property_read_bool(child,
					      hl7138_dtprops_bool[i].name);

	chip->desc = desc;
	return 0;
}

static int hl7138_init_irq(struct hl7138_chip *chip)
{
	char *name;
	size_t len;
	u8 data;
	int i, ret;

	dev_info(chip->dev, "%s\n", __func__);
	for (i = 0; i < HL7138_NR_STAT_REGS; i++) {
		ret = hl7138_read(chip, hl7138_reg_sf[i], &data);
		if (ret < 0) {
			dev_err(chip->dev, "%s clr all irq fail(%d)\n",
				__func__, ret);
			return ret;
		}
	}

	if (chip->type == HL7138_TYPE_SLAVE)
		return 0;

	len = strlen(chip->desc->chg_name);
	chip->irq = gpiod_to_irq(chip->irq_gpio);
	if (chip->irq < 0) {
		dev_err(chip->dev, "%s irq mapping fail(%d)\n", __func__,
			chip->irq);
		return 0;
	}
	dev_info(chip->dev, "%s irq = %d\n", __func__, chip->irq);

	name = devm_kzalloc(chip->dev, len + 5, GFP_KERNEL);
	if (!name)
		return -ENOMEM;
	snprintf(name, len + 5, "%s_irq", chip->desc->chg_name);
	ret = devm_request_threaded_irq(chip->dev, chip->irq, NULL,
					hl7138_irq_handler,
					IRQF_TRIGGER_FALLING | IRQF_ONESHOT,
					name, chip);
	if (ret < 0) {
		dev_err(chip->dev, "%s request thread irq fail(%d)\n", __func__,
			ret);
		return ret;
	}
	device_init_wakeup(chip->dev, true);
	return 0;
}

static int hl7138_i2c_probe(struct i2c_client *client)
{
	struct hl7138_chip *chip;
	u32 id, rev, type;
	int ret;

	dev_info(&client->dev, "%s(%s)\n", __func__, HL7138_DRV_VERSION);

	ret = hl7138_check_devinfo(client, &id, &rev, &type);
	if (ret < 0)
		return ret;

	chip = devm_kzalloc(&client->dev, sizeof(*chip), GFP_KERNEL);
	if (!chip)
		return -ENOMEM;

	chip->rev = rev;
	chip->id = id;
	chip->dev = &client->dev;
	chip->client = client;
	chip->type = type;
	mutex_init(&chip->io_lock);
	mutex_init(&chip->adc_lock);
	mutex_init(&chip->stat_lock);
	mutex_init(&chip->hm_lock);
	mutex_init(&chip->suspend_lock);
	mutex_init(&chip->notify_lock);
	init_waitqueue_head(&chip->wq);
	i2c_set_clientdata(client, chip);

	ret = hl7138_parse_dt(chip);
	if (ret < 0) {
		dev_err(chip->dev, "%s parse dt fail(%d)\n", __func__, ret);
		return ret;
	}

	ret = __hl7138_init_chip(chip);
	if (ret < 0) {
		dev_err(chip->dev, "%s init chip fail(%d)\n", __func__, ret);
		return ret;
	}

	chip->chg_props.alias_name = chip->desc->chg_name;
	chip->chg_dev = charger_device_register(chip->desc->chg_name, chip->dev,
						chip, &hl7138_chg_ops,
						&chip->chg_props);
	/* the vendor driver only tests for NULL, ERR_PTR() must be caught too */
	if (IS_ERR_OR_NULL(chip->chg_dev)) {
		ret = chip->chg_dev ? PTR_ERR(chip->chg_dev) : -EINVAL;
		dev_err(chip->dev, "%s reg chgdev fail(%d)\n", __func__, ret);
		return ret;
	}

	dev_set_drvdata(chip->dev, chip);
	ret = device_create_file(chip->dev, &dev_attr_show_reg);

	chip->notify_task = kthread_create(hl7138_notify_task_threadfn, chip,
					   "notify_thread");
	if (IS_ERR(chip->notify_task)) {
		dev_err(chip->dev, "%s run notify thread fail(%d)\n", __func__,
			ret);
		ret = PTR_ERR(chip->notify_task);
		goto err_unreg;
	}
	wake_up_process(chip->notify_task);

	INIT_WORK(&chip->state_work, hl7138_state_update_handler);

	ret = hl7138_init_irq(chip);
	if (ret < 0) {
		dev_err(chip->dev, "%s init irq fail(%d)\n", __func__, ret);
		goto err_unreg;
	}

	if (!hl7138_check_devinfo(client, &id, &rev, &type) &&
	    id == HL7138_ID_B)
		hl7138_rfc_reset(chip->chg_dev);

	dev_info(chip->dev, "%s successfully\n", __func__);
	return 0;

err_unreg:
	charger_device_unregister(chip->chg_dev);
	return ret;
}

static void hl7138_i2c_remove(struct i2c_client *client)
{
	struct hl7138_chip *chip = i2c_get_clientdata(client);

	dev_info(&client->dev, "%s\n", __func__);
	if (chip) {
		if (chip->notify_task)
			kthread_stop(chip->notify_task);
		charger_device_unregister(chip->chg_dev);
	}
}

static void hl7138_i2c_shutdown(struct i2c_client *client)
{
	struct hl7138_chip *chip = i2c_get_clientdata(client);

	if (chip) {
		dev_info(&client->dev, "%s\n", __func__);
		disable_irq(chip->irq);
		__hl7138_set_dp_dm(chip, 0, 0, true);
	}
}

static int hl7138_i2c_suspend(struct device *dev)
{
	struct hl7138_chip *chip = dev_get_drvdata(dev);

	dev_info(dev, "%s\n", __func__);
	mutex_lock(&chip->suspend_lock);
	if (device_may_wakeup(dev))
		irq_set_irq_wake(chip->irq, 1);
	return 0;
}

static int hl7138_i2c_resume(struct device *dev)
{
	struct hl7138_chip *chip = dev_get_drvdata(dev);

	dev_info(dev, "%s\n", __func__);
	mutex_unlock(&chip->suspend_lock);
	if (device_may_wakeup(dev))
		irq_set_irq_wake(chip->irq, 0);
	return 0;
}

static DEFINE_SIMPLE_DEV_PM_OPS(hl7138_pm_ops, hl7138_i2c_suspend,
				hl7138_i2c_resume);

static const struct of_device_id hl7138_of_id[] = {
	{ .compatible = "richtek,hl7138" },
	{ .compatible = "richtek,hl7139" },
	{ }
};
MODULE_DEVICE_TABLE(of, hl7138_of_id);

static const struct i2c_device_id hl7138_i2c_id[] = {
	{ "hl7138", 0 },
	{ }
};
MODULE_DEVICE_TABLE(i2c, hl7138_i2c_id);

static struct i2c_driver hl7138_i2c_driver = {
	.driver = {
		.name = "hl7138",
		.of_match_table = hl7138_of_id,
		.pm = pm_sleep_ptr(&hl7138_pm_ops),
	},
	.probe = hl7138_i2c_probe,
	.remove = hl7138_i2c_remove,
	.shutdown = hl7138_i2c_shutdown,
	.id_table = hl7138_i2c_id,
};
module_i2c_driver(hl7138_i2c_driver);

MODULE_AUTHOR("ShuFan Lee<shufan_lee@richtek.com>");
MODULE_DESCRIPTION("HL7138 Charger Driver");
MODULE_VERSION(HL7138_DRV_VERSION);
MODULE_LICENSE("GPL");
