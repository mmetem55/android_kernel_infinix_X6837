// SPDX-License-Identifier: GPL-2.0
/*
 * fts_core.c -- FocalTech touch driver core: probe/remove, irq + report parsing, suspend/resume
 */
#include "focaltech_core.h"

struct fts_ts_data *fts_data;

extern struct spi_driver fts_ts_spi_driver;
extern int fts_test_init(struct fts_ts_data *ts_data);

/* chip identification of the FT8725 (fts_get_ic_information) */
#define FTS_CHIP_ID_H	0x87
#define FTS_CHIP_ID_L	0x25

/* ------------------------------------------------------------------ */
/* helpers                                                            */
/* ------------------------------------------------------------------ */
int fts_check_cid(struct fts_ts_data *ts_data, u8 id_h)
{
	int i;

	if (!ts_data->cid_type)
		return -61;			/* no compatible chip list for this IC */

	for (i = 0; i < FTS_MAX_COMPATIBLE_TYPE * 2; i++)
		if (ts_data->cid[i] && ts_data->cid[i] == id_h)
			return 0;
	return -61;
}

int fts_wait_tp_to_valid(void)
{
	struct fts_ts_data *ts_data = fts_data;
	u8 idh = 0, cmd;
	int ret, cnt = 20;

	do {
		cmd = FTS_REG_CHIP_ID;
		ret = fts_read(&cmd, 1, &idh, 1);
		if (idh == ts_data->chip_id_h || fts_check_cid(ts_data, idh) == 0) {
			FTS_INFO("TP Ready,Device ID:0x%02x", idh);
			return 0;
		}
		FTS_DEBUG("TP Not Ready,ReadData:0x%02x,ret:%d", idh, ret);
		msleep(50);
	} while (--cnt);

	return -EIO;
}

void fts_tp_state_recovery(struct fts_ts_data *ts_data)
{
	fts_wait_tp_to_valid();
	fts_ex_mode_recovery(ts_data);
	fts_gesture_recovery(ts_data);
}

int fts_reset_proc(int hdelayms)
{
	FTS_DEBUG("tp reset");
	gpiod_direction_output_raw(gpio_to_desc(fts_data->pdata->reset_gpio), 0);
	msleep(1);
	gpiod_direction_output_raw(gpio_to_desc(fts_data->pdata->reset_gpio), 1);
	if (hdelayms)
		msleep(hdelayms);
	return 0;
}

void fts_irq_disable(void)
{
	unsigned long flags;

	spin_lock_irqsave(&fts_data->irq_lock, flags);
	if (!fts_data->irq_disabled) {
		disable_irq_nosync(fts_data->irq);
		fts_data->irq_disabled = true;
	}
	spin_unlock_irqrestore(&fts_data->irq_lock, flags);
}

void fts_irq_enable(void)
{
	unsigned long flags;

	spin_lock_irqsave(&fts_data->irq_lock, flags);
	if (fts_data->irq_disabled) {
		enable_irq(fts_data->irq);
		fts_data->irq_disabled = false;
	}
	spin_unlock_irqrestore(&fts_data->irq_lock, flags);
}

/* HID over I2C bridge mode switch: only meaningful on the I2C bus */
void fts_hid2std(void)
{
	u8 buf[3] = { 0xeb, 0xaa, 0x09 };
	int ret;

	if (fts_data->bus_type != FTS_I2C_BUS)
		return;
	ret = fts_write(buf, 3);
	if (ret < 0) {
		FTS_ERROR("hid2std cmd write fail");
		return;
	}
	msleep(10);
	FTS_ERROR("hid2std cmd read fail");
}

void fts_release_all_finger(void)
{
	struct fts_ts_data *ts_data = fts_data;
	struct input_dev *input = ts_data->input_dev;
	u32 max = ts_data->pdata->max_touch_number, i;

	mutex_lock(&ts_data->report_mutex);
	for (i = 0; i < max; i++) {
		input_event(input, EV_ABS, ABS_MT_SLOT, i);
		input_mt_report_slot_state(input, MT_TOOL_FINGER, false);
	}
	input_event(input, EV_KEY, BTN_TOUCH, 0);
	input_event(input, EV_SYN, SYN_REPORT, 0);
	ts_data->key_mask = 0;
	ts_data->point_mask = 0;
	mutex_unlock(&ts_data->report_mutex);
}

/* ------------------------------------------------------------------ */
/* report                                                             */
/* ------------------------------------------------------------------ */
static int fts_input_report_key(struct fts_ts_data *ts_data, struct ts_event *kev)
{
	struct fts_ts_platform_data *pdata = ts_data->pdata;
	u32 i;

	if (!pdata->have_key || !pdata->key_number)
		return -EINVAL;

	for (i = 0; i < pdata->key_number; i++) {
		int kx = pdata->key_x_coords[i], ky = pdata->key_y_coords[i];
		u32 bit;

		if (kev->x < kx - 10 || kev->x > kx + 10 || kev->y < ky - 10 || kev->y > ky + 10)
			continue;

		bit = 1 << i;
		if (kev->flag == 0 || kev->flag == 2) {
			if (ts_data->key_mask & bit)
				return 0;
			input_event(ts_data->input_dev, EV_KEY, pdata->keys[i], 1);
			FTS_DEBUG("Key%d(%d,%d) DOWN!", i, kev->x, kev->y);
			ts_data->key_mask |= bit;
		} else if (kev->flag == 1) {
			if (!(ts_data->key_mask & bit))
				return 0;
			input_event(ts_data->input_dev, EV_KEY, pdata->keys[i], 0);
			FTS_DEBUG("Key%d(%d,%d) Up!", i, kev->x, kev->y);
			ts_data->key_mask &= ~bit;
		}
		return 0;
	}
	return -ENOENT;
}

static void fts_input_report_b(struct fts_ts_data *ts_data, struct ts_event *events)
{
	struct input_dev *input = ts_data->input_dev;
	u32 max = ts_data->pdata->max_touch_number;
	u32 touch_down_mask = 0, prev = ts_data->point_mask;
	bool had_event = false;
	int boot = fts_tran_boot_mode();
	int mult = fts_tran_res_mult();
	int i;

	for (i = 0; i < ts_data->touch_event_num; i++) {
		struct ts_event *e = &events[i];
		int x, y;

		if (fts_input_report_key(ts_data, e) == 0)
			continue;

		x = mult ? e->x / mult : 0;
		y = mult ? e->y / mult : 0;
		if (boot == 2) {
			e->x = x;
			e->y = y;
		}

		if (e->flag == 0 || e->flag == 2) {
			input_event(input, EV_ABS, ABS_MT_SLOT, e->id);
			input_mt_report_slot_state(input, MT_TOOL_FINGER, true);
			input_event(input, EV_ABS, ABS_MT_TOUCH_MAJOR, e->area);
			input_event(input, EV_ABS, ABS_MT_TOUCH_MINOR, e->minor);
			input_event(input, EV_ABS, ABS_MT_POSITION_X, e->x);
			input_event(input, EV_ABS, ABS_MT_POSITION_Y, e->y);
			touch_down_mask |= BIT(e->id);
			prev |= BIT(e->id);
			if (ts_data->log_level > 1 || (ts_data->log_level == 1 && e->flag == 0))
				FTS_INFO("[B][resolution_multiples:%d]P%d(%d, %d)[p:%d,tm:%d] touch down!",
					 mult, e->id, x, e->y, e->p, e->area);
		} else {
			input_event(input, EV_ABS, ABS_MT_SLOT, e->id);
			input_mt_report_slot_state(input, MT_TOOL_FINGER, false);
			prev &= ~BIT(e->id);
			if (ts_data->log_level > 0)
				FTS_INFO("[B][resolution_multiples:%d]P%d(%d, %d) touch up!", mult, e->id, x, y);
		}
		had_event = true;
	}

	if (prev ^ touch_down_mask) {
		for (i = 0; i < max; i++) {
			if ((prev ^ touch_down_mask) >> i & 1) {
				if (ts_data->log_level > 0)
					FTS_INFO("[B]P%d UP!", i);
				input_event(input, EV_ABS, ABS_MT_SLOT, i);
				input_mt_report_slot_state(input, MT_TOOL_FINGER, false);
			}
		}
	}

	if (touch_down_mask) {
		input_event(input, EV_KEY, BTN_TOUCH, 1);
	} else {
		if (had_event && ts_data->touch_point)
			goto up;
		if (!had_event && ts_data->touch_point == 0)
			goto done;
up:
		if (ts_data->log_level > 0)
			FTS_INFO("[B]Points All Up!");
		input_event(input, EV_KEY, BTN_TOUCH, 0);
	}
done:
	ts_data->touch_point = touch_down_mask ? 1 : 0;
	ts_data->point_mask = touch_down_mask;
	input_event(input, EV_SYN, SYN_REPORT, 0);
}

static void fts_show_touch_buffer(u8 *buf, int len)
{
	char *tmp = kzalloc(0x400, GFP_KERNEL);
	int i, n = 0;

	if (!tmp) {
		FTS_ERROR("tmpbuf zalloc fail");
		return;
	}
	for (i = 0; i < len && n < 0x400; i++)
		n += snprintf(tmp + n, 0x400 - n, "%02X,", buf[i]);
	FTS_DEBUG("touch_buf:%s", tmp);
	kfree(tmp);
}

/* returns 0 when events[] holds valid points */
static int fts_irq_read_report(struct fts_ts_data *ts_data, u8 *buf)
{
	u32 max = ts_data->pdata->max_touch_number;
	u8 type = buf[1];
	u8 point_num = type & 0xf;
	int i, n = 0;

	if (type == 0xff) {
		if (buf[2] == 0xff && buf[3] == 0xff && buf[4] == 0xff) {
			FTS_INFO("touch buff is 0xff, need recovery state");
			fts_release_all_finger();
			fts_tp_state_recovery(ts_data);
			return -EIO;
		}
		FTS_INFO("unknown touch event(%d)", 0xf);
		return -EINVAL;
	}

	ts_data->touch_event_num = 0;

	if (type < 0x10 && fts_tran_res_mult() != 1) {
		/* high resolution report: coordinates in 1/8 pixel */
		if (max < point_num) {
			FTS_ERROR("invalid point_num(%d)", type);
			return -EIO;
		}
		for (i = 0; i < max; i++) {
			int base = 6 * i + 2;
			struct ts_event *e = &ts_data->events[n];
			u8 id_raw = buf[base + 2];

			if (id_raw > 0x9f)
				break;
			if ((id_raw >> 4) >= max) {
				FTS_ERROR("ID(%d) beyond max_touch_number", id_raw >> 4);
				return -EIO;
			}
			e->id = id_raw >> 4;
			e->flag = buf[base] >> 6;
			e->x = (buf[base + 1] << 3) | ((buf[base] & 0xf) << 11) | ((buf[base + 4] >> 4) & 7);
			e->y = (buf[base + 3] << 3) | ((buf[base + 2] & 0xf) << 11) | (buf[base + 4] & 7);
			e->p = 0x3f;
			e->area = buf[base + 5] ? buf[base + 5] : 9;
			e->minor = e->area;
			if ((e->flag == 0 || e->flag == 2) && point_num == 0) {
				FTS_INFO("abnormal touch data from fw");
				return -EIO;
			}
			n++;
		}
		if (!n) {
			FTS_INFO("no touch point information(%02x)", buf[2]);
			return -ENODATA;
		}
		ts_data->touch_event_num = n;
		return 0;
	}

	switch (type >> 4) {
	case 8:		/* touch analysis format */
		if (!ts_data->ta_mode) {
			FTS_ERROR("touch_analysis is disabled");
			return -EIO;
		}
		if (!point_num || point_num > max) {
			FTS_ERROR("invalid touch event num(%d)", point_num);
			return -EIO;
		}
		ts_data->touch_event_num = point_num;
		for (i = 0; i < point_num; i++) {
			int base = ((6 * i + 4) & 0xfe);
			struct ts_event *e = &ts_data->events[i];

			if ((buf[base + 2] >> 4) >= max) {
				FTS_ERROR("touch point ID(%d) beyond max_touch_number(%d)", buf[base + 2] >> 4, max);
				return -EIO;
			}
			e->id = buf[base + 2] >> 4;
			e->flag = buf[base] >> 6;
			e->x = buf[base + 1] | ((buf[base] & 0xf) << 8);
			e->y = buf[base + 3] | ((buf[base + 2] & 0xf) << 8);
			e->p = buf[base + 4] ? buf[base + 4] : 0x3f;
			e->area = buf[base + 5] ? buf[base + 5] : 9;
			e->minor = e->area;
		}
		return 0;

	case 2:		/* 8 byte per point */
		if (!point_num || point_num > max) {
			FTS_ERROR("invalid touch event num(%d)", point_num);
			return -EIO;
		}
		ts_data->touch_event_num = point_num;
		for (i = 0; i < point_num; i++) {
			int base = (8 * i) & 0xf8;
			struct ts_event *e = &ts_data->events[i];
			u32 xx;

			if ((buf[base | 6] >> 4) >= max) {
				FTS_ERROR("touch point ID(%d) beyond max_touch_number(%d)", buf[base | 6] >> 4, max);
				return -EIO;
			}
			e->id = buf[base | 6] >> 4;
			e->flag = buf[base | 4] >> 6;
			xx = (buf[base | 5] << 4) | ((buf[base | 4] & 0xf) << 12);
			e->x = (xx | (buf[base + 8] >> 4)) >> 4;
			e->y = buf[base | 7] | ((buf[base | 6] & 0xf) << 8);
			e->p = 0x3f;
			e->area = buf[base + 9] ? buf[base + 9] : 9;
			e->minor = buf[base + 10] ? buf[base + 10] : 9;
		}
		return 0;

	case 0:		/* standard format */
		if (point_num > max) {
			FTS_ERROR("invalid point_num(%d)", point_num);
			return -EIO;
		}
		for (i = 0; i < max; i++) {
			int base = ((6 * i) + 2) & 0xfe;
			struct ts_event *e = &ts_data->events[n];

			if (buf[base + 2] > 0x9f)
				break;
			if ((buf[base + 2] >> 4) >= max) {
				FTS_ERROR("ID(%d) beyond max_touch_number", buf[base + 2] >> 4);
				return -EIO;
			}
			e->id = buf[base + 2] >> 4;
			e->flag = buf[base] >> 6;
			e->x = buf[base + 1] | ((buf[base] & 0xf) << 8);
			e->y = buf[base + 3] | ((buf[base + 2] & 0xf) << 8);
			e->p = buf[base + 4] ? buf[base + 4] : 0x3f;
			e->area = buf[base + 5] ? buf[base + 5] : 9;
			e->minor = e->area;
			if ((e->flag == 0 || e->flag == 2) && point_num == 0) {
				FTS_INFO("abnormal touch data from fw");
				return -EIO;
			}
			n++;
		}
		if (!n) {
			FTS_INFO("no touch point information(%02x)", buf[2]);
			return -ENODATA;
		}
		ts_data->touch_event_num = n;
		return 0;

	default:
		FTS_INFO("unknown touch event(%d)", type >> 4);
		return -EINVAL;
	}
}

/*
 * threaded irq handler: read the touch buffer (cmd 0x01), detect a firmware in boot mode (0xEF pattern ->
 * recovery download), gesture data while suspended, otherwise parse and report.
 */
irqreturn_t fts_irq_handler(int irq, void *data)
{
	struct fts_ts_data *ts_data = fts_data;
	u8 *buf = ts_data->touch_buf;
	u8 gest_reg = 0, cmd;
	bool parse = true;
	int ret;

	if (ts_data->suspended)
		pm_wakeup_dev_event(ts_data->input_dev->dev.parent, 2000, 0);

	ts_data->intr_jiffies = jiffies;
	if (ts_data->prc_support && !ts_data->prc_scheduled && !ts_data->suspended) {
		queue_delayed_work_on(0x20, ts_data->ts_workqueue, &ts_data->prc_work, 0x32);
		ts_data->prc_scheduled = true;
	}

	memset(buf, 0xff, FTS_TOUCH_DATA_LEN);
	ts_data->ta_len = ts_data->touch_size;

	if (ts_data->bus_type == FTS_I2C_BUS) {
		FTS_ERROR("unknown bus type:%d", ts_data->bus_type);
		goto parse;
	}
	if (ts_data->bus_type != FTS_SPI_BUS) {
		FTS_ERROR("unknown bus type:%d", ts_data->bus_type);
		goto parse;
	}

	cmd = 0x01;
	ret = fts_read(&cmd, 1, buf, ts_data->touch_size);
	if (buf[1] == 0xef && buf[2] == 0xef && buf[3] == 0xef) {
		/* the chip fell back to boot mode: reload the firmware */
		fts_release_all_finger();
		fts_fw_recovery();
		parse = false;
		ts_data->boot_mode = 1;
	} else if (ret < 0) {
		if (buf[0] != 0xef) {
			FTS_ERROR("touch data(%x) abnormal,ret:%d", buf[0], ret);
			FTS_ERROR("read touch data fails");
		} else {
			fts_release_all_finger();
			fts_fw_recovery();
			ts_data->boot_mode = 1;
		}
		parse = false;
	}

parse:
	if (ts_data->log_level > 2)
		fts_show_touch_buffer(buf, ts_data->ta_len);

	if (parse) {
		if (ts_data->suspended && ts_data->gesture_support) {
			cmd = FTS_REG_GESTURE_EN;
			ret = fts_read(&cmd, 1, &gest_reg, 1);
			if (ret >= 0 && gest_reg == 1) {
				if (fts_gesture_readdata(ts_data, buf) == 0) {
					FTS_INFO("succuss to get gesture data in irq handler");
					goto ta;
				}
				goto ta;
			}
			FTS_DEBUG("gesture not enable in fw, don't process gesture");
		}

		if (fts_irq_read_report(ts_data, buf) == 0) {
			mutex_lock(&ts_data->report_mutex);
			fts_input_report_b(ts_data, ts_data->events);
			mutex_unlock(&ts_data->report_mutex);
		}
	}

ta:
	if (ts_data->ta_mode && ts_data->ta_flag) {
		ts_data->ta_flag = false;
		if (ts_data->ta_buf && ts_data->ta_len)
			memcpy(ts_data->ta_buf, ts_data->touch_buf, ts_data->ta_len);
		wake_up(&ts_data->ts_waitqueue);
	}
	return IRQ_HANDLED;
}

/* ------------------------------------------------------------------ */
/* probe helpers                                                      */
/* ------------------------------------------------------------------ */
static int fts_get_dt_coords(struct device_node *np, const char *name, struct fts_ts_platform_data *pdata)
{
	struct property *prop = of_find_property(np, name, NULL);
	u32 coords[4];
	int ret;

	if (!prop || !prop->value)
		return -ENODATA;
	if (prop->length / sizeof(u32) != 4) {
		FTS_ERROR("invalid:%s, size:%d", name, prop->length);
		return -ENODATA;
	}
	ret = of_property_read_u32_array(np, name, coords, 4);
	if (ret < 0) {
		FTS_ERROR("Unable to read %s, please check dts", name);
		pdata->x_max = 0x2cf;
		pdata->y_max = 0x4ff;
		pdata->x_min = pdata->y_min = 0;
		return -ENODATA;
	}
	pdata->x_min = coords[0];
	pdata->y_min = coords[1];
	pdata->x_max = coords[2];
	pdata->y_max = coords[3];
	FTS_INFO("display x(%d %d) y(%d %d)", pdata->x_min, pdata->x_max, pdata->y_min, pdata->y_max);
	return 0;
}

static int fts_parse_dt(struct device *dev, struct fts_ts_platform_data *pdata)
{
	struct device_node *np = dev->of_node;
	u32 val;
	int ret;

	if (!np) {
		FTS_ERROR("np/pdata is null");
		return -EINVAL;
	}

	if (fts_get_dt_coords(np, "focaltech,display-coords", pdata) < 0)
		FTS_ERROR("Unable to get display-coords");

	pdata->have_key = of_property_read_bool(np, "focaltech,have-key");
	if (pdata->have_key) {
		ret = of_property_read_u32(np, "focaltech,key-number", &pdata->key_number);
		if (ret < 0)
			FTS_ERROR("Key number u8!");
		ret = of_property_read_u32_array(np, "focaltech,keys", pdata->keys, pdata->key_number);
		if (ret < 0)
			FTS_ERROR("Keys u8!");
		else if (pdata->key_number > FTS_MAX_KEYS)
			pdata->key_number = FTS_MAX_KEYS;
		ret = of_property_read_u32_array(np, "focaltech,key-x-coords", pdata->key_x_coords,
						 pdata->key_number);
		if (ret < 0)
			FTS_ERROR("Key Y Coords u8!");
		ret = of_property_read_u32_array(np, "focaltech,key-y-coords", pdata->key_y_coords,
						 pdata->key_number);
		if (ret < 0)
			FTS_ERROR("Key X Coords u8!");
		FTS_INFO("VK Number:%d, key:(%d,%d,%d), coords:(%d,%d),(%d,%d),(%d,%d)", pdata->key_number,
			 pdata->keys[0], pdata->keys[1], pdata->keys[2], pdata->key_x_coords[0],
			 pdata->key_y_coords[0], pdata->key_x_coords[1], pdata->key_y_coords[1],
			 pdata->key_x_coords[2], pdata->key_y_coords[2]);
	}

	pdata->reset_gpio = of_get_named_gpio(np, "focaltech,reset-gpio", 0);
	pdata->irq_gpio = of_get_named_gpio(np, "focaltech,irq-gpio", 0);

	ret = of_property_read_u32(np, "focaltech,max-touch-number", &val);
	if (ret < 0) {
		FTS_ERROR("Unable to get max-touch-number, please check dts");
		val = FTS_MAX_POINTS_SUPPORT;
	} else if (val < 2) {
		val = 2;
	} else if (val > FTS_MAX_POINTS_SUPPORT) {
		val = FTS_MAX_POINTS_SUPPORT;
	}
	pdata->max_touch_number = val;

	FTS_INFO("max touch number:%d, irq gpio:%d, reset gpio:%d", pdata->max_touch_number, pdata->irq_gpio,
		 pdata->reset_gpio);
	return 0;
}

static int fts_input_init(struct fts_ts_data *ts_data)
{
	struct fts_ts_platform_data *pdata = ts_data->pdata;
	struct input_dev *input;
	int ret, i;

	input = input_allocate_device();
	if (!input) {
		FTS_ERROR("Failed to allocate memory for input device");
		return -ENOMEM;
	}

	input->name = "mtk-tpd";
	input->id.bustype = ts_data->bus_type == FTS_I2C_BUS ? BUS_I2C : BUS_SPI;
	input->dev.parent = ts_data->dev;
	input_set_drvdata(input, ts_data);
	__set_bit(EV_SYN, input->evbit);
	__set_bit(EV_ABS, input->evbit);
	__set_bit(EV_KEY, input->evbit);
	__set_bit(BTN_TOUCH, input->keybit);
	__set_bit(INPUT_PROP_DIRECT, input->propbit);
	fts_tran_set_input(input);

	if (pdata->have_key) {
		FTS_INFO("set key capabilities");
		for (i = 0; i < pdata->key_number && i < FTS_MAX_KEYS; i++)
			input_set_capability(input, EV_KEY, pdata->keys[i]);
	}

	input_mt_init_slots(input, pdata->max_touch_number, INPUT_MT_DIRECT);
	input_set_abs_params(input, ABS_MT_POSITION_X, pdata->x_min, pdata->x_max, 0, 0);
	input_set_abs_params(input, ABS_MT_POSITION_Y, pdata->y_min, pdata->y_max, 0, 0);
	input_set_abs_params(input, ABS_MT_TOUCH_MAJOR, 0, 0xff, 0, 0);

	ret = input_register_device(input);
	if (ret) {
		FTS_ERROR("Input device registration failed");
		input_set_drvdata(input, NULL);
		input_free_device(input);
		return ret;
	}
	ts_data->input_dev = input;
	return 0;
}

static int fts_gpio_configure(struct fts_ts_data *ts_data)
{
	struct fts_ts_platform_data *pdata = ts_data->pdata;
	int ret;

	if (pdata->irq_gpio >= 0 && pdata->irq_gpio < 0x200) {
		ret = gpio_request(pdata->irq_gpio, "fts_irq_gpio");
		if (ret) {
			FTS_ERROR("[GPIO]irq gpio request failed");
			goto err;
		}
		ret = gpiod_direction_input(gpio_to_desc(pdata->irq_gpio));
		if (ret) {
			FTS_ERROR("[GPIO]set_direction for irq gpio failed");
			goto err_irq;
		}
	}

	if (pdata->reset_gpio >= 0 && pdata->reset_gpio < 0x200) {
		ret = gpio_request(pdata->reset_gpio, "fts_reset_gpio");
		if (ret) {
			FTS_ERROR("[GPIO]reset gpio request failed");
			goto err_irq;
		}
		ret = gpiod_direction_output_raw(gpio_to_desc(pdata->reset_gpio), 1);
		if (ret) {
			FTS_ERROR("[GPIO]set_direction for reset gpio failed");
			gpio_free(pdata->reset_gpio);
			goto err_irq;
		}
	}
	return 0;

err_irq:
	if (pdata->irq_gpio >= 0 && pdata->irq_gpio < 0x200)
		gpio_free(pdata->irq_gpio);
err:
	return ret;
}

/* noflash chips answer in boot mode right after a reset: boot-id command 0xAA55, id at reg 0x90 */
static int fts_get_ic_information(struct fts_ts_data *ts_data)
{
	u8 cmd[2], id[2] = { 0 };
	int cnt, ret;

	ts_data->dummy_byte_valid = true;
	for (cnt = 0; cnt < 3; cnt++) {
		fts_reset_proc(0);
		mdelay(12);

		cmd[0] = 0x55;
		cmd[1] = 0xaa;
		cmd[0] = 0xaa;
		cmd[1] = 0x55;
		ret = fts_write(cmd, 2);
		if (ret < 0) {
			FTS_ERROR("start cmd write fail");
			FTS_DEBUG("read boot id fail,retry:%d", cnt);
			continue;
		}
		msleep(12);
		cmd[0] = 0x90;
		ret = fts_read(cmd, ts_data->dummy_byte_valid ? 1 : 4, id, 2);
		if (ret < 0 || !id[0] || !id[1]) {
			FTS_ERROR("read boot id fail,read:0x%02x%02x", id[0], id[1]);
			FTS_DEBUG("read boot id fail,retry:%d", cnt);
			continue;
		}
		FTS_INFO("verify id:0x%02x%02x", id[0], id[1]);
		if (id[0] == FTS_CHIP_ID_H && (id[1] & 0x7f) == FTS_CHIP_ID_L) {
			ts_data->chip_id_h = id[0];
			ts_data->chip_id_l = id[1];
			ts_data->ic_type = 0x29;
			FTS_INFO("get ic information, chip id = 0x%02x%02x(cid type=0x%x)", FTS_CHIP_ID_H,
				 FTS_CHIP_ID_L, ts_data->cid_type);
			return 0;
		}
		FTS_DEBUG("can't get ic informaton,retry:%d", cnt);
	}
	FTS_ERROR("get ic informaton fail");
	return -EIO;
}

static int fts_buffer_init(struct fts_ts_data *ts_data)
{
	ts_data->touch_buf = kzalloc(FTS_TOUCH_DATA_LEN, GFP_KERNEL);
	if (!ts_data->touch_buf) {
		FTS_ERROR("failed to alloc memory for touch buf");
		return -ENOMEM;
	}
	if (ts_data->bus_type == FTS_I2C_BUS)
		ts_data->touch_size = 0x15;
	else if (ts_data->bus_type == FTS_SPI_BUS)
		ts_data->touch_size = 0x54;
	else
		FTS_ERROR("unknown bus type:%d", ts_data->bus_type);
	ts_data->touch_point = 0;
	ts_data->ta_flag = false;
	ts_data->ta_len = 0;
	return 0;
}

static int fts_bus_init(struct fts_ts_data *ts_data)
{
	ts_data->bus_tx_buf = kzalloc(FTS_BUS_BUF_SIZE, GFP_KERNEL);
	if (!ts_data->bus_tx_buf) {
		FTS_ERROR("failed to allocate memory for bus_tx_buf");
		return -ENOMEM;
	}
	ts_data->bus_rx_buf = kzalloc(FTS_BUS_BUF_SIZE, GFP_KERNEL);
	if (!ts_data->bus_rx_buf) {
		FTS_ERROR("failed to allocate memory for bus_rx_buf");
		return -ENOMEM;
	}
	return 0;
}

int fts_ts_probe_entry(struct fts_ts_data *ts_data)
{
	struct fts_ts_platform_data *pdata;
	int ret;

	FTS_INFO("%s", FTS_DRIVER_VERSION);

	pdata = kzalloc(sizeof(*pdata), GFP_KERNEL);
	ts_data->pdata = pdata;
	if (!pdata) {
		FTS_ERROR("allocate memory for platform_data fail");
		return -ENOMEM;
	}

	if (fts_parse_dt(ts_data->dev, pdata))
		FTS_ERROR("device-tree parse fail");

	ts_data->ts_workqueue = alloc_workqueue("%s", WQ_UNBOUND | WQ_HIGHPRI | WQ_MEM_RECLAIM, 1, "fts_wq");
	if (!ts_data->ts_workqueue)
		FTS_ERROR("create fts workqueue fail");

	fts_data = ts_data;
	ts_data->touchs = 0;
	mutex_init(&ts_data->report_mutex);
	mutex_init(&ts_data->bus_lock);
	init_waitqueue_head(&ts_data->ts_waitqueue);
	spin_lock_init(&ts_data->irq_lock);

	ret = fts_bus_init(ts_data);
	if (ret) {
		FTS_ERROR("bus initialize fail");
		goto err_bus;
	}

	ret = fts_input_init(ts_data);
	if (ret) {
		FTS_ERROR("input initialize fail");
		goto err_bus;
	}

	ret = fts_buffer_init(ts_data);
	if (ret) {
		FTS_ERROR("buffer init fail");
		goto err_input;
	}

	ts_data->ta_mode = false;
	ts_data->ta_flag = false;
	ts_data->ta_len = 0;

	ret = fts_gpio_configure(ts_data);
	if (ret) {
		FTS_ERROR("configure the gpios fail");
		goto err_buf;
	}

	ret = fts_get_ic_information(ts_data);
	if (ret) {
		FTS_ERROR("not focal IC, unregister driver");
		goto err_gpio;
	}

	if (fts_create_apk_debug_channel(ts_data))
		FTS_ERROR("create apk debug node fail");
	if (fts_create_sysfs(ts_data))
		FTS_ERROR("create sysfs node fail");
	if (fts_point_report_check_init(ts_data))
		FTS_ERROR("init point report check fail");
	if (fts_ex_mode_init(ts_data))
		FTS_ERROR("init glove/cover/charger fail");
	fts_gesture_init(ts_data);
	if (fts_test_init(ts_data))
		FTS_ERROR("init host test fail");
	if (fts_esdcheck_init(ts_data))
		FTS_ERROR("init esd check fail");

	ts_data->irq = gpiod_to_irq(gpio_to_desc(pdata->irq_gpio));
	pdata->irq_gpio_flags = IRQF_TRIGGER_FALLING | IRQF_ONESHOT;
	FTS_INFO("irq:%d, flag:%x", ts_data->irq, pdata->irq_gpio_flags);
	ret = request_threaded_irq(ts_data->irq, NULL, fts_irq_handler, pdata->irq_gpio_flags, "mtk-tpd", ts_data);
	if (ret) {
		FTS_ERROR("request irq failed");
		goto err_gpio;
	}

	if (fts_fwupg_init(ts_data))
		FTS_ERROR("init fw upgrade fail");

	if (ts_data->ts_workqueue)
		INIT_WORK(&ts_data->resume_work, fts_resume_work);

	device_init_wakeup(&ts_data->input_dev->dev, 1);
	return 0;

err_gpio:
	if (pdata->reset_gpio >= 0 && pdata->reset_gpio < 0x200)
		gpio_free(pdata->reset_gpio);
	if (pdata->irq_gpio >= 0 && pdata->irq_gpio < 0x200)
		gpio_free(pdata->irq_gpio);
err_buf:
	kfree(ts_data->touch_buf);
	ts_data->touch_buf = NULL;
err_input:
	input_unregister_device(ts_data->input_dev);
err_bus:
	if (ts_data->ts_workqueue)
		destroy_workqueue(ts_data->ts_workqueue);
	kfree(ts_data->bus_tx_buf);
	ts_data->bus_tx_buf = NULL;
	kfree(ts_data->bus_rx_buf);
	ts_data->bus_rx_buf = NULL;
	kfree(pdata);
	ts_data->pdata = NULL;
	return ret;
}

int fts_ts_remove_entry(struct fts_ts_data *ts_data)
{
	struct fts_ts_platform_data *pdata = ts_data->pdata;

	cancel_work_sync(&ts_data->resume_work);
	cancel_work_sync(&ts_data->initupg_work);
	cancel_delayed_work_sync(&ts_data->prc_work);
	fts_point_report_check_exit(ts_data);
	fts_release_apk_debug_channel(ts_data);
	fts_remove_sysfs(ts_data);
	fts_ex_mode_exit(ts_data);
	fts_fwupg_exit(ts_data);
	fts_test_exit(ts_data);
	fts_esdcheck_exit(ts_data);
	fts_gesture_exit(ts_data);

	free_irq(ts_data->irq, ts_data);
	input_unregister_device(ts_data->input_dev);

	if (ts_data->ts_workqueue)
		destroy_workqueue(ts_data->ts_workqueue);

	if (pdata->reset_gpio >= 0 && pdata->reset_gpio < 0x200)
		gpio_free(pdata->reset_gpio);
	if (pdata->irq_gpio >= 0 && pdata->irq_gpio < 0x200)
		gpio_free(pdata->irq_gpio);

	kfree(ts_data->touch_buf);
	ts_data->touch_buf = NULL;
	kfree(ts_data->bus_tx_buf);
	ts_data->bus_tx_buf = NULL;
	kfree(ts_data->bus_rx_buf);
	ts_data->bus_rx_buf = NULL;
	kfree(pdata);
	ts_data->pdata = NULL;

	device_init_wakeup(&ts_data->input_dev->dev, 0);
	return 0;
}

int fts_ts_probe(struct spi_device *spi)
{
	struct fts_ts_data *ts_data;
	int ret;

	FTS_INFO("Touch Screen(SPI-2 BUS) driver prboe...");
	spi->mode = 0;
	spi->bits_per_word = 8;
	spi->max_speed_hz = 6000000;
	ret = spi_setup(spi);
	if (ret < 0) {
		FTS_ERROR("spi setup fail");
		return ret;
	}

	ts_data = kzalloc(sizeof(*ts_data), GFP_KERNEL);
	if (!ts_data) {
		FTS_ERROR("allocate memory for fts_data fail");
		return -ENOMEM;
	}
	ts_data->spi = spi;
	ts_data->dev = &spi->dev;
	ts_data->log_level = 1;
	ts_data->bus_type = FTS_SPI_BUS;
	ts_data->bus_ver = 2;
	ts_data->edge_reject_level = 3;
	spi_set_drvdata(spi, ts_data);

	ret = fts_ts_probe_entry(ts_data);
	if (ret) {
		FTS_ERROR("Touch Screen(SPI BUS) driver probe fail");
		spi_set_drvdata(spi, NULL);
		kfree(ts_data);
		return ret;
	}

	fts_tran_init_finish();
	FTS_INFO("Touch Screen(SPI BUS) driver prboe successfully");
	return 0;
}

void fts_ts_remove(struct spi_device *spi)
{
	struct fts_ts_data *ts_data = spi_get_drvdata(spi);

	if (ts_data) {
		fts_ts_remove_entry(ts_data);
		spi_set_drvdata(spi, NULL);
		kfree(ts_data);
	}
}

/* ------------------------------------------------------------------ */
/* suspend / resume                                                   */
/* ------------------------------------------------------------------ */
int fts_ts_suspend(void)
{
	struct fts_ts_data *ts_data = fts_data;
	int ret;

	if (ts_data->suspended) {
		FTS_INFO("Already in suspend state");
		return 0;
	}
	if (ts_data->fw_loading) {
		FTS_INFO("fw upgrade in process, can't suspend");
		return 0;
	}

	ts_data->gesture_support = fts_tran_gesture_armed();
	fts_esdcheck_suspend(ts_data);

	if (!ts_data->gesture_support) {
		fts_irq_disable();
		FTS_INFO("make TP enter into sleep mode");
		{
			u8 cmd[2] = { FTS_REG_POWER_MODE, FTS_SLEEP_IN };

			ret = fts_write(cmd, 2);
			if (ret < 0)
				FTS_ERROR("set TP to sleep mode fail, ret=%d", ret);
		}
	} else {
		fts_gesture_suspend(ts_data);
	}

	fts_release_all_finger();
	ts_data->suspended = true;
	return 0;
}

int fts_ts_resume(void)
{
	struct fts_ts_data *ts_data = fts_data;
	u8 cmd[2];
	int ret;

	if (!ts_data->suspended) {
		FTS_DEBUG("Already in awake state");
		return 0;
	}

	ts_data->suspended = false;
	fts_release_all_finger();

	if (!ts_data->dummy_byte_valid)
		fts_reset_proc(200);

	fts_wait_tp_to_valid();
	fts_ex_mode_recovery(ts_data);
	fts_esdcheck_resume(ts_data);

	if (fts_tran_edge_state())
		fts_set_edge_reject_switch(fts_tran_edge_state());

	cmd[0] = FTS_REG_GAME_MODE;
	cmd[1] = fts_tran_charger_state() != 0;
	ret = fts_write(cmd, 2);
	if (ret < 0)
		FTS_ERROR("Write game_mode cmd failed\n");

	if (!ts_data->gesture_support)
		fts_irq_enable();
	else
		fts_gesture_resume(ts_data);
	return 0;
}

void fts_resume_work(struct work_struct *work)
{
	fts_ts_resume();
}

/* edge reject: reg 0x8c, 1 -> 0x01, 3 -> 0x02, otherwise 0 */
int fts_set_edge_reject_switch(int level)
{
	u8 cmd[2];
	int ret;

	FTS_INFO("++");
	FTS_INFO("set edge reject switch: %d", level);
	if (!fts_data) {
		FTS_ERROR("fts_data is null");
		return -EINVAL;
	}

	cmd[0] = FTS_REG_EDGE_REJECT;
	cmd[1] = level == 3 ? 2 : (level == 1 ? 1 : 0);
	if (fts_data->esdcheck_support)
		fts_esdcheck_proc_busy(fts_data, true);
	ret = fts_write(cmd, 2);
	if (ret < 0) {
		FTS_ERROR("Write edge reject switch command fail!");
	} else {
		ret = 0;
		fts_data->edge_reject_level = level;
		if (fts_data->esdcheck_support)
			fts_esdcheck_proc_busy(fts_data, false);
	}
	FTS_INFO("--");
	return ret;
}
