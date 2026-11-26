// SPDX-License-Identifier: GPL-2.0
/*
 * ili_report.c -- touch report path: packet validation, AP/debug/gesture/proximity/pen/i2cuart modes
 * ilitek_common.ko (ILITEK TDDI v3.0.9.2.230412, Transsion)
 */
#include "ilitek_v3.h"

#define ILI_MAX_TOUCH	5

/* reporting buffers kept static in the binary (touch_info / tran_PointInfo) */
struct ili_point {
	u16 id, x, y, valid;
};
static struct ili_point touch_info[6];
static struct ili_point tran_PointInfo[ILI_MAX_TOUCH];

#define ILI_FMT(i)	(((i)->f_76f | (i)->f_770 << 8) >> 8 & 7)		/* report resolution format */
#define ILI_CUST(i)	(((i)->f_76f | (i)->f_770 << 8) >> 11 & 0x1f)	/* customer type */

int ili_calc_packet_checksum(u8 *packet, u32 len)
{
	u32 i;
	int sum = 0;

	for (i = 0; i < len; i++)
		sum += packet[i];
	return -sum;
}

/* multiply/convert a raw sensor coordinate into the panel resolution */
static void ili_scale_point(u32 x, u32 y, u16 *ox, u16 *oy)
{
	u32 fmt = ILI_FMT(ilits);

	if (ilits->trans_xy) {
		*ox = x;
		*oy = y;
		return;
	}
	if (fmt == 1) {
		*ox = ilits->tp_max_x ? x * ilits->panel_w / ilits->tp_max_x : 0;
		*oy = ilits->tp_max_y ? y * ilits->panel_h / ilits->tp_max_y : 0;
	} else if (fmt == 0) {
		*ox = (x * ilits->panel_w) >> 11;
		*oy = (y * ilits->panel_h) >> 11;
	} else {
		*ox = *oy = 0;
	}
}

/* store one decoded point; returns false once the 6 slot table is full */
static void ili_add_point(int id, u32 x, u32 y)
{
	u16 sx, sy;
	int n = ilits->finger_num;

	if (n >= 6)
		BUG();

	ili_scale_point(x, y, &sx, &sy);
	touch_info[n].x = sx;
	touch_info[n].y = sy;
	if (id < ILI_MAX_TOUCH) {
		tran_PointInfo[id].x = sx;
		tran_PointInfo[id].y = sy;
		tran_PointInfo[id].id = id;
	}
	touch_info[n].id = id;
	touch_info[n].valid = 1;
	ipio_debug("original x = %d, y = %d\n", x, y);
	ilits->finger_num++;
}

void ili_touch_press(u32 x, u32 y, u32 pressure, u16 id)
{
	int boot = ili_tran_boot_mode();
	int mult = ili_tran_res_mult();
	u32 px = mult ? (u16)x / mult : 0;
	u32 py = mult ? (u16)y / mult : 0;

	if (ilits->touch_log_cnt == 0) {
		ipio_info("Touch Press[resolution_multiples:%d]: id = %d, x = %d, y = %d\n", mult, id, px, py);
		ilits->touch_log_cnt++;
	}
	if (boot != 2) {
		px = x;
		py = y;
	}
	input_event(ilits->input, EV_ABS, ABS_MT_SLOT, id);
	input_mt_report_slot_state(ilits->input, MT_TOOL_FINGER, true);
	input_event(ilits->input, EV_ABS, ABS_MT_POSITION_X, px & 0xffff);
	input_event(ilits->input, EV_ABS, ABS_MT_POSITION_Y, py & 0xffff);
}

void ili_touch_release(u32 x, u32 y, u16 id)
{
	if (ilits->finger_num == 0) {
		int mult = ili_tran_res_mult();

		ilits->touch_log_cnt = 0;
		ipio_info("Touch Release[resolution_multiples:%d]: id = %d, x = %d, y = %d\n", mult, id,
			  mult ? (u16)x / mult : 0, mult ? (u16)y / mult : 0);
	}
	input_event(ilits->input, EV_ABS, ABS_MT_SLOT, id);
	input_mt_report_slot_state(ilits->input, MT_TOOL_FINGER, false);
}

/* release every slot that was down in the previous frame and is gone now */
static void ili_release_gone_points(void)
{
	int i;

	for (i = 0; i < ILI_MAX_TOUCH; i++) {
		if (ilits->curt_touch[i] == 0 && ilits->last_touch[i] == 1) {
			ili_touch_release(tran_PointInfo[i].x, tran_PointInfo[i].y, i);
		}
		ilits->last_touch[i] = ilits->curt_touch[i];
	}
}

/* common tail of ap/debug mode: send the collected points to the input subsystem */
static void ili_report_frame(void)
{
	ipio_debug("figner number = %d, LastTouch = %d\n", ilits->finger_num, ilits->last_count);

	if (ilits->finger_num == 0) {
		if (ilits->last_count == 0)
			return;
		ili_release_gone_points();
		input_event(ilits->input, EV_KEY, BTN_TOUCH, 0);
		input_event(ilits->input, EV_KEY, BTN_TOOL_FINGER, 0);
		input_event(ilits->input, EV_SYN, SYN_REPORT, 0);
		ilits->last_count = 0;
	} else {
		int i;

		for (i = 0; i < ilits->finger_num; i++) {
			input_event(ilits->input, EV_KEY, BTN_TOUCH, 1);
			if (i == 6)
				BUG();
			ili_touch_press(touch_info[i].x, touch_info[i].y, 1, touch_info[i].id);
			input_event(ilits->input, EV_KEY, BTN_TOOL_FINGER, 1);
		}
		ili_release_gone_points();
		input_event(ilits->input, EV_SYN, SYN_REPORT, 0);
		ilits->last_count = ilits->finger_num;
	}
}

/* AP (demo) mode: 4 / 5 byte points depending on the report format */
void ili_report_ap_mode(u8 *buf, u32 len)
{
	int i;
	u32 x, y, fmt = ILI_FMT(ilits);
	bool std_cust = ILI_CUST(ilits) == ilits->customer_type_off;

	memset(touch_info, 0, sizeof(touch_info));
	ilits->finger_num = 0;

	for (i = 0; i < ILI_MAX_TOUCH; i++) {
		bool valid = true;

		x = y = 0;
		if (fmt == 0) {
			int o = std_cust ? 1 + 4 * i : 4 + 4 * i;
			u8 b1 = buf[o], b2 = buf[o + 1], b3 = buf[o + 2];

			if ((b1 & b2) == 0xff && b3 == 0xff) {
				valid = false;
			} else {
				if ((b1 & b2) == 0xff)
					b2 = 0xff;
				x = ((b1 >> 4) << 8) | b2;
				y = ((b1 & 0xf) << 8) | b3;
			}
		} else if (fmt == 1) {
			int o = 5 * i;
			u8 b1 = buf[4 + o], b2 = buf[5 + o], b3 = buf[6 + o], b4 = buf[7 + o];

			if ((b1 & b2) == 0xff && b3 == 0xff && b4 == 0xff) {
				valid = false;
			} else {
				x = b2 | (b1 << 8);
				y = (b3 << 8) | b4;
			}
		}

		if (valid) {
			ili_add_point(i, x, y);
			ilits->curt_touch[i] = 1;
		} else {
			ilits->curt_touch[i] = 0;
		}
	}

	ili_report_frame();
	ilitek_tddi_touch_customer_data_parsing(buf);
	ilitek_tddi_touch_send_debug_data(buf, len);
}

/* debug mode: 3 byte (fmt 0) / 4 byte (fmt 1) points, no customer data */
void ili_debug_mode_report_point(u8 *buf)
{
	int i;
	u32 x, y, fmt = ILI_FMT(ilits);

	memset(touch_info, 0, sizeof(touch_info));
	ilits->finger_num = 0;

	for (i = 0; i < ILI_MAX_TOUCH; i++) {
		bool valid = true;

		x = y = 0;
		if (fmt == 1) {
			u8 *p = buf + 4 * i;

			if ((p[0] & p[1]) == 0xff && p[2] == 0xff && p[3] == 0xff) {
				valid = false;
			} else {
				x = p[1] | (p[0] << 8);
				y = (p[2] << 8) | p[3];
			}
		} else if (fmt == 0) {
			u8 *p = buf + 3 * i;
			u8 b2 = p[1];

			if ((p[0] & p[1]) == 0xff && p[2] == 0xff) {
				valid = false;
			} else {
				if ((p[0] & p[1]) == 0xff)
					b2 = 0xff;
				x = ((p[0] >> 4) << 8) | b2;
				y = ((p[0] & 0xf) << 8) | p[2];
			}
		}

		if (valid) {
			ili_add_point(i, x, y);
			ilits->curt_touch[i] = 1;
		} else {
			ilits->curt_touch[i] = 0;
		}
	}

	ili_report_frame();
}

void ili_report_debug_mode(u8 *buf, u32 len)
{
	ili_debug_mode_report_point(buf + 5);
	ilitek_tddi_touch_customer_data_parsing(buf);
	ilitek_tddi_touch_send_debug_data(buf, len);
}

void ili_report_debug_lite_mode(u8 *buf, u32 len)
{
	ili_debug_mode_report_point(buf + 4);
	ilitek_tddi_touch_send_debug_data(buf, len);
}

/* ---- pen ---- */
/*
 * Pen packet layout (from the field extraction in the binary): byte0 = switch bits
 * (bit0 tip, bit1 barrel, bit2 eraser, bit4 in-range), bytes 2..3 x, 4..5 y, 10/11 tilt (s8),
 * 14..21 pressure curve.  Panels reporting pen_type != 0 (X6837) never take this path.
 */
static void ili_pen_report_point(u8 *pen)
{
	u32 x, y;

	if (!(pen[0] & 0x11)) {
		ilits->pen_active = 0;
		return;
	}
	ilits->pen_active = 1;
	ilits->pen_tip = pen[0] & 1;
	ilits->pen_barrel = pen[0] >> 1 & 1;
	ilits->pen_eraser = pen[0] >> 2 & 1;
	ilits->pen_btn4 = pen[0] >> 4 & 1;
	x = pen[2] << 8 | pen[3];
	y = pen[4] << 8 | pen[5];
	ilits->pen_tilt_x = (s8)pen[10];
	ilits->pen_tilt_y = (s8)pen[11];
	if (ilits->pen_tip)
		memcpy(ilits->pen_pressure, &pen[14], 8);
	ipio_debug("original x = %d, y = %d\n", x, y);
	ili_add_point(0, x, y);
}

void ili_pen_demo_mode_report_point(u8 *buf, u32 len, u8 sub)
{
	ipio_debug("Pen Switch = 0x%X\n", buf[0]);
	if (buf[len - 2 - 1] == 2) {
		ipio_debug("Report Switch, Only Report Hand\n");
		return;
	}
	if (!ilits->pen_input) {
		ilits->pen_report_flag = 0;
		return;
	}
	ilits->pen_report_flag = 1;
	ilits->finger_num = 0;
	ili_pen_report_point(buf + 0x23 - sub);
	if (ilits->pen_active && ilits->pen_input) {
		input_report_abs(ilits->pen_input, ABS_X, touch_info[0].x);
		input_report_abs(ilits->pen_input, ABS_Y, touch_info[0].y);
		input_report_abs(ilits->pen_input, ABS_PRESSURE, ilits->pen_pressure[0] | ilits->pen_pressure[1] << 8);
		input_report_key(ilits->pen_input, BTN_TOUCH, ilits->pen_tip);
		input_report_key(ilits->pen_input, BTN_STYLUS, ilits->pen_barrel);
		input_report_key(ilits->pen_input, BTN_TOOL_PEN, 1);
		input_sync(ilits->pen_input);
	} else if (ilits->pen_input && ilits->pen_release_flag) {
		input_report_key(ilits->pen_input, BTN_TOUCH, 0);
		input_report_key(ilits->pen_input, BTN_TOOL_PEN, 0);
		input_sync(ilits->pen_input);
	}
	ilits->pen_release_flag = ilits->pen_active;
}

void ili_pen_debug_mode_report_point(u8 *buf, u32 len, u8 sub)
{
	ili_pen_demo_mode_report_point(buf, len, sub);
}

void ili_report_pen_ap_mode(u8 *buf, u32 len)
{
	ili_pen_demo_mode_report_point(buf, len, 0);
	ili_report_ap_mode(buf, len);
}

void ili_report_pen_debug_mode(u8 *buf, u32 len)
{
	ilits->touch_num = 6;
	ipio_debug("Pen Type = 0x%X, Max Touch Num = %d, Pen Data Mode = %d\n",
		   ilits->pen_mode_690, 6, ilits->pen_data_mode);
	ili_pen_debug_mode_report_point(buf + 5, len, 5);
	ili_debug_mode_report_point(buf + 4);
	ilitek_tddi_touch_send_debug_data(buf, len);
}

/* ---- customer (extra) data, logging only ---- */
void ilitek_tddi_touch_customer_data_parsing(u8 *buf)
{
	struct { u8 finger; u16 degree; u16 width; } pts[5];
	u8 *base, *info;
	int fmt, i, stride, off, ptlen;
	u32 sz;

	memset(pts, 0, sizeof(pts));
	ilits->finger_num = 0;

	if (ilits->f_770 & 0xf8)
		return;

	fmt = ILI_FMT(ilits);
	if (ilits->tp_data_fmt == 1) {
		/* debug data format: points follow the raw sensor data */
		sz = (ilits->srx * 2 + (ilits->stx + ilits->ych_num * ilits->xch_num) * 2);
		if (fmt == 1) {
			base = buf + sz + 0x2d + 5; stride = 5; ptlen = 4; off = 8;
			info = buf + sz + 99;
		} else if (fmt == 0) {
			base = buf + sz + 0x23 + 5; stride = 5; ptlen = 3; off = 7;
			info = buf + sz + 0x59;
		} else {
			return;
		}
		for (i = 0; i < 5; i++) {
			u8 *chk = buf + off + i * (ptlen);
			bool used = ptlen == 4 ? (chk[-3] != 0xff || chk[-2] != 0xff || chk[-1] != 0xff || chk[0] != 0xff)
					       : (chk[-2] != 0xff || chk[-1] != 0xff || chk[0] != 0xff);

			if (!used)
				continue;
			pts[ilits->finger_num].finger = base[i * stride - 1];
			pts[ilits->finger_num].degree = get_unaligned_be16(base + i * stride);
			pts[ilits->finger_num].width = get_unaligned_be16(base + i * stride + 2);
			ipio_debug("finger = %d, degree = %d, width_major = %d, width_minor = %d\n",
				   pts[ilits->finger_num].finger, pts[ilits->finger_num].degree, pts[ilits->finger_num].width, 0);
			ilits->finger_num++;
		}
		ipio_debug("palmflag = %d\n", (buf[sz + (fmt == 1 ? 0x2d : 0x23) + 0x38] >> 3) & 1);
		for (i = 0; i < 16; i++)
			ipio_debug("Other Information u8[%d]:%02x\n", i, info[i]);
	} else if (ilits->tp_data_fmt == 0) {
		if (fmt == 0) {
			u8 *p = buf + 0x31;

			for (i = 0; i < 5; i++) {
				u8 *c = buf + 6 + i * 4;

				if (c[-2] == 0xff && c[-1] == 0xff && c[0] == 0xff)
					continue;
				pts[ilits->finger_num].finger = p[i * 5 - 4];
				pts[ilits->finger_num].degree = get_unaligned_be16(p + i * 5 - 3);
				pts[ilits->finger_num].width = get_unaligned_be16(p + i * 5 - 1);
				ipio_debug("finger = %d, degree = %d, width_major = %d, width_minor = %d\n",
					   pts[ilits->finger_num].finger, pts[ilits->finger_num].degree, pts[ilits->finger_num].width, 0);
				ilits->finger_num++;
			}
			ipio_debug("palmflag = %d\n", (buf[0x61] >> 3) & 1);
			for (i = 0; i < 15; i++)
				ipio_debug("Other Information u8[%d]:%02x\n", i, buf[0x5f + i]);
		} else if (fmt == 1) {
			u8 *p = buf + 0x37;

			for (i = 0; i < 5; i++) {
				u8 *c = p + i * 5 - 0x33;

				if (c[0] == 0xff && c[1] == 0xff && c[2] == 0xff && c[3] == 0xff)
					continue;
				pts[ilits->finger_num].finger = p[i * 5];
				pts[ilits->finger_num].degree = get_unaligned_be16(p + i * 5 + 1);
				pts[ilits->finger_num].width = get_unaligned_be16(p + i * 5 + 3);
				ipio_debug("finger = %d, degree = %d, width_major = %d, width_minor = %d\n",
					   pts[ilits->finger_num].finger, pts[ilits->finger_num].degree, pts[ilits->finger_num].width, 0);
				ilits->finger_num++;
			}
			ipio_debug("palmflag = %d\n", (buf[0x6b] >> 3) & 1);
			for (i = 0; i < 15; i++)
				ipio_debug("Other Information u8[%d]:%02x\n", i, buf[0x69 + i]);
		}
	}
}

/* ---- data for the /proc debug nodes (ilitek_node) ---- */
struct ili_frame_slot {
	u8 mark;
	u8 pad[7];
	u8 *buf;
};

void ilitek_tddi_touch_send_debug_data(u8 *buf, int len)
{
	struct ili_frame_slot *slots;
	int idx;

	mutex_lock(&ilits->debug_mutex);

	if (ilits->debug_frame_mode) {
		idx = ilits->frame_idx;
		slots = ilits->frame_buf;
		if (slots[idx].mark == 0) {
			ilits->frame_idx = (idx + 1) % 256;
		} else {
			ilits->frame_full = 1;
			idx = idx ? idx - 1 : 255;
			ipio_debug("Frame buf is full. \n");
		}
		if (!slots[idx].buf) {
			ipio_err("BUFFER %d error\n", idx);
			goto out;
		}
		if (len > 0x17ff)
			len = 0x1800;
		memcpy(slots[idx].buf, buf, len);
		slots[idx].mark = 1;
	} else {
		if (!ilits->pingpong_en)
			goto out;
		idx = ilits->pingpong_idx;
		slots = ilits->pingpong_buf;
		ipio_debug("ping pong buffer index = %d, mark = %d \n", idx, slots[idx].mark);
		if (!slots[idx].buf) {
			ipio_err("INPUT BUFFER %d error\n", idx);
			goto out;
		}
		if (ilits->pingpong_idx < 0x100) {
			if (len > 0x17ff)
				len = 0x1800;
			memcpy(slots[idx].buf, buf, len);
			ilits->pingpong_idx++;
			slots[idx].mark = 1;
		} else {
			ipio_debug("input buffer is fully.\n");
		}
	}
	wake_up_interruptible_all(&ilits->inq);
out:
	mutex_unlock(&ilits->debug_mutex);
}

/* ---- gesture / proximity / i2cuart ---- */
void ili_report_gesture_mode(u8 *buf, int len)
{
	u16 *g = ilits->gcoord;
	u32 fmt = ILI_FMT(ilits);
	u16 code = 0;

	if (fmt == 0 || fmt == 1) {
		u8 tmp[0xdd];
		int cap = fmt == 0 ? 0xaa : 0xdd;

		memcpy(tmp, buf, min(len, cap));
		code = tmp[1];
	}

	memset(g, 0, 0x38);
	g[0] = code;

	if (ili_tran_gesture_translate(g[0]) < 0)
		ipio_err("[GESTURE]gesture touch data report fail");
	else
		ipio_info("gesture code = 0x%x\n", g[0]);

	ilitek_tddi_touch_send_debug_data(buf, len);
}

void ili_report_proximity_mode(u8 *buf)
{
	struct input_dev *in = ilits->input;
	const char *state;

	if (!ilits->prox_mode) {
		ipio_err("proximity face mode Error\n");
		return;
	}

	ili_irq_disable();
	if (buf[1] >= 1 && buf[1] <= 3) {
		ipio_debug("Set proximity State : Near, cmd : %X\n", buf[1]);
		if (ilits->tp_mode == 0 && ilits->power_status && !ilits->prox_face) {
			input_event(in, EV_KEY, KEY_POWER, 1);
			input_event(in, EV_SYN, SYN_REPORT, 0);
			input_event(in, EV_KEY, KEY_POWER, 0);
			input_event(in, EV_SYN, SYN_REPORT, 0);
			ilits->prox_face = 1;
		}
		state = "Near";
	} else if (buf[1] == 5) {
		ipio_debug("Set proximity State : Far, cmd : %X\n", 5);
		if (ilits->tp_mode == 0xf && !ilits->power_status && ilits->prox_face) {
			input_event(in, EV_KEY, KEY_POWER, 1);
			input_event(in, EV_SYN, SYN_REPORT, 0);
			input_event(in, EV_KEY, KEY_POWER, 0);
			input_event(in, EV_SYN, SYN_REPORT, 0);
			ilits->prox_face = 0;
		}
		state = "Far";
	} else {
		ipio_debug("Set proximity State : Ignore, cmd : %X\n", buf[1]);
		state = "Ignore";
	}

	ipio_debug("TP mode (0x%x)\n", ilits->tp_mode);
	ipio_debug("power_status %s\n", ilits->power_status ? "True" : "False");
	ipio_debug("proxmity face status : %s, proxmity face : %s\n", state, ilits->prox_face ? "True" : "False");
	ili_irq_enable();
}

void ili_report_i2cuart_mode(u8 *buf, int len)
{
	int actual = len - 5;
	int type = buf[3] & 0xf;
	int unit, need, uart_len;
	u8 *uart_buf, *total;

	ipio_debug("data[3] = %x, type = %x, actual_len = %d\n", buf[3], type, actual);

	if (type > 6 || !((1 << type) & 0x43)) {
		if ((buf[3] & 0xe) == 2)
			unit = 2;
		else
			unit = (buf[3] & 0xe) == 4 ? 4 : 0;
	} else {
		unit = 1;
	}

	need = buf[2] * buf[1] * unit;
	ipio_debug("need_read_len = %d  one_data_bytes = %d\n", need + 1, unit);

	if (need < actual) {
		ilitek_tddi_touch_send_debug_data(buf, len);
		return;
	}

	uart_len = need + 1 - actual;
	ipio_debug("uart len = %d\n", uart_len);

	uart_buf = kmalloc(uart_len, GFP_KERNEL | __GFP_ZERO);
	if (!uart_buf) {
		ipio_err("Failed to allocate uart_buf memory %ld\n", (long)uart_buf);
		return;
	}
	if (ili_wr(NULL, 0, uart_buf, uart_len, false) < 0) {
		ipio_err("i2cuart read data failed\n");
		kfree(uart_buf);
		return;
	}
	total = kmalloc(uart_len + len, GFP_KERNEL | __GFP_ZERO);
	if (!total) {
		ipio_err("Failed to allocate total_buf memory %ld\n", (long)total);
		kfree(uart_buf);
		return;
	}
	memcpy(total, buf, len);
	memcpy(total + len, uart_buf, uart_len);
	ilitek_tddi_touch_send_debug_data(total, uart_len + len);
	kfree(uart_buf);
	kfree(total);
}

/* ---- demo mode debug info ---- */
struct ili_demo_info_id0 {
	u8 id;
	u8 pwr_sys_tp;		/* 2:0 powr state, 5:3 sys state, 7:6 tp state */
	u16 flags;
	u32 algo;
	u8 hop;
	u8 hop_hi;
	u8 rsv3, rsv4;
} __packed;

void ili_demo_debug_info_id0(u8 *buf, int len)
{
	struct ili_demo_info_id0 d;
	int n = min_t(int, len, 0xb);

	memset(&d, 0, sizeof(d));
	memcpy(&d, buf, n);

	ipio_info("id0 len = %d,strucy len = %d", len, 0xc);
	ipio_info("id = %d\n", d.id);
	ipio_info("app_sys_powr_state_e = %d\n", d.pwr_sys_tp & 7);
	ipio_info("app_sys_state_e = %d\n", (d.pwr_sys_tp & 0x38) >> 3);
	ipio_info("tp_state_e = %d\n", d.pwr_sys_tp >> 6);
	ipio_info("touch_palm_state_e = %d\n", d.flags & 3);
	ipio_info("app_an_statu_e = %d\n", d.flags >> 2 & 7);
	ipio_info("app_sys_bg_err = %d\n", d.flags >> 5 & 1);
	ipio_info("g_b_wrong_bg = %d\n", d.flags >> 6 & 1);
	ipio_info("reserved0 = %d\n", d.flags >> 7 & 1);
	ipio_info("normal_mode = %d\n", d.flags >> 8 & 1);
	ipio_info("charger_mode = %d\n", d.flags >> 9 & 1);
	ipio_info("glove_mode = %d\n", d.flags >> 10 & 1);
	ipio_info("stylus_mode = %d\n", d.flags >> 11 & 1);
	ipio_info("multi_mode = %d\n", d.flags >> 12 & 1);
	ipio_info("noise_mode = %d\n", d.flags >> 13 & 1);
	ipio_info("palm_plus_mode = %d\n", d.flags >> 14 & 1);
	ipio_info("floating_mode = %d\n", d.flags >> 15);
	ipio_info("algo_pt_status0 = %d\n", d.algo & 7);
	ipio_info("algo_pt_status1 = %d\n", d.algo >> 3 & 7);
	ipio_info("algo_pt_status2 = %d\n", d.algo >> 6 & 7);
	ipio_info("algo_pt_status3 = %d\n", d.algo >> 9 & 7);
	ipio_info("algo_pt_status4 = %d\n", d.algo >> 12 & 7);
	ipio_info("algo_pt_status5 = %d\n", d.algo >> 15 & 7);
	ipio_info("algo_pt_status6 = %d\n", d.algo >> 18 & 7);
	ipio_info("algo_pt_status7 = %d\n", d.algo >> 21 & 7);
	ipio_info("algo_pt_status8 = %d\n", d.algo >> 24 & 7);
	ipio_info("algo_pt_status9 = %d\n", d.algo >> 27 & 7);
	ipio_info("reserved2 = %d\n", d.algo >> 30);
	ipio_info("hopping_flg = %d\n", d.hop & 1);
	ipio_info("hopping_index = %d\n", (d.hop & 0x3e) >> 1);
	ipio_info("frequency = %d\n", (d.hop & 0xc0) << 2 | d.hop_hi);
	ipio_info("reserved3 = %d\n", d.rsv3);
	ipio_info("reserved4 = %d\n", d.rsv4);
}

void ili_demo_debug_info_mode(u8 *buf, int len)
{
	u32 fmt = ILI_FMT(ilits);
	int off = fmt == 1 ? 0x48 : 0x2b;
	u8 *info;

	ili_report_ap_mode(buf, len);

	if (fmt == 0)
		off = 0x2b;
	info = buf + off;
	ipio_info("info len = %d ,id = %d\n", info[0], info[1]);
	if (info[1] == 0)
		((void (*)(u8 *, int))ilits->demo_info_hook)(info + 1, info[0]);
	else
		ipio_info("Not support this id %d\n", info[1]);
}

/* ---- IRQ bottom half: read, validate and dispatch one report ---- */
int ili_report_handler(void)
{
	bool dbg = debug_en;
	int len, ret = 0;
	u8 *buf, id;
	int sum;

	if (!ilits->input_registered || !ilits->report || atomic_read(&ilits->tp_reset) ||
	    atomic_read(&ilits->ignore_report) || atomic_read(&ilits->fw_stat) ||
	    atomic_read(&ilits->tp_sw_mode) || atomic_read(&ilits->mp_stat) ||
	    atomic_read(&ilits->tp_sleep)) {
		ipio_info("ignore report request\n");
		return -EINVAL;
	}

	if (ilits->recovery) {
		ipio_info("ignore int triggered by recovery\n");
		return -EINVAL;
	}

	if (ilits->esd_enable || ilits->wq_bat_enable)
		ili_wq_ctrl(0, 0);
	if (ilits->wq_bat_enable)
		ili_wq_ctrl(1, 0);

	if (ilits->tp_mode == 0xf) {
		pm_wakeup_ws_event(ilits->ws, 500, false);
		if (ilits->resume_wait &&
		    !wait_for_completion_timeout(&ilits->resume_done, msecs_to_jiffies(700)))
			ipio_err("system(spi) can't finished resuming procedure.");
	}

	len = ilits->tp_data_len;
	ipio_debug("Packget length = %d\n", len);
	if (len == 0 || len > 0x1800) {
		ipio_err("Length of packet is invaild\n");
		goto done;
	}

	memset(ilits->tr_buf, 0, len);
	/* gesture suspend: the IC's SPI pll is gated, wake it before the 0x83 read */
	if (ilits->tp_mode == 0xf && ilits->suspended_by_ddi)
		ili_spi_pll_clk_wakeup();
	ret = ili_wr(NULL, 0, ilits->tr_buf, len, false);
	buf = ilits->tr_buf;

	if (buf[0] == 0xbc) {
		/* proximity face reports share the read path */
		if (ilits->prox_mode == 2) {
			u8 st = buf[1];

			if (st >= 1 && st <= 3)
				ipio_debug("proxmity face status : Near, cmd : %X\n", st);
			else if (st == 5)
				ipio_debug("proxmity face status : Far, cmd : %X\n", st);
			else
				ipio_debug("proxmity face status : Ignore, cmd : %X\n", st);
		} else if (ilits->prox_mode == 1) {
			ili_report_proximity_mode(buf);
		}
		goto done;
	}

	if (ret < 0) {
		ipio_err("Read report packet failed, ret = %d\n", ret);
		if (ret != -2)
			goto done;

		ilits->recovery = 1;
		ili_ic_get_pc_counter(-2);
		if (ilits->cascade_mask & 0xe) {
			ilits->f_753 = 1;
			ili_ic_get_pc_counter(-2);
			ilits->f_753 = 0;
		}

		if (ilits->tp_mode == 0xf && ilits->gesture_on && !ilits->prox_near) {
			int (*recover)(void) = (void *)ilits->esd_gesture;

			ipio_err("Gesture failed, doing gesture recovery\n");
			atomic_set(&ilits->esd_stat, 1);
			ipio_info("Doing gesture recovery\n");
			if (recover() < 0)
				ipio_err("Failed to recover gesture\n");
			atomic_set(&ilits->esd_stat, 0);
		} else {
			ipio_err("SPI ACK failed, doing spi recovery\n");
			atomic_set(&ilits->esd_stat, 1);
			ipio_info("Doing spi recovery\n");
			if (ili_fw_upgrade_handler() < 0)
				ipio_err("FW upgrade failed\n");
			atomic_set(&ilits->esd_stat, 0);
		}
		msleep(100);
		ret = -2;
		ilits->recovery = 0;
		goto done;
	}

	ili_dump_data(buf, 8, len, 0, "finger report");
	id = buf[0];
	if (id == 0xaa && (ilits->f_770 & 7))
		len = 0xdd;
	else if (id == 0xaa)
		len = 0xaa;

	sum = ili_calc_packet_checksum(buf, len - 1);
	ipio_debug("Packet ID = %x\n", id);
	if (buf[len - 1] != (u8)sum && id != 0x7a) {
		ipio_err("Checksum Error (0x%X)! Pack = 0x%X, len = %d\n", (u8)sum, buf[len - 1], len);
		debug_en = true;
		ili_dump_data(buf, 8, len, 0, "finger report with wrong");
		ret = -EINVAL;
		debug_en = dbg;
		goto done;
	}

	if (id == 0xb7) {
		buf += 3;
		id = buf[0];
	}

	switch (id) {
	case 0x5b:
		if (ilits->pen_type == 0) {
			ipio_debug("Report Switch = 0x%X\n", buf[len - 2]);
			ili_report_pen_ap_mode(buf, len);
			break;
		}
		fallthrough;
	case 0x5a:
		ili_report_ap_mode(buf, len);
		break;
	case 0x5c:
		ili_demo_debug_info_mode(buf, len);
		break;
	case 0x7a:
		ili_report_i2cuart_mode(buf, len);
		break;
	case 0x9a:
		ili_debug_mode_report_point(buf + 4);
		ilitek_tddi_touch_send_debug_data(buf, len);
		break;
	case 0xa8:
		if (ilits->pen_type == 0) {
			ipio_debug("Report Switch = 0x%X\n", buf[len - 2]);
			ili_report_pen_debug_mode(buf, len);
			break;
		}
		fallthrough;
	case 0xa7:
		ili_debug_mode_report_point(buf + 5);
		ilitek_tddi_touch_customer_data_parsing(buf);
		ilitek_tddi_touch_send_debug_data(buf, len);
		break;
	case 0xaa:
		ili_report_gesture_mode(buf, len);
		break;
	case 0xae:
		ipio_info("gesture fail reason code = 0x%02x", buf[1]);
		break;
	default:
		ipio_err("Unknown packet id, %x\n", id);
		break;
	}

done:
	if (ilits->tp_mode != 0xf) {
		ili_wq_ctrl(0, 1);
		ili_wq_ctrl(1, 1);
	}
	return ret;
}
