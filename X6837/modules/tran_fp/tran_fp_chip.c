// SPDX-License-Identifier: GPL-2.0
/*
 * Transsion unified fingerprint driver: sensor id readers and chip detection.
 * Each vendor reader performs that vendor's id read sequence over SPI and
 * stores the raw bytes in id[16]; tran_get_fp_sensor_chip_id() then
 * identifies the vendor from those bytes.
 */
#include <linux/delay.h>
#include <linux/module.h>
#include <linux/of.h>
#include <linux/slab.h>
#include <linux/spi/spi.h>

#include "tran_fp.h"

/* one scratch buffer pair, DMA-safe */
struct fp_bufs {
	u8 w[16];
	u8 r[16];
};

static struct fp_bufs *fp_bufs_get(void)
{
	return kzalloc(sizeof(struct fp_bufs), GFP_KERNEL);
}

static int fp_xfer(struct fp_bufs *b, const void *w, size_t wlen, u32 len)
{
	memset(b->w, 0, sizeof(b->w));
	memset(b->r, 0, sizeof(b->r));
	memcpy(b->w, w, wlen);
	return tran_fp_spi_xfer(g_tran_fp_datap, b->w, b->r, len);
}

static void reset_pulse(u32 low_us, u32 high_us)
{
	struct tran_fp_data *d = g_tran_fp_datap;

	d->ops.reset_sensor(d, low_us, high_us);
}

/* Goodix: cmd 0xf0 / 0xf1, id is read at byte 5..8 */
int gf_spi_transfer(u8 *id)
{
	struct tran_fp_data *d = g_tran_fp_datap;
	u8 *buf = d->tx_buf;
	u32 v;

	reset_pulse(10000, 10000);
	memset(buf, 0, 16);
	buf[0] = 0xf0;
	buf[4] = 0xf1;
	tran_fp_spi_xfer(d, buf, buf, 3);
	tran_fp_spi_xfer(d, buf + 4, buf + 4, 5);
	memcpy(&v, buf + 5, 4);
	fp_info("%s rx_test fp id:0x%x 0x%x 0x%x 0x%x \n\n", __func__,
		v & 0xff, (v >> 8) & 0xff, (v >> 16) & 0xff, v >> 24);
	memcpy(id, &v, 4);
	return 0;
}

/* OXI: write 0xff3e, id is the 2 bytes read back at offset 2 */
int of_spi_transfer(u8 *id)
{
	struct tran_fp_data *d = g_tran_fp_datap;
	struct fp_bufs *b = fp_bufs_get();
	static const u8 cmd[2] = { 0x3e, 0xff };

	if (!b)
		return -ENOMEM;
	reset_pulse(10000, 10000);
	memcpy(b->w, cmd, 2);
	tran_fp_spi_xfer(d, b->w, b->w, 4);
	fp_info("%s rx_test fp id:0x%x 0x%x 0x%x 0x%x \n\n", __func__,
		b->w[2], b->w[3], 0, 0);
	id[0] = b->w[2];
	id[1] = b->w[3];
	kfree(b);
	return 0;
}

/* Egis: write 0x20, id is bytes 2..3 */
int egf_spi_transfer(u8 *id)
{
	struct tran_fp_data *d = g_tran_fp_datap;
	struct fp_bufs *b = fp_bufs_get();

	if (!b)
		return -ENOMEM;
	reset_pulse(3000, 12000);
	b->w[0] = 0x20;
	tran_fp_spi_xfer(d, b->w, b->w, 4);
	fp_info(" rx_test fp id:%#2x %#2x %#2x %#2x \n\n", b->w[0], b->w[1], b->w[2], b->w[3]);
	id[0] = b->w[2];
	id[1] = b->w[3];
	kfree(b);
	return 0;
}

/* FPC: cmd 0xfc then 2 id bytes */
int ff_spi_transfer(u8 *id)
{
	struct tran_fp_data *d = g_tran_fp_datap;
	struct fp_bufs *b = fp_bufs_get();

	if (!b)
		return -ENOMEM;
	reset_pulse(5000, 2000);
	b->w[0] = 0xfc;
	tran_fp_spi_xfer2(d, b->w, NULL, 1, b->w + 2, b->w + 4, 2);
	fp_info(" rx_test fp id:%#2x %#2x \n", b->w[4], b->w[5]);
	id[0] = b->w[4];
	id[1] = b->w[5];
	kfree(b);
	return 0;
}

/* Silead: 0xfc then 7 bytes, id is bytes 2..5 */
int sif_spi_transfer(u8 *id)
{
	struct tran_fp_data *d = g_tran_fp_datap;
	struct fp_bufs *b = fp_bufs_get();

	if (!b)
		return -ENOMEM;
	reset_pulse(5000, 3000);
	b->w[0] = 0xfc;
	tran_fp_spi_xfer(d, b->w, b->w, 7);
	fp_info("%s rx_test fp id:%#2x %#2x %#2x %#2x \n\n", __func__,
		b->w[2], b->w[3], b->w[4], b->w[5]);
	id[0] = b->w[2];
	id[1] = b->w[3];
	id[2] = b->w[4];
	id[3] = b->w[5];
	kfree(b);
	return 0;
}

/* Cdfinger: read work mode (cmd 0x18), then the 4 id bytes (cmd "tfff") */
int cdf_spi_transfer(u8 *id)
{
	struct tran_fp_data *d = g_tran_fp_datap;
	struct fp_bufs *b = fp_bufs_get();
	static const u8 c_mode[1] = { 0x18 };
	static const u8 c_id[4] = { 0x74, 0x66, 0x66, 0x66 };
	u8 mode;

	if (!b)
		return -ENOMEM;
	reset_pulse(1000, 2000);
	memcpy(b->w, c_mode, 1);
	tran_fp_spi_xfer(d, b->w, b->r, 1);
	mode = b->r[0];
	udelay(1000);
	fp_info(" work mode(%#2x)\n\n", mode);
	memcpy(b->w, c_id, 4);
	tran_fp_spi_xfer(d, b->w, b->w, 4);
	fp_info(" rx_test fp id:%#2x %#2x %#2x %#2x \n\n", b->w[0], b->w[1], b->w[2], b->w[3]);
	if (mode == 1)
		memcpy(id, b->w, 4);
	kfree(b);
	return 0;
}

/* Chipone: ICNx part number (retry up to 5 times) */
int cf_spi_transfer(u8 *id)
{
	struct fp_bufs *b = fp_bufs_get();
	static const u8 cmd0[2] = { 0x08, 0x55 };
	static const u8 cmd1[3] = { 0x00, 0x00, 0x00 };
	int tries = 4;

	if (!b)
		return -ENOMEM;
	reset_pulse(2000, 5000);
	fp_dbg("[%s][%d](..) enter.\n\n", "chipone_read_sensor_id", __LINE__);
	do {
		if (fp_xfer(b, cmd0, sizeof(cmd0), 6)) {
			fp_err("SPI transfer failed\n\n");
		} else if (fp_xfer(b, cmd1, sizeof(cmd1), 7)) {
			fp_err("SPI transfer failed\n\n");
		} else {
			fp_info("fpsensor FINGERPRINT CHIPID is ICNT%2x%2x , trytimes = %d\n\n",
				b->r[1], b->r[2], tries);
			if ((u8)(b->r[1] - 0x71) < 3) {
				fp_info("fpsensor get chipid success!\n");
				break;
			}
		}
	} while (tries-- > 0);
	memcpy(id, b->r, 12);
	kfree(b);
	return 0;
}

/* Sunwave / Fortsense */
int sf_spi_transfer(u8 *id)
{
	struct fp_bufs *b = fp_bufs_get();
	static const u8 c_id[2] = { 0xa0, 0x5f };
	static const u8 c_e4[4] = { 0x08, 0xf7, 0x00, 0xe4 };
	static const u8 c_9006[4] = { 0x60, 0x9f, 0x02, 0x00 };
	static const u8 c_9022a[11] = { 0x65, 0x9a, 0x00, 0x04, 0x20, 0x04, 0x86 };
	static const u8 c_9022b[12] = { 0x65, 0x9a, 0x00, 0x02, 0x20, 0x01, 0x41 };
	u8 saved[16] = {};
	bool sw90xx = false;
	int tries;

	if (!b)
		return -ENOMEM;
	reset_pulse(2000, 6000);
	fp_dbg("[%s][%d](..) enter.\n\n", "sf_read_sensor_id", __LINE__);
	usleep_range(4000, 4450);

	for (tries = 0; tries < 2; tries++) {
		if (fp_xfer(b, c_id, sizeof(c_id), 6)) {
			fp_err("sw90xx SPI transfer failed\n\n");
			continue;
		}
		if (b->r[2] == 'S' && b->r[3] == 'u' && b->r[4] == 'n' && b->r[5] == 'W') {
			fp_info("sw90xx read chip is ok\n\n");
			memcpy(saved, b->r, 12);
			sw90xx = true;
		}
		udelay(1000);
		if (fp_xfer(b, c_e4, sizeof(c_e4), 4)) {
			fp_err("sw9006 SPI transfer failed\n\n");
			continue;
		}
		if (fp_xfer(b, c_9006, 3, 6)) {
			fp_err("8205 sw9006 SPI transfer failed\n\n");
			continue;
		}
		if (b->r[4] == 0x82 && b->r[5] == 0x33) {
			fp_info("chip is sw9006\n");
			goto out;
		}
		if (sw90xx) {
			fp_info("chip is sw9008\n");
			memcpy(b->r, saved, 12);
			goto out;
		}
		reset_pulse(2000, 10000);
		if (fp_xfer(b, c_9022a, 7, 0xb)) {
			fp_err("sw9022 SPI transfer failed\n\n");
			sw90xx = false;
			continue;
		}
		if (b->r[7] == 'S' && b->r[8] == 'u' && b->r[9] == 'n' && b->r[10] == 'W')
			fp_info("sw9022 or fs9722 read chip is ok\n");
		udelay(1000);
		if (fp_xfer(b, c_9022b, 7, 0xc)) {
			fp_err("SPI transfer failed\n\n");
			sw90xx = false;
			continue;
		}
		if (b->r[7] == 0x93) {
			fp_info("chip is sw9022\n\n");
			goto out;
		}
		if (b->r[7] == 0x97 || b->r[7] == 0x95) {
			fp_info("chip is fs9722\n\n");
			goto out;
		}
		sw90xx = false;
	}
out:
	memcpy(id, b->r, 12);
	kfree(b);
	return 0;
}

/* Focaltech */
int ftf_spi_transfer(u8 *id)
{
	struct fp_bufs *b = fp_bufs_get();
	static const u8 c1[4] = { 0x09, 0xf6, 0xc6, 0x01 };
	static const u8 c2[8] = { 0x04, 0xfb, 0x9a, 0x8b, 0x00, 0x00, 0x00, 0x01 };
	static const u8 c3[2] = { 0x06, 0xf9 };
	static const u8 c4[9] = { 0x05, 0xfa, 0x85, 0xc0, 0x00, 0x00, 0x00, 0x00, 0x02 };
	static const u8 c5[4] = { 0x09, 0xf6, 0xa4, 0x01 };
	static const u8 c6[4] = { 0x04, 0xfb, 0x85, 0xc0 };
	int tries = -2;

	if (!b)
		return -ENOMEM;
	reset_pulse(5000, 3000);
	usleep_range(2000, 2250);

	for (;;) {
		u16 idv;

		if (fp_xfer(b, c1, 4, 4)) {
			fp_err("SPI transfer failed\n\n");
			goto next;
		}
		if (fp_xfer(b, c2, 8, 8)) {
			fp_err("SPI transfer failed\n\n");
			goto next;
		}
		fp_info(" readbuf[6] = %#2x, readbuf[7] = %#2x\n", b->r[6], b->r[7]);
		idv = (b->r[6] << 8) | b->r[7];
		if (idv == 0x9362 || idv == 0x9371) {
			fp_info(" focaltech read chip id success!\n");
			break;
		}
		if (fp_xfer(b, c3, 2, 4) || fp_xfer(b, c4, sizeof(c4), 12) ||
		    fp_xfer(b, c5, 4, 4) || fp_xfer(b, c6, 4, 8)) {
			fp_err("SPI transfer failed\n\n");
			goto next;
		}
		fp_info(" 2nd readbuf[6] = %#2x, readbuf[7] = %#2x\n", b->r[6], b->r[7]);
		if ((u16)((b->r[6] << 8) | b->r[7]) == 0x95a8) {
			fp_info(" focaltech read chip id success!\n");
			break;
		}
next:
		if (tries++ == -1)
			break;
	}
	memcpy(id, b->r, 12);
	kfree(b);
	return 0;
}

typedef int (*fp_id_fn)(u8 *id);

static int vendor_in_dts(struct device_node *np, const char *prop)
{
	return of_find_property(np, prop, NULL) != NULL;
}

enum { FP_ID_UNKNOWN = -1 };


/* returns >=0 when a vendor was recognised, -1 otherwise */
static int tran_fp_classify(struct tran_fp_data *d, const u8 *id)
{
	u8 b0 = id[0], b1 = id[1], b2 = id[2], b3 = id[3];
	u8 b4 = id[4], b5 = id[5], b7 = id[7];
	u16 sv = (id[6] << 8) | id[7];
	u32 id32 = id[0] | (id[1] << 8) | (id[2] << 16) | (id[3] << 24);

	/* Goodix */
	if (b0 == 0x12 && (b1 == 0x12 || b1 == 0x31)) {
		if (b1 == 0x31) {
			fp_info("this is GW9578 type optical finger chip without mcu or capacitance finger chip of Goodix\n");
			tran_fp_setup_goodix(d, 0);
		} else {
			fp_info("this is G6 type optical finger chip without mcu or capacitance finger chip of Goodix\n");
			tran_fp_setup_goodix(d, 1);
		}
		return FP_VENDOR_GOODIX;
	}
	if (b2 == 0 && b3 == 0x26) {
		fp_info("this is G6X type optical finger chip without mcu or capacitance finger chip of Goodix\n");
		tran_fp_setup_goodix(d, 2);
		return FP_VENDOR_GOODIX;
	}
	if (b0 == 5 && b2 == 2 && b3 == 1 && (b1 == 1 || b1 == 2 || b1 == 3)) {
		fp_info("this is %s of Goodix\n", b1 == 2 ? "GF3956 side type capacitance finger chip" :
			b1 == 1 ? "GF3988 back type capacitance finger chip" :
			"GF3976 side type capacitance finger chip");
		tran_fp_setup_goodix(d, b1 == 2 ? 3 : b1 == 1 ? 4 : 5);
		return FP_VENDOR_GOODIX;
	}
	if (b0 == 6 && b3 == 0x25) {
		fp_info("this is GF3636 side type capacitance finger chip of Goodix\n");
		tran_fp_setup_goodix(d, 6);
		return FP_VENDOR_GOODIX;
	}

	/* Sunwave / Fortsense */
	if (b7 == 0x93) {
		fp_info("this is normal capacity finger chip of Sunwave\n");
		tran_fp_setup_sunwave(d, false);
		return FP_VENDOR_SUNWAVE;
	}
	if (b7 == 0x95 || b7 == 0x97 ||
	    (b7 == 'F' && id[8] == 't' && id[9] == 'S' && id[10] == 's' && id[11] == 0x8e)) {
		fp_info("this is side capacity finger chip of Fortsense\n");
		tran_fp_setup_sunwave(d, true);
		return FP_VENDOR_FORTSENSE;
	}
	if ((b2 == 'S' && b3 == 'u' && b4 == 'n' && b5 == 'W') ||
	    (b4 == 0x82 && b5 == '3') ||
	    (b7 == 'S' && id[8] == 'u' && id[9] == 'n' && id[10] == 'W')) {
		fp_info("this is normal capacity finger chip of Sunwave\n");
		tran_fp_setup_sunwave(d, false);
		return FP_VENDOR_SUNWAVE;
	}

	/* Chipone */
	if ((u8)(b1 - 0x71) < 3) {
		tran_fp_setup_chipone(d, id);
		return FP_VENDOR_CHIPONE;
	}

	/* FPC: first byte 0x18, 0x19 or 0x1c */
	if (b0 <= 0x1c && ((1U << b0) & 0x13000000U)) {
		fp_info("this is finger chip of FPC\n");
		return tran_fp_setup_fpc(d) ? -1 : FP_VENDOR_FPC;
	}

	/* Focaltech */
	if (sv == 0x9362 || sv == 0x95a8 || sv == 0x9371) {
		fp_info("this is finger chip of FOCALTECH\n");
		tran_fp_setup_focaltech(d);
		return FP_VENDOR_FOCALTECH;
	}

	/* OXI */
	if (id32 == 0x5e) {
		fp_info("this is finger chip of OXI\n");
		tran_fp_setup_oxi(d);
		return FP_VENDOR_OXI;
	}

	switch (b3) {
	case 0x35: case 0x56: case 0x80: case 0x98: case 0x16:
		fp_info("this is finger chip of CDFINGER\n");
		tran_fp_setup_cdfinger(d, false);
		return FP_VENDOR_CDFINGER;
	case 0x64: case 0x86: case 0x88:
		fp_info("this is finger chip is FPS980SM\n");
		tran_fp_setup_cdfinger(d, true);
		return FP_VENDOR_CDFINGER;
	case 0x61: case 0x70: case 0x72:
		fp_info("this is finger chip of SILEAD\n");
		tran_fp_setup_silead(d, id);
		return FP_VENDOR_SILEAD;
	default:
		break;
	}

	/* Egis reports 0xaa in one of the first two id bytes */
	if (b0 == 0xaa || b1 == 0xaa) {
		fp_info("this is finger chip of EGIS\n");
		tran_fp_setup_egis(d);
		return FP_VENDOR_EGIS;
	}
	return FP_ID_UNKNOWN;
}

int tran_get_fp_sensor_chip_id(struct tran_fp_data *d)
{
	struct device_node *np = of_find_compatible_node(NULL, NULL, "tran_fp");
	fp_id_fn arr[TRAN_MAX_VENDOR_SPI] = {};
	int n = 0, i, vendor;
	u8 id[16];

	if (of_find_property(np, "sunwave", NULL))
		arr[n++] = sf_spi_transfer;
	if (vendor_in_dts(np, "chipone"))
		arr[n++] = cf_spi_transfer;
	if (vendor_in_dts(np, "cdfinger"))
		arr[n++] = cdf_spi_transfer;
	if (vendor_in_dts(np, "silead"))
		arr[n++] = sif_spi_transfer;
	if (vendor_in_dts(np, "focaltech"))
		arr[n++] = ftf_spi_transfer;
	if (vendor_in_dts(np, "fpc"))
		arr[n++] = ff_spi_transfer;
	if (vendor_in_dts(np, "goodix"))
		arr[n++] = gf_spi_transfer;
	if (vendor_in_dts(np, "oxi"))
		arr[n++] = of_spi_transfer;
	if (vendor_in_dts(np, "egis"))
		arr[n++] = egf_spi_transfer;

	if (!n) {
		fp_err("the finger chip type has error!\n");
		return -1;
	}

	for (i = 0; i < n; i++) {
		memset(id, 0, sizeof(id));
		arr[i](id);
		vendor = tran_fp_classify(d, id);
		if (vendor >= 0) {
			g_fp_name_flg = vendor;
			return 0;
		}
		fp_info("round_times = %d, ready for the next round!\n", i + 1);
	}

	fp_err("the finger chip type has error!\n");
	return -1;
}
