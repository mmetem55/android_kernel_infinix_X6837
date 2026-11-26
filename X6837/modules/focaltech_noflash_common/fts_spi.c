// SPDX-License-Identifier: GPL-2.0
/*
 * fts_spi.c -- FocalTech SPI bus layer
 *
 * Frame format (verified against the binary):
 *   write: [cmd][0x00][(n-1) >> 8][(n-1) & 0xff][3 dummy][payload n-1 bytes]
 *   read : [cmd][0xA0][len >> 8][len & 0xff] .. rx: data at offset 7, CRC16 (poly 0x8408, init 0xFFFF) after it
 *   rx[3] & 0xA0 != 0 means the slave was not ready -> retry (3x, 150 us apart).
 */
#include "focaltech_core.h"

#define FTS_SPI_DUMMY	3

static u16 fts_crc16(const u8 *p, u32 len)
{
	u16 crc = 0xffff;
	u32 i;
	int b;

	for (i = 0; i < len; i++) {
		crc ^= p[i];
		for (b = 0; b < 8; b++)
			crc = (crc & 1) ? (crc >> 1) ^ 0x8408 : crc >> 1;
	}
	return crc;
}

static int fts_spi_transfer(u32 len)
{
	struct spi_transfer xfer = {
		.tx_buf = fts_data->bus_tx_buf,
		.rx_buf = fts_data->bus_rx_buf,
		.len = len,
	};
	struct spi_message msg;
	int ret;

	spi_message_init(&msg);
	spi_message_add_tail(&xfer, &msg);
	ret = spi_sync(fts_data->spi, &msg);
	if (ret)
		FTS_ERROR("spi_sync fail,ret:%d", ret);
	return ret;
}

int fts_write(u8 *writebuf, u32 writelen)
{
	u32 total, n;
	int ret = 0, retry;

	if (!writebuf || !writelen) {
		FTS_ERROR("writebuf/len is invalid");
		return -EINVAL;
	}
	n = writelen - 1;
	total = writelen + FTS_SPI_DUMMY + 6;
	if (total > FTS_BUS_BUF_SIZE) {
		FTS_ERROR("txlen(%d) is invalid", total);
		return -ENOMEM;
	}

	mutex_lock(&fts_data->bus_lock);
	for (retry = 0; retry < 3; retry++) {
		memset(fts_data->bus_tx_buf, 0, FTS_BUS_BUF_SIZE);
		memset(fts_data->bus_rx_buf, 0, FTS_BUS_BUF_SIZE);
		fts_data->bus_tx_buf[0] = writebuf[0];
		fts_data->bus_tx_buf[1] = 0;
		fts_data->bus_tx_buf[2] = n >> 8;
		fts_data->bus_tx_buf[3] = n & 0xff;
		if (n)
			memcpy(fts_data->bus_tx_buf + 4 + FTS_SPI_DUMMY, writebuf + 1, n);

		ret = fts_spi_transfer(total);
		if (!ret && !(fts_data->bus_rx_buf[3] & 0xa0)) {
			ret = 0;
			goto out;
		}
		FTS_INFO("data write(addr:%x),status:%x,retry:%d,ret:%d", writebuf[0],
			 fts_data->bus_rx_buf[3], retry, ret);
		udelay(150);
	}
	FTS_ERROR("data write(addr:%x) fail,status:%x,ret:%d", writebuf[0], fts_data->bus_rx_buf[3], -EIO);
	ret = -EIO;
out:
	udelay(150);
	mutex_unlock(&fts_data->bus_lock);
	return ret;
}

int fts_write_reg(u8 addr, u8 value)
{
	u8 buf[2] = { addr, value };

	return fts_write(buf, 2);
}

int fts_read(u8 *cmd, u32 cmdlen, u8 *data, u32 datalen)
{
	u32 total = datalen + FTS_SPI_DUMMY + 6;
	int ret = -EIO, retry;

	if (!cmd || !cmdlen || !data || !datalen) {
		FTS_ERROR("cmd/cmdlen/data/datalen is invalid");
		return -EINVAL;
	}
	if (total > FTS_BUS_BUF_SIZE) {
		FTS_ERROR("rxlen(%d) is invalid", total);
		return -ENOMEM;
	}

	mutex_lock(&fts_data->bus_lock);
	for (retry = 0; retry < 3; retry++) {
		const u8 *d = fts_data->bus_rx_buf + 4 + FTS_SPI_DUMMY;

		memset(fts_data->bus_tx_buf, 0, FTS_BUS_BUF_SIZE);
		memset(fts_data->bus_rx_buf, 0, FTS_BUS_BUF_SIZE);
		fts_data->bus_tx_buf[0] = cmd[0];
		fts_data->bus_tx_buf[1] = 0xa0;
		fts_data->bus_tx_buf[2] = datalen >> 8;
		fts_data->bus_tx_buf[3] = datalen & 0xff;

		ret = fts_spi_transfer(total);
		if (!ret && !(fts_data->bus_rx_buf[3] & 0xa0)) {
			memcpy(data, d, datalen);
			if ((u16)((d[datalen + 1] << 8) | d[datalen]) == fts_crc16(d, datalen)) {
				ret = 0;
				goto out;
			}
			FTS_INFO("data read(addr:%x) crc abnormal,retry:%d", cmd[0], retry);
			ret = -EIO;
		} else {
			FTS_INFO("data read(addr:%x) status:%x,retry:%d,ret:%d", cmd[0],
				 fts_data->bus_rx_buf[3], retry, ret);
		}
		udelay(150);
	}
	FTS_ERROR("data read(addr:%x) crc abnormal,status:%x,ret:%d", cmd[0], fts_data->bus_rx_buf[3], ret);
out:
	udelay(150);
	mutex_unlock(&fts_data->bus_lock);
	return ret;
}

int fts_read_reg(u8 addr, u8 *value)
{
	return fts_read(&addr, 1, value, 1);
}

/* spi mode / bits / speed of the device: {mode, bits_per_word, pad, speed(le32)} */
int fts_bus_configure(struct fts_ts_data *ts_data)
{
	struct spi_device *spi = ts_data->spi;
	int ret;

	spi->mode = 0;
	spi->bits_per_word = 8;
	spi->max_speed_hz = 6000000;
	FTS_INFO("spi,mode=%d,bits=%d,speed=%d", spi->mode, spi->bits_per_word, spi->max_speed_hz);
	ret = spi_setup(spi);
	if (ret < 0)
		FTS_ERROR("spi setup fail,ret:%d", ret);
	return ret;
}

static const struct of_device_id fts_dt_match[] = {
	{ .compatible = "focaltech,fts", },
	{ },
};
MODULE_DEVICE_TABLE(of, fts_dt_match);

static const struct spi_device_id fts_spi_id[] = {
	{ "mtk-tpd", 0 },
	{ },
};

struct spi_driver fts_ts_spi_driver = {
	.probe = fts_ts_probe,
	.remove = fts_ts_remove,
	.id_table = fts_spi_id,
	.driver = {
		.name = "mtk-tpd",
		.owner = THIS_MODULE,
		.of_match_table = fts_dt_match,
	},
};

int fts_spi_driver_init(void)
{
	int ret;

	FTS_DEBUG("Enter");
	ret = spi_register_driver(&fts_ts_spi_driver);
	if (ret != 0)
		FTS_ERROR("Focaltech touch screen driver init failed!");
	FTS_DEBUG("Exit(%d)", __LINE__);
	return ret;
}
