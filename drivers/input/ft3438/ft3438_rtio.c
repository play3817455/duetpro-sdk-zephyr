/*
 * Copyright (c) 2024 Analog Devices Inc.
 *
 * SPDX-License-Identifier: Apache-2.0
 */

#include <zephyr/rtio/work.h>
#include <zephyr/logging/log.h>
#include <zephyr/drivers/sensor.h>

#include "zephyr/input/ft3438.h"
#include "ft3438_decoder.h"
#include "ft3438_reg.h"

LOG_MODULE_DECLARE(ft3438, CONFIG_FT3438_LOG_LEVEL);

static void ft3438_complete_result(struct rtio *ctx, const struct rtio_sqe *sqe, void *arg)
{
	struct rtio_iodev_sqe *iodev_sqe = (struct rtio_iodev_sqe *)sqe->userdata;
	struct rtio_cqe *cqe;
	int err = 0;

	do {
		cqe = rtio_cqe_consume(ctx);
		if (cqe != NULL) {
			err = cqe->result;
			rtio_cqe_release(ctx, cqe);
		}
	} while (cqe != NULL);
	if (err) {
		rtio_iodev_sqe_err(iodev_sqe, err);
	} else {
		rtio_iodev_sqe_ok(iodev_sqe, 0);
	}
	LOG_DBG("submit_fetch completed");
}

static void ft3438_submit_one_shot(const struct device *dev, struct rtio_iodev_sqe *iodev_sqe)
{
	const struct sensor_read_config *cfg = iodev_sqe->sqe.iodev->data;
	const struct sensor_chan_spec *const channels = cfg->channels;
	struct ft3438_data *data = dev->data;
	const size_t num_channels = cfg->count;
	uint32_t min_buf_len = sizeof(struct ft3438_encoded_data);
	int err;
	uint8_t *buf;
	uint32_t buf_len;
	struct ft3438_encoded_data *edata;

	err = rtio_sqe_rx_buf(iodev_sqe, min_buf_len, min_buf_len, &buf, &buf_len);
	if (err) {
		LOG_ERR("Failed to get a read buffer of size %u bytes", min_buf_len);
		rtio_iodev_sqe_err(iodev_sqe, err);
		return;
	}

	edata = (struct ft3438_encoded_data *)buf;

	err = ft3438_encode(dev, channels, num_channels, buf);
	if (err != 0) {
		LOG_ERR("Failed to encode sensor data");
		rtio_iodev_sqe_err(iodev_sqe, err);
		return;
	}

	struct rtio_sqe *write_sqe = rtio_sqe_acquire(data->rtio.ctx);
	struct rtio_sqe *read_sqe = rtio_sqe_acquire(data->rtio.ctx);
	struct rtio_sqe *complete_sqe = rtio_sqe_acquire(data->rtio.ctx);

	if (!write_sqe || !read_sqe | !complete_sqe) {
		LOG_ERR("Failed to acquire RTIO SQEs");
		rtio_iodev_sqe_err(iodev_sqe, -ENOMEM);
		return;
	}

	uint8_t val = REG_DEBUG;
	rtio_sqe_prep_tiny_write(write_sqe, data->rtio.iodev, RTIO_PRIO_HIGH, &val, 1, NULL);
	write_sqe->flags |= RTIO_SQE_TRANSACTION;

	rtio_sqe_prep_read(read_sqe, data->rtio.iodev, RTIO_PRIO_HIGH, edata->buf, sizeof(edata->buf), NULL);
	read_sqe->flags |= RTIO_SQE_CHAINED;

	read_sqe->iodev_flags |= RTIO_IODEV_I2C_STOP | RTIO_IODEV_I2C_RESTART;

	rtio_sqe_prep_callback_no_cqe(complete_sqe, ft3438_complete_result, (void *)dev, iodev_sqe);

	rtio_submit(data->rtio.ctx, 0);
}

void ft3438_submit(const struct device *dev, struct rtio_iodev_sqe *iodev_sqe)
{
	const struct sensor_read_config *cfg =
			(const struct sensor_read_config *) iodev_sqe->sqe.iodev->data;

	if (!cfg->is_streaming) {
		ft3438_submit_one_shot(dev, iodev_sqe);
	} else if (IS_ENABLED(CONFIG_FT3438_STREAM)) {
		// ft3438_submit_stream(dev, iodev_sqe);
	} else {
		rtio_iodev_sqe_err(iodev_sqe, -ENOTSUP);
	}
}
