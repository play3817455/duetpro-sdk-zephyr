/*
 * Copyright (c) 2025 Croxel Inc.
 * Copyright (c) 2025 CogniPilot Foundation
 *
 * SPDX-License-Identifier: Apache-2.0
 */

#ifndef ZEPHYR_DRIVERS_SENSOR_FT3438_DECODER_H_
#define ZEPHYR_DRIVERS_SENSOR_FT3438_DECODER_H_

#include <stdint.h>
#include <zephyr/drivers/sensor.h>
#include "zephyr/input/ft3438.h"
#include "ft3438_reg.h"

struct ft3438_encoded_data {
	struct {
		uint64_t timestamp;
		uint8_t channels : 3;
		struct {
			bool drdy : 1;
			bool motion : 1;
		} events;
	} header;
	union {
		uint8_t buf[FT3438_I2C_STD_SIZE];
		struct {
			uint8_t debug;
			uint8_t button;
			uint8_t points;
			struct ft3438_finger_data ft3438_finger_data[FT3438_MAX_POINTS];
		} __attribute__((__packed__));
	};
};

int ft3438_encode(const struct device *dev,
		   const struct sensor_chan_spec *const channels,
		   size_t num_channels,
		   uint8_t *buf);

uint8_t ft3438_encode_channel(enum sensor_channel chan);

int ft3438_get_decoder(const struct device *dev,
			const struct sensor_decoder_api **decoder);

#endif /* ZEPHYR_DRIVERS_SENSOR_FT3438_DECODER_H_ */
