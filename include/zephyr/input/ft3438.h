/*
 * Copyright (c) 2019 Nordic Semiconductor ASA
 *
 * SPDX-License-Identifier: LicenseRef-Nordic-5-Clause
 */

#ifndef ZEPHYR_INCLUDE_FT3438_H_
#define ZEPHYR_INCLUDE_FT3438_H_

/**
 * @file ft3438.h
 *
 * @brief Header file for the ft3438 driver.
 */

#include <zephyr/drivers/sensor.h>
#include <zephyr/drivers/gpio.h>
#include <zephyr/drivers/i2c.h>

#include "hid_report_touchpad.h"

#ifdef __cplusplus
extern "C" {
#endif

/**
 * @defgroup ft3438 FT3438 motion sensor driver
 * @{
 * @brief FT3438 motion sensor driver.
 */

/** @brief Sensor specific attributes of FT3438. */
enum ft3438_attribute {
	/** Sensor CPI for both X and Y axes. */
	FT3438_ATTR_CPI = SENSOR_ATTR_PRIV_START,

	/** Enable or disable sleep modes. */
	FT3438_ATTR_SLEEP_ENABLE,

	/** Entering time from Run mode to Sleep1 mode [ms]. */
	FT3438_ATTR_SLEEP1_TIMEOUT,

	/** Entering time from Run mode to Sleep2 mode [ms]. */
	FT3438_ATTR_SLEEP2_TIMEOUT,

	/** Entering time from Run mode to Sleep3 mode [ms]. */
	FT3438_ATTR_SLEEP3_TIMEOUT,

	/** Sampling frequency time during Sleep1 mode [ms]. */
	FT3438_ATTR_SLEEP1_SAMPLE_TIME,

	/** Sampling frequency time during Sleep2 mode [ms]. */
	FT3438_ATTR_SLEEP2_SAMPLE_TIME,

	/** Sampling frequency time during Sleep3 mode [ms]. */
	FT3438_ATTR_SLEEP3_SAMPLE_TIME,

	FT3438_ATTR_DFU,
	FT3438_ATTR_DFU_PRE,
	FT3438_ATTR_PMOD,
	FT3438_ATTR_EZTOOL,
};

#define FT3438_APP_BIN_SIZE 67584

#define FT3438_DEBUG_SIZE  1
#define FT3438_BUTTON_SIZE 1
#define FT3438_POINTS_SIZE 1
#define FT3438_FINGER_SIZE 6
#define FT3438_MAX_POINTS  5
// #define FT3438_I2C_STD_SIZE 33
#define FT3438_I2C_STD_SIZE                                                                        \
	(FT3438_DEBUG_SIZE + FT3438_BUTTON_SIZE + FT3438_POINTS_SIZE +                             \
	 FT3438_FINGER_SIZE * FT3438_MAX_POINTS)

#define FT3438_PRESSURE_INVALID 0xffU
#define FT3438_AREA_INVALID 0xffU
#define FT3438_PRESSURE_MIN 0U
#define FT3438_PRESSURE_MAX 0x1ffU
#define FT3438_HID_REPORT_SIZE  63
/**
 * @}
 */


/** FT3438 configuration (DT). */
struct ft3438_config {
	/** I2C bus. */
	struct i2c_dt_spec bus;
	struct gpio_dt_spec reset_gpio;
#ifdef CONFIG_FT3438_INTERRUPT
	/** Interrupt GPIO information. */
	struct gpio_dt_spec int_gpio;
#endif
};

enum ft3438_state {
	FT3438_TIP_PRESS_DOWN = 0U,
	FT3438_TIP_LIFT_UP,
	FT3438_TIP_STAY,
	FT3438_TIP_UNKNOWN,
};

struct ft3438_finger_data {
	uint8_t xh: 4;
	uint8_t unknow: 2;
	uint8_t status: 2;
	uint8_t xl;
	uint8_t yh: 4;
	uint8_t id: 4;
	uint8_t yl;
	uint8_t pressure;
	uint8_t area;
} __attribute__((__packed__));

// encode data
struct ft3438_i2c_std_data {
	uint8_t debug;
	uint8_t button;
	uint8_t points;
	struct ft3438_finger_data ft3438_finger_data[FT3438_MAX_POINTS];
} __attribute__((__packed__));

/** FT3438 data. */
struct ft3438_data {
	struct {
		struct rtio_iodev *iodev;
		struct rtio *ctx;
	} rtio;
	/** Device pointer. */
	const struct device *dev;
	/** Work queue (for deferred read). */
	struct k_work work;
#ifdef CONFIG_FT3438_INTERRUPT
	/** Interrupt GPIO callback. */
	struct gpio_callback int_gpio_cb;
#else
	/** Timer (polling mode). */
	struct k_timer timer;
#endif

	struct ft3438_i2c_std_data ft3438_raw_data;

	/** Initialization flag to prevent access before ready. */
	bool initialized;

	struct k_spinlock lock;
	sensor_trigger_handler_t data_ready_handler;
	bool ready;
};

struct ft3438_dfu_header {
	int offset;
	int size;
	const uint8_t *data;
};

#ifdef CONFIG_SENSOR_ASYNC_API
void ft3438_submit(const struct device *dev, struct rtio_iodev_sqe *iodev_sqe);
int ft3438_get_decoder(const struct device *dev, const struct sensor_decoder_api **decoder);
#endif /* CONFIG_SENSOR_ASYNC_API */

/**
 * @brief Set power off flag and configure wakeup sense for system off mode
 *
 * This function should be called when entering system off mode. It sets an atomic
 * flag to indicate the system is entering power off mode, which allows the interrupt
 * handler to detect and handle interrupts during the power off sequence by rebooting
 * instead of processing normally. It also configures GPIO wakeup sense for system off.
 *
 * Reference: NCS v3.1.1 buttons.c implementation
 *
 * @param dev Pointer to the ft3438 device
 * @return 0 on success, negative error code on failure
 */
int ft3438_set_power_off_flag(const struct device *dev, bool power_off);

/**
 * @brief Clear power off flag on wakeup
 *
 * This function should be called when the system wakes up from system off mode.
 * It clears the atomic flag that was set when entering system off mode.
 *
 * @param dev Pointer to the ft3438 device
 * @return 0 on success
 */
int ft3438_clear_power_off_flag(const struct device *dev);

/**
 * @brief Get firmware version of the FT3438 device
 *
 * This function retrieves the firmware version of the FT3438 device.
 *
 * @return Firmware version as an integer, or negative error code on failure
 */
//uint8_t ft3438_get_fw_version(const struct device *dev);

/**
 * @brief Get firmware version of the FT3438 device for test mode
 *
 * This function retrieves the firmware version of the FT3438 device for test mode.
 *
 * @return Firmware version as an integer, or negative error code on failure
 */
uint16_t ft3438_get_fw_version_test(void);

/**
 * @brief Get chip ID of the FT3438 device
 *
 * This function retrieves the chip ID of the FT3438 device.
 *
 * @return Chip ID as an integer, or negative error code on failure
 */
uint16_t ft3438_get_chip_id(void);

#ifdef __cplusplus
}
#endif

#endif /* ZEPHYR_INCLUDE_FT3438_H_ */
