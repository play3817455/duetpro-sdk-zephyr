/**
 * SPDX-FileCopyrightText: Copyright Dachtire <Dachtire@gmail.com>
 *
 * SPDX-License-Identifier: Apache-2.0
 */

#define DT_DRV_COMPAT richtek_rt9426a

#include "rt9426a.h"

#include <zephyr/kernel.h>
#include <zephyr/drivers/fuel_gauge.h>
#include <zephyr/drivers/i2c.h>
#include <zephyr/drivers/gpio.h>
#include <zephyr/logging/log.h>
#include <zephyr/sys/byteorder.h>
#include <errno.h>

LOG_MODULE_REGISTER(rt9426a, CONFIG_FUEL_GAUGE_LOG_LEVEL);

#define RT9426A_EXT_PAGE_SIZE 16
#define RT9426A_OCV_PAGE_SIZE 10

#define INT_ENABLE_DELAY K_MSEC(100)

// #define RT9426A_PASS        (0)
#define RT9426A_FAIL (-1)

#define RT9426A_OPCFG1_PAGE            1
#define RT9426A_OPCFG1_ADDR            RT9426A_EXTENDED_SWINDOW1
#define RT9426A_OPCFG1_TEMP_PFC_OFFSET 12
#define RT9426A_OPCFG1_TEMP_PFC        GENMASK(13, 12)
#define RT9426A_OPCFG2_SC_EN_OFFSET    9
#define RT9426A_OPCFG2_SC_EN           BIT(9)
#define RT9426A_FLAG2_USR_OCV_TBL      BIT(11)
#define RT9426A_FLAG2_RDY_MSK          BIT(7)
#define RT9426A_FLAG3_RI_MSK           BIT(8)
#define RT9426A_FLAG3_BSC_ACS_MSK      BIT(0)

#define RT9426A_CMD_TOTAL_CHKSUM   (0x9A12)
#define RT9426A_CMD_UNSEAL         (0x12345678)
#define RT9426A_CMD_OCV_READ       (0xCA00)
#define RT9426A_CMD_OCV_WRITE      (0xCB00)
#define RT9426A_CMD_EXT_READ       (0x6500)
#define RT9426A_CMD_EXT_WRITE      (0x6550)
#define RT9426A_CMD_QS             (0x4000)
#define RT9426A_CMD_SEAL           (0x0020)
#define RT9426A_CMD_SHUTDOWN_ENTER 0x64AA
#define RT9426A_CMD_SHUTDOWN_EXIT  0x6400
#define RT9426A_CMD_SLEEP_ENTER    0x74AA
#define RT9426A_CMD_SLEEP_EXIT     0x7400

#define RT9426A_DELAY_MS_TOTAL_CHKSUM 10
#define RT9426A_DELAY_MS_QS           5

/* first byte is the length of the data received from the block access and the next two bytes are
 * the cmd.
 */
#define RT9426A_MAC_META_DATA_LEN 3

#define RT9426A_LEN_BYTE      1
#define RT9426A_LEN_HALF_WORD 2
// #define RT9426A_LEN_WORD      4

/* Bit 14 of Operational status (0x54) is XCHG (charging disabled) */
#define RT9426A_OPERATION_STATUS_XCHG_BIT 14

#define RT9426A_EXTREG_SIZE      (224)
// RT9426 Slave address 8-bit value is 0xAA, 7-bit is 0x55
// #define RT9426A_SLAVE_ADDR                 (0xAA)
#define RT9426A_DEVICE_ID        (0x426A)
#define RT9426A_WB_EXTEND_MASK   (0x5AB0)
#define RT9426A_WB_BCGAIN_BIT    (0x0001)
#define RT9426A_WB_CALI_BIT      (0x0002)
#define CC_THRESHOLD             (500)
#define RT9426_FC_ITH_CHG_LOW_CC (0x13)
#define RT9426A_GAUGE_BUSY_MASK  (0x0008)

static const struct RT9426A_OPCFG1_REG rt9426a_opcfg1_reg = {
	.TEMP_PFC = RT9426A_OPCFG1_TEMP_PFC_LOW_NTC_HIGH_EXTERNAL,
	.RESERVED = 4,
	.RS_SEL = 2,
};

// clang-format off
static const uint8_t RT9426A_EXT_DATA[RT9426A_EXTREG_SIZE] = {
	0x80, 0x80, 0x46, 0x79, 0xA7, 0xBB, 0x58, 0x02, 0xAA, 0x85, 0x5F, 0x40, 0x88, 0x80, 0x00, 0x00,
	0x80, 0x34, 0x41, 0xb6, 0xFB, 0x3E, 0x00, 0x20, 0xFF, 0x0A, 0x1D, 0x32, 0x12, 0x03, 0x0A, 0x14,
	0x00, 0x80, 0x00, 0x02, 0x00, 0x02, 0x00, 0x40, 0x00, 0x40, 0x66, 0x03, 0x66, 0x03, 0x04, 0xF4,
	0x64, 0x00, 0x5F, 0x0B, 0x64, 0x00, 0x5F, 0x0B, 0xFF, 0x00, 0x00, 0x14, 0x00, 0x00, 0x0A, 0xB7,
	0x15, 0x0E, 0x48, 0x44, 0x70, 0x0E, 0x05, 0x41, 0x19, 0x05, 0xB5, 0x12, 0x23, 0x32, 0x0A, 0x00,
	0x13, 0x88, 0x24, 0x82, 0x77, 0xAD, 0x04, 0x73, 0x12, 0xA3, 0x52, 0x68, 0x57, 0x64, 0x11, 0x06,
	0x13, 0x0A, 0x03, 0x03, 0x03, 0x03, 0x02, 0x02, 0x01, 0x01, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00,
	0xFF, 0xE8, 0xE8, 0xE8, 0xE6, 0xE6, 0xE1, 0xDB, 0xE8, 0xE8, 0xE8, 0xE0, 0xE0, 0xC1, 0xA1, 0x00,
	0x76, 0x02, 0xE0, 0x48, 0x14, 0x09, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x37, 0x73,
	0x2D, 0x19, 0x05, 0xFB, 0x00, 0x00, 0xB9, 0x36, 0x96, 0x33, 0x0F, 0x07, 0x0A, 0x05, 0x0B, 0xA9,
	0x32, 0x32, 0x88, 0x88, 0x32, 0x32, 0x88, 0x88, 0x32, 0x32, 0x88, 0x88, 0x32, 0x32, 0x88, 0x88,
	0x32, 0x32, 0x88, 0x88, 0x32, 0x32, 0x88, 0x88, 0x32, 0x32, 0x88, 0x88, 0x32, 0x32, 0x88, 0x88,
	0x32, 0x32, 0x88, 0x88, 0x32, 0x32, 0x88, 0x88, 0x32, 0x32, 0x88, 0x88, 0x32, 0x32, 0x88, 0x88,
	0x32, 0x32, 0x88, 0x88, 0x32, 0x32, 0x88, 0x88, 0x32, 0x32, 0x88, 0x88, 0x32, 0x32, 0x88, 0x88};

static const uint16_t RT9426A_USR_OCV_TABLE[80] = {
	0x0013, 0x4EC0, 0x5500, 0x5900, 0x5BB3, 0x5C13, 0x5CD3, 0x5E06,
	0x5EC0, 0x5F2D, 0x5FAD, 0x6026, 0x60E6, 0x6273, 0x636D, 0x643A,
	0x659A, 0x6660, 0x67C0, 0x706D, 0x1900, 0x0400, 0x0214, 0x0065,
	0x0031, 0x0040, 0x0017, 0x001A, 0x002F, 0x0042, 0x006E, 0x004F,
	0x003D, 0x0054, 0x00A8, 0x0058, 0x0066, 0x0378, 0x0013, 0xFF80,
	0x0000, 0x0200, 0x049A, 0x0680, 0x0E4D, 0x17E6, 0x281A, 0x309A,
	0x3600, 0x39B3, 0x3D33, 0x474D, 0x4F80, 0x5466, 0x589A, 0x5D1A,
	0x6400, 0x6900, 0x000A, 0x0040, 0x007B, 0x0289, 0x0533, 0x0400,
	0x0B2C, 0x0A00, 0x0566, 0x03E5, 0x0255, 0x0342, 0x0435, 0x0310,
	0x0187, 0x02E7, 0x0282, 0x004A, 0xB2E6, 0x0000, 0x0000, 0x0000};
// clang-format on

uint16_t PAGE_CHKSUM[14] = {0};
// uint16_t rt9426a_update_info[16] = {0};
uint16_t total_chksum_target;
uint8_t extend_table[RT9426A_EXTREG_SIZE];

struct rt9426a_config {
	struct i2c_dt_spec i2c;
	struct gpio_dt_spec int_gpio;
};

enum async_init_step {
	// ASYNC_INIT_STEP_POWER_UP,
	ASYNC_INIT_STEP_VERIFY_FLAG,
	ASYNC_INIT_STEP_VERIFY_ID,
	ASYNC_INIT_STEP_GET_USER_CHECKSUM,
	ASYNC_INIT_STEP_CONFIGURE_START,
	ASYNC_INIT_STEP_CONFIGURE_STOP,

	ASYNC_INIT_STEP_COUNT
};

struct rt9426a_data {
	const struct device *dev;
	uint16_t version;
	struct gpio_callback gpio_cb;
	struct k_work int_routine_work;
	struct k_work_delayable int_enable_work;
	fuel_gauge_status_notifier_t fuel_gauge_status_notifier;

	struct k_work_delayable init_work;
	enum async_init_step async_init_step;
	int err;
	bool ready;
	volatile bool re_init;
	uint16_t ocv_checksum;
};

static const int32_t async_init_delay[ASYNC_INIT_STEP_COUNT] = {
	// [ASYNC_INIT_STEP_POWER_UP]  = 1,
	[ASYNC_INIT_STEP_VERIFY_FLAG] = 0,
	[ASYNC_INIT_STEP_VERIFY_ID] = 0,
	[ASYNC_INIT_STEP_GET_USER_CHECKSUM] = 0,
	[ASYNC_INIT_STEP_CONFIGURE_START] = RT9426A_DELAY_MS_TOTAL_CHKSUM,
	[ASYNC_INIT_STEP_CONFIGURE_STOP] = RT9426A_DELAY_MS_TOTAL_CHKSUM,
};

// static int paw3212_async_init_power_up(const struct device *dev);

static int rt9426a_verify_flag(const struct device *dev);
static int rt9426a_verify_id(const struct device *dev);
static int rt9426a_get_user_checksum(const struct device *dev);
static int rt9426a_async_init_configure_start(const struct device *dev);
static int rt9426a_async_init_configure_stop(const struct device *dev);

static int (*const async_init_fn[ASYNC_INIT_STEP_COUNT])(const struct device *dev) = {
	// [ASYNC_INIT_STEP_POWER_UP]  = paw3212_async_init_power_up,
	[ASYNC_INIT_STEP_VERIFY_FLAG] = rt9426a_verify_flag,
	[ASYNC_INIT_STEP_VERIFY_ID] = rt9426a_verify_id,
	[ASYNC_INIT_STEP_GET_USER_CHECKSUM] = rt9426a_get_user_checksum,
	[ASYNC_INIT_STEP_CONFIGURE_START] = rt9426a_async_init_configure_start,
	[ASYNC_INIT_STEP_CONFIGURE_STOP] = rt9426a_async_init_configure_stop,
};

static int rt9426a_i2c_read(const struct device *dev, uint8_t reg_addr, uint8_t *value, size_t len)
{
	const struct rt9426a_config *cfg = dev->config;
	int ret = i2c_burst_read_dt(&cfg->i2c, reg_addr, value, len);
	if (unlikely(ret)) {
		LOG_ERR("i2c_burst_read_dt failed for address %d: %d", reg_addr, ret);
	}
	return ret;
}

static int rt9426a_i2c_write(const struct device *dev, uint8_t reg_addr, uint8_t *value, size_t len)
{
	const struct rt9426a_config *cfg = dev->config;
	uint8_t tx_buf[3] = {reg_addr};
	memcpy(tx_buf + 1, value, 2);
	int ret = i2c_write_dt(&cfg->i2c, tx_buf, 3);
	if (unlikely(ret)) {
		LOG_ERR("i2c_burst_write_dt failed for address %d: %d", reg_addr, ret);
	}
	return ret;
}

static int rt9426a_ext_access_unseal(const struct device *dev)
{
	int ret;
	uint16_t regval;

	regval = RT9426A_CMD_UNSEAL & 0xFFFF;
	rt9426a_i2c_write(dev, RT9426A_CONTROL, (uint8_t *)&regval, RT9426A_LEN_HALF_WORD);
	regval = RT9426A_CMD_UNSEAL >> 16;
	rt9426a_i2c_write(dev, RT9426A_CONTROL, (uint8_t *)&regval, RT9426A_LEN_HALF_WORD);

	regval = 0;
	rt9426a_i2c_write(dev, RT9426A_DUMMY, (uint8_t *)&regval, RT9426A_LEN_HALF_WORD);

	rt9426a_i2c_read(dev, RT9426A_FLAG3, (uint8_t *)&regval, RT9426A_LEN_HALF_WORD);
	if (regval & RT9426A_FLAG3_BSC_ACS_MSK) {
		LOG_DBG("Unseal Pass");
		ret = false;
	} else {
		LOG_ERR("Unseal Fail");
		ret = RT9426A_FAIL;
	}

	return ret;
}

static int rt9426a_ext_access_seal(const struct device *dev)
{
	uint16_t val;
	val = RT9426A_CMD_SEAL;
	rt9426a_i2c_write(dev, RT9426A_CONTROL, (uint8_t *)&val, RT9426A_LEN_HALF_WORD);
	val = 0;
	rt9426a_i2c_write(dev, RT9426A_DUMMY, (uint8_t *)&val, RT9426A_LEN_HALF_WORD);
	k_msleep(1);

	rt9426a_i2c_read(dev, RT9426A_FLAG3, (uint8_t *)&val, RT9426A_LEN_HALF_WORD);
	if (val & RT9426A_FLAG3_BSC_ACS_MSK) {
		LOG_ERR("Seal Fail");
		return RT9426A_FAIL;
	} else {
		LOG_DBG("Seal Pass");
		return false;
	}
}

static int rt9426a_flag3_ri_clear(const struct device *dev)
{
	uint16_t regval;
	int ret;
	ret = rt9426a_i2c_read(dev, RT9426A_FLAG3, (uint8_t *)&regval, RT9426A_LEN_HALF_WORD);
	regval = (regval & (~RT9426A_FLAG3_RI_MSK));
	ret = rt9426a_i2c_write(dev, RT9426A_FLAG3, (uint8_t *)&regval, RT9426A_LEN_HALF_WORD);
	regval = 0;
	ret = rt9426a_i2c_write(dev, RT9426A_DUMMY, (uint8_t *)&regval, RT9426A_LEN_HALF_WORD);
	return ret;
}

void rt9426a_ext_cmd_write(const struct device *dev, uint8_t page)
{
	__ASSERT_NO_MSG(page < RT9426A_EXT_PAGE_SIZE);

	uint16_t wt_data;
	wt_data = RT9426A_CMD_EXT_WRITE | page;
	rt9426a_i2c_write(dev, RT9426A_EXTENDED_CONTROL, (uint8_t *)&wt_data,
			  RT9426A_LEN_HALF_WORD);
	// k_msleep(2);
}

void rt9426a_ext_cmd_read(const struct device *dev, uint8_t page)
{
	__ASSERT_NO_MSG(page < RT9426A_EXT_PAGE_SIZE);

	uint16_t wt_data, regval;
	wt_data = RT9426A_CMD_EXT_READ | page;
	rt9426a_i2c_write(dev, RT9426A_EXTENDED_CONTROL, (uint8_t *)&wt_data,
			  RT9426A_LEN_HALF_WORD);
	// k_msleep(5);

	rt9426a_i2c_read(dev, RT9426A_EXTENDED_SWINDOW1, (uint8_t *)&regval, RT9426A_LEN_HALF_WORD);
	if (regval == 0xFFFF) {
		LOG_ERR("EXT REG READ fail page: %d", page);
	}
}

static void rt9426a_ocv_table_cmd_write(const struct device *dev, uint8_t page)
{
	__ASSERT_NO_MSG(page < RT9426A_OCV_PAGE_SIZE);

	// LOG_DBG("page: %d", page);
	uint16_t wt_data = RT9426A_CMD_OCV_WRITE | page;
	rt9426a_i2c_write(dev, RT9426A_EXTENDED_CONTROL, (uint8_t *)&wt_data,
			  RT9426A_LEN_HALF_WORD);
	// k_msleep(2);
}

static void rt9426a_ocv_table_cmd_read(const struct device *dev, uint8_t page)
{
	__ASSERT_NO_MSG(page < RT9426A_OCV_PAGE_SIZE);

	// LOG_DBG("page: %d", page);
	uint16_t regval;
	regval = RT9426A_CMD_OCV_READ | page;
	rt9426a_i2c_write(dev, RT9426A_EXTENDED_CONTROL, (uint8_t *)&regval, RT9426A_LEN_HALF_WORD);
	// k_msleep(5);
	rt9426a_i2c_read(dev, RT9426A_EXTENDED_SWINDOW1, (uint8_t *)&regval, RT9426A_LEN_HALF_WORD);
	if (unlikely(regval == 0xFFFF)) {
		LOG_ERR("Read Ocv Table page fail: %d", page);
	}
}

void RT9426A_Write_Back_Data_Check(const struct device *dev, uint8_t *ext_data)
{
	LOG_DBG("RT9426A_Write_Back_Data_Check");
	uint16_t regval, read_bcgain, curr_cali_para, volt_cali_para;
	int ret;
	rt9426a_i2c_read(dev, RT9426A_REG_RSVD0x7E, (uint8_t *)&regval, RT9426A_LEN_HALF_WORD);
	if ((regval & 0xFFF0) == RT9426A_WB_EXTEND_MASK) {
		ret = rt9426a_ext_access_unseal(dev);
		if (!ret) {
			if (regval & RT9426A_WB_BCGAIN_BIT) {
				rt9426a_ext_cmd_read(dev, 2);
				rt9426a_i2c_read(dev, RT9426A_EXTENDED_SWINDOW5,
						 (uint8_t *)&read_bcgain, RT9426A_LEN_HALF_WORD);
				*(ext_data + 40) = read_bcgain & 0xFF;
				*(ext_data + 41) = read_bcgain >> 8;
			}

			if (regval & RT9426A_WB_CALI_BIT) {
				rt9426a_ext_cmd_read(dev, 0);
				rt9426a_i2c_read(dev, RT9426A_EXTENDED_SWINDOW1,
						 (uint8_t *)&curr_cali_para, RT9426A_LEN_HALF_WORD);
				*ext_data = curr_cali_para & 0xFF;
				*(ext_data + 1) = curr_cali_para >> 8;
				rt9426a_i2c_read(dev, RT9426A_EXTENDED_SWINDOW7,
						 (uint8_t *)&volt_cali_para, RT9426A_LEN_HALF_WORD);
				*(ext_data + 12) = volt_cali_para & 0xFF;
				*(ext_data + 13) = volt_cali_para >> 8;
			}
		}
	}
}

uint16_t rt9426a_get_page_checksum(const struct device *dev, uint8_t *extend_data)
{
	uint16_t page_sum;
	for (size_t i = 0; i < 14; i++) {
		page_sum = 0;
		for (size_t j = 0; j < 8; j++) {
			page_sum += (extend_data[i * 16 + 2 * j] +
				     (extend_data[i * 16 + 2 * j + 1] << 8));
		}

		PAGE_CHKSUM[i] = 0xFFFF - page_sum;
		// LOG_DBG("Page Checksum: Page=%d, Ckecksum=0x%x",i,PAGE_CHKSUM[i]);
	}

	return false;
}

uint16_t rt9426a_ext_total_checksum_calc(const struct device *dev, uint8_t *extend_data)
{
	uint16_t crc_result = 0xFFFF;

	for (size_t i = 0; i < RT9426A_EXTREG_SIZE; i++) {
		crc_result = crc_result ^ extend_data[i];
		for (size_t j = 0; j < 8; j++) {
			if (crc_result & 0x01) {
				crc_result = (crc_result >> 1) ^ 0xA001;
			} else {
				crc_result = crc_result >> 1;
			}
		}
	}
	LOG_DBG("Total Checksum Target=0x%x", crc_result);

	return crc_result;
}

uint16_t RT9426A_Checksum_Calculate(const struct device *dev, uint8_t *extend_data)
{
	memcpy(extend_data, &RT9426A_EXT_DATA, sizeof(RT9426A_EXT_DATA));

	/*------Check Write Back paramete & merge to extend register table------*/
	RT9426A_Write_Back_Data_Check(dev, extend_data);

	rt9426a_get_page_checksum(dev, extend_data);

	uint16_t crc_result = 0xFFFF;
	crc_result = rt9426a_ext_total_checksum_calc(dev, extend_data);

	return crc_result;
}

static uint16_t rt9426a_set_total_checksum(const struct device *dev)
{
	uint16_t regval;

	regval = RT9426A_CMD_TOTAL_CHKSUM;
	int ret = rt9426a_i2c_write(dev, RT9426A_CONTROL, (uint8_t *)&regval, RT9426A_LEN_HALF_WORD);
	regval = 0;
	rt9426a_i2c_write(dev, RT9426A_DUMMY, (uint8_t *)&regval, RT9426A_LEN_HALF_WORD);

	return ret;
}

static uint16_t rt9426a_get_total_checksum(const struct device *dev)
{
	uint16_t regval;
	// regval = 0xffff;
	// for (size_t j = 0; (j < 10) && (regval & RT9426A_GAUGE_BUSY_MASK); j++) {
	rt9426a_i2c_read(dev, RT9426A_FLAG3, (uint8_t *)&regval, RT9426A_LEN_HALF_WORD);
	if (unlikely(regval & RT9426A_GAUGE_BUSY_MASK)) {
		LOG_ERR("Total Checksum Command Fail");
		// return 0xFFFF;
	}
	// k_msleep(1);
	// }

	rt9426a_i2c_read(dev, RT9426A_EXTENDED_TOTAL_CHECKSUM, (uint8_t *)&regval,
			 RT9426A_LEN_HALF_WORD);
	LOG_DBG("Total Checksum = 0x%x", regval);

	return regval;
}

static int rt9426a_quick_start(const struct device *dev)
{
	uint16_t val = RT9426A_CMD_QS;
	int ret;
	ret = rt9426a_i2c_write(dev, RT9426A_CONTROL, (uint8_t *)&val, RT9426A_LEN_HALF_WORD);
	val = 0;
	ret = rt9426a_i2c_write(dev, RT9426A_DUMMY, (uint8_t *)&val, RT9426A_LEN_HALF_WORD);

	k_msleep(RT9426A_DELAY_MS_QS);

	return ret;
}

static int rt9426a_ocv_table_set(const struct device *dev)
{
	uint16_t regval;
	if (RT9426A_USR_OCV_TABLE[0] == 0x0013) {
		for (size_t i = 0; i < 9; i++) {
			rt9426a_ocv_table_cmd_write(dev, i);
			for (size_t j = 0; j < 8; j++) {
				rt9426a_i2c_write(dev, RT9426A_EXTENDED_SWINDOW1 + j * 2,
						  (uint8_t *)&RT9426A_USR_OCV_TABLE[i * 8 + j],
						  RT9426A_LEN_HALF_WORD);
			}
			regval = 0;
			rt9426a_i2c_write(dev, RT9426A_DUMMY, (uint8_t *)&regval,
					  RT9426A_LEN_HALF_WORD);
		}

		rt9426a_ocv_table_cmd_write(dev, 9);
		for (size_t i = 0; i < 5; i++) {
			rt9426a_i2c_write(dev, RT9426A_EXTENDED_SWINDOW1 + i * 2,
					  (uint8_t *)&RT9426A_USR_OCV_TABLE[72 + i],
					  RT9426A_LEN_HALF_WORD);
		}
		regval = 0;
		rt9426a_i2c_write(dev, RT9426A_DUMMY, (uint8_t *)&regval, RT9426A_LEN_HALF_WORD);
		k_msleep(10);

		rt9426a_i2c_read(dev, RT9426A_FLAG2, (uint8_t *)&regval, RT9426A_LEN_HALF_WORD);
		if (regval & RT9426A_FLAG2_USR_OCV_TBL) {
			LOG_DBG("Set OCV Table Pass");
			return false;
		} else {
			LOG_ERR("Set OCV Table Fail");
			return RT9426A_FAIL;
		}
	}
	return false;
}

static int rt9426a_ext_reg_set(const struct device *dev, uint8_t *extend_reg)
{
	uint8_t page_idx = 0xFF;
	uint16_t page_checksum;
	for (uint8_t loop = 0; loop < RT9426A_EXT_PAGE_SIZE; loop++) {
		if ((loop != 4) && (loop != 9)) {
			rt9426a_ext_cmd_write(dev, loop);
			rt9426a_i2c_read(dev, RT9426A_EXTENDED_SWINDOW9, (uint8_t *)&page_checksum,
					 RT9426A_LEN_HALF_WORD);
			if (loop < 4) {
				page_idx = loop;
			} else if ((loop > 4) && (loop < 9)) {
				page_idx = loop - 1;
			} else if (loop > 9) {
				page_idx = loop - 2;
			}

			if (page_checksum != PAGE_CHKSUM[page_idx]) {
				for (size_t k = 0; k < 8; k++) {
					uint8_t extend_reg_cmd_addr =
						RT9426A_EXTENDED_SWINDOW1 + 2 * k;
					uint16_t extend_reg_data =
						extend_reg[page_idx * 16 + 2 * k] +
						(extend_reg[page_idx * 16 + 2 * k + 1] << 8);
					rt9426a_i2c_write(dev, extend_reg_cmd_addr,
							  (uint8_t *)&extend_reg_data,
							  RT9426A_LEN_HALF_WORD);
				}
				uint16_t val = 0;
				rt9426a_i2c_write(dev, RT9426A_DUMMY, (uint8_t *)&val,
						  RT9426A_LEN_HALF_WORD);
				LOG_DBG("Page Checksum:%d", page_idx);
			}
		}
	}
	return false;
}

static int rt9426a_write_mfr_parameter(const struct device *dev, uint8_t *extend_reg)
{
	uint16_t regval;
	int ret;
	ret = rt9426a_ext_access_unseal(dev);
	if (unlikely(ret)) {
		return ret;
	}

	rt9426a_ocv_table_cmd_read(dev, 9);
	uint16_t ocv_checksum;
	rt9426a_i2c_read(dev, RT9426A_EXTENDED_SWINDOW5, (uint8_t *)&ocv_checksum,
			 RT9426A_LEN_HALF_WORD);

	ret = rt9426a_ocv_table_set(dev);
	if (unlikely(ret)) {
		return ret;
	}

	ret = rt9426a_i2c_read(dev, RT9426A_IRQ, (uint8_t *)&regval, RT9426A_LEN_HALF_WORD);

	rt9426a_ext_reg_set(dev, extend_reg);

	rt9426a_set_total_checksum(dev);

	k_msleep(RT9426A_DELAY_MS_TOTAL_CHKSUM);

	uint16_t total_checksum_curr = rt9426a_get_total_checksum(dev);
	LOG_DBG("Total Checksum, Target: 0x%x, Current: 0x%x", total_chksum_target,
		total_checksum_curr);

	if (total_checksum_curr == total_chksum_target) {
		if (ocv_checksum != RT9426A_USR_OCV_TABLE[76]) {
			rt9426a_quick_start(dev);
		}

		rt9426a_flag3_ri_clear(dev);

		ret = rt9426a_ext_access_seal(dev);
		return ret;
	} else {
		LOG_ERR("Write Extend Register Fail");
		return RT9426A_FAIL;
	}
}

// static int rt9426a_battery_cutoff(const struct device *dev)
// {
// 	int ret = 0;

// 	/*
// 	 * As per TRM (RevB.) (section 14.1.10), in order to enter shutdown mode
// 	 * we need to send RT9426A_MAC_CMD_SHUTDOWNMODE command twice irrespective of access mode.
// 	 * The first command will arm the shutdown sequence and second command will confirm it.
// 	 */

// 	ret = rt9426a_i2c_write_mfr_blk_access(dev, (uint16_t)RT9426A_MAC_CMD_SHUTDOWNMODE, NULL,
// 					       0);

// 	ret |= rt9426a_i2c_write_mfr_blk_access(dev, (uint16_t)RT9426A_MAC_CMD_SHUTDOWNMODE, NULL,
// 						0);
// 	return ret;
// }

// static int rt9426a_get_buffer_prop(const struct device *dev, fuel_gauge_prop_t prop_type, void
// *dst, 				   size_t dst_len)
// {
// 	int ret = 0;

// 	if (dst == NULL) {
// 		return -EINVAL;
// 	}

// 	switch (prop_type) {
// 	case FUEL_GAUGE_MANUFACTURER_NAME:
// 		if (dst_len == sizeof(struct sbs_gauge_manufacturer_name)) {
// 			ret = rt9426a_i2c_read(dev, RT9426A_MANUFACTURERNAME, dst, dst_len);
// 			struct sbs_gauge_manufacturer_name *mfgname =
// 				(struct sbs_gauge_manufacturer_name *)dst;

// 			mfgname->manufacturer_name[mfgname->manufacturer_name_length] = '\0';
// 		} else {
// 			ret = -EINVAL;
// 		}
// 		break;

// 	case FUEL_GAUGE_DEVICE_NAME:
// 		if (dst_len == sizeof(struct sbs_gauge_device_name)) {
// 			ret = rt9426a_i2c_read(dev, RT9426A_DEVICENAME, dst, dst_len);
// 			struct sbs_gauge_device_name *devname = (struct sbs_gauge_device_name *)dst;

// 			devname->device_name[devname->device_name_length] = '\0';
// 		} else {
// 			ret = -EINVAL;
// 		}
// 		break;

// 	case FUEL_GAUGE_DEVICE_CHEMISTRY:
// 		if (dst_len == sizeof(struct sbs_gauge_device_chemistry)) {
// 			ret = rt9426a_i2c_read(dev, RT9426A_DEVICECHEMISTRY, dst, dst_len);
// 			struct sbs_gauge_device_chemistry *devchem =
// 				(struct sbs_gauge_device_chemistry *)dst;

// 			devchem->device_chemistry[devchem->device_chemistry_length] = '\0';
// 		} else {
// 			ret = -EINVAL;
// 		}
// 		break;

// 	default:
// 		ret = -ENOTSUP;
// 		break;
// 	}
// 	return ret;
// }

static int rt9426a_set_prop(const struct device *dev, fuel_gauge_prop_t prop,
			    union fuel_gauge_prop_val val)
{
	struct rt9426a_data *data = dev->data;
	// if (unlikely(!data->ready)) {
	// 	LOG_INF("Device is not initialized yet");
	// 	return -EBUSY;
	// }

	int ret = 0;

	switch (prop) {
		// case FUEL_GAUGE_SBS_REMAINING_CAPACITY_ALARM:
		// 	ret = rt9426a_i2c_write(dev, RT9426A_REMAINING_CAPACITYALARM,
		// 				(uint8_t *)&val.sbs_remaining_capacity_alarm,
		// 				sizeof(val.sbs_remaining_capacity_alarm));
		// 	break;

		// case FUEL_GAUGE_SBS_REMAINING_TIME_ALARM:
		// 	ret = rt9426a_i2c_write(dev, RT9426A_REMAININGTIMEALARM,
		// 				(uint8_t *)&val.sbs_remaining_time_alarm,
		// 				sizeof(val.sbs_remaining_time_alarm));
		// 	break;

		// case FUEL_GAUGE_SBS_MODE:
		// 	ret = rt9426a_i2c_write(dev, RT9426A_BATTERYMODE, (uint8_t *)&val.sbs_mode,
		// 				sizeof(val.sbs_mode));
		// 	break;

		// case FUEL_GAUGE_SBS_ATRATE:
		// 	ret = rt9426a_i2c_write(dev, RT9426A_ATRATE, (uint8_t *)&val.sbs_at_rate,
		// 				sizeof(val.sbs_at_rate));
		// 	break;

		// case FUEL_GAUGE_SBS_MFR_ACCESS:
		// 	ret = rt9426a_i2c_write(dev, RT9426A_CONTROL, (uint8_t
		// *)&val.sbs_mfr_access_word, sizeof(val.sbs_mfr_access_word)); break;

	case FUEL_GAUGE_STATUS_NOTIFICATION:
		data->fuel_gauge_status_notifier = val.status_notification;
		return false;

	default:
		ret = -ENOTSUP;
		break;
	}

	return ret;
}

static int rt9426a_get_prop(const struct device *dev, fuel_gauge_prop_t prop,
			    union fuel_gauge_prop_val *val)
{
	struct rt9426a_data *data = dev->data;
	if (unlikely(!data->ready)) {
		LOG_INF("Device is not initialized yet");
		return -EBUSY;
	}

	int ret = 0;
	uint16_t tmp_val = 0;

	switch (prop) {
	case FUEL_GAUGE_AVG_CURRENT:
		ret = rt9426a_i2c_read(dev, RT9426A_AVERAGE_CURRENT, (uint8_t *)&tmp_val,
				       RT9426A_LEN_HALF_WORD);
		/* convert mA to uA */
		val->avg_current = (int16_t)tmp_val * 1000;
		break;

	case FUEL_GAUGE_CURRENT:
		ret = rt9426a_i2c_read(dev, RT9426A_CURRENT, (uint8_t *)&tmp_val,
				       RT9426A_LEN_HALF_WORD);
		/* convert mA to uA */
		val->current = (int16_t)tmp_val * 1000;
		break;

		// case FUEL_GAUGE_CHARGE_CUTOFF:
		// 	ret = rt9426a_i2c_read(dev, RT9426A_CONTROL, (uint8_t *)&tmp_val,
		// 			       RT9426A_LEN_HALF_WORD);
		// 	val->cutoff = IS_BIT_SET(tmp_val, RT9426A_OPERATION_STATUS_XCHG_BIT);
		// 	break;

	case FUEL_GAUGE_CYCLE_COUNT:
		ret = rt9426a_i2c_read(dev, RT9426A_CYCLE_COUNT, (uint8_t *)&tmp_val,
				       RT9426A_LEN_HALF_WORD);
		val->cycle_count = tmp_val;
		break;

	case FUEL_GAUGE_FULL_CHARGE_CAPACITY:
		ret = rt9426a_i2c_read(dev, RT9426A_FULL_CHARGE_CAPACITY, (uint8_t *)&tmp_val,
				       RT9426A_LEN_HALF_WORD);
		/* convert mAh to uAh */
		val->full_charge_capacity = tmp_val * 1000;
		break;

	case FUEL_GAUGE_REMAINING_CAPACITY:
		ret = rt9426a_i2c_read(dev, RT9426A_REMAINING_CAPACITY, (uint8_t *)&tmp_val,
				       RT9426A_LEN_HALF_WORD);
		/* convert mAh to uAh */
		val->remaining_capacity = tmp_val * 1000;
		break;

	case FUEL_GAUGE_RUNTIME_TO_EMPTY:
		ret = rt9426a_i2c_read(dev, RT9426A_TIME_TO_EMPTY, (uint8_t *)&tmp_val,
				       RT9426A_LEN_HALF_WORD);
		val->runtime_to_empty = tmp_val;
		break;

		// case FUEL_GAUGE_SBS_MFR_ACCESS:
		// 	ret = rt9426a_i2c_read(dev, RT9426A_CONTROL, (uint8_t *)&tmp_val,
		// 			       RT9426A_LEN_HALF_WORD);
		// 	val->sbs_mfr_access_word = tmp_val;
		// 	break;

		// case FUEL_GAUGE_ABSOLUTE_STATE_OF_CHARGE:
		// 	ret = rt9426a_i2c_read(dev, RT9426A_ABSOLUTESTATEOFCHARGE, (uint8_t
		// *)&tmp_val, 			       RT9426A_LEN_BYTE);
		// val->absolute_state_of_charge = tmp_val; 	break;

	case FUEL_GAUGE_RELATIVE_STATE_OF_CHARGE:
		ret = rt9426a_i2c_read(dev, RT9426A_STATE_OF_CHARGE, (uint8_t *)&tmp_val,
				       RT9426A_LEN_HALF_WORD);
		val->relative_state_of_charge = tmp_val;
		break;

	case FUEL_GAUGE_TEMPERATURE:
		ret = rt9426a_i2c_read(dev, RT9426A_TEMPERATURE, (uint8_t *)&tmp_val,
				       RT9426A_LEN_HALF_WORD);
		val->temperature = tmp_val;
		break;

	case FUEL_GAUGE_INTERNAL_TEMPERATURE:
		ret = rt9426a_i2c_read(dev, RT9426A_INTERNAL_TEMPERATURE, (uint8_t *)&tmp_val,
				       RT9426A_LEN_HALF_WORD);
		val->temperature = tmp_val;
		break;

	case FUEL_GAUGE_VOLTAGE:
		ret = rt9426a_i2c_read(dev, RT9426A_VOLTAGE, (uint8_t *)&tmp_val,
				       RT9426A_LEN_HALF_WORD);
		/* change mV to uV */
		val->voltage = tmp_val * 1000;
		break;

		// case FUEL_GAUGE_SBS_MODE:
		// 	ret = rt9426a_i2c_read(dev, RT9426A_BATTERYMODE, (uint8_t *)&tmp_val,
		// 			       RT9426A_LEN_HALF_WORD);
		// 	val->sbs_mode = tmp_val;
		// 	break;

		// case FUEL_GAUGE_CHARGE_CURRENT:
		// 	ret = rt9426a_i2c_read(dev, RT9426A_CHARGINGCURRENT, (uint8_t *)&tmp_val,
		// 			       RT9426A_LEN_HALF_WORD);
		// 	/* change mA to uA */
		// 	val->chg_current = (int16_t)tmp_val * 1000;
		// 	break;

		// case FUEL_GAUGE_CHARGE_VOLTAGE:
		// 	ret = rt9426a_i2c_read(dev, RT9426A_CHARGINGVOLTAGE, (uint8_t *)&tmp_val,
		// 			       RT9426A_LEN_HALF_WORD);
		// 	/* change mV to uV */
		// 	val->chg_voltage = tmp_val * 1000;
		// 	break;

		// case FUEL_GAUGE_STATUS:
		// 	ret = rt9426a_i2c_read(dev, RT9426A_BATTERYSTATUS, (uint8_t *)&tmp_val,
		// 			       RT9426A_LEN_HALF_WORD);
		// 	val->fg_status = tmp_val;
		// 	break;

	case FUEL_GAUGE_DESIGN_CAPACITY:
		ret = rt9426a_i2c_read(dev, RT9426A_DESIGN_CAPACITY, (uint8_t *)&tmp_val,
				       RT9426A_LEN_HALF_WORD);
		/* return in mAh unit */
		val->design_cap = tmp_val;
		break;

		// case FUEL_GAUGE_DESIGN_VOLTAGE:
		// 	ret = rt9426a_i2c_read(dev, RT9426A_DESIGNVOLTAGE, (uint8_t *)&tmp_val,
		// 			       RT9426A_LEN_HALF_WORD);
		// 	val->design_volt = tmp_val;
		// 	break;

		// case FUEL_GAUGE_SBS_ATRATE:
		// 	ret = rt9426a_i2c_read(dev, RT9426A_ATRATE, (uint8_t *)&tmp_val,
		// 			       RT9426A_LEN_HALF_WORD);
		// 	val->sbs_at_rate = (int16_t)tmp_val;
		// 	break;

		// case FUEL_GAUGE_SBS_ATRATE_TIME_TO_FULL:
		// 	ret = rt9426a_i2c_read(dev, RT9426A_ATRATETIMETOFULL, (uint8_t *)&tmp_val,
		// 			       RT9426A_LEN_HALF_WORD);
		// 	val->sbs_at_rate_time_to_full = tmp_val;
		// 	break;

		// case FUEL_GAUGE_SBS_ATRATE_TIME_TO_EMPTY:
		// 	ret = rt9426a_i2c_read(dev, RT9426A_ATRATETIMETOEMPTY, (uint8_t *)&tmp_val,
		// 			       RT9426A_LEN_HALF_WORD);
		// 	val->sbs_at_rate_time_to_empty = tmp_val;
		// 	break;

		// case FUEL_GAUGE_SBS_ATRATE_OK:
		// 	ret = rt9426a_i2c_read(dev, RT9426A_ATRATEOK, (uint8_t *)&tmp_val,
		// 			       RT9426A_LEN_HALF_WORD);
		// 	val->sbs_at_rate_ok = tmp_val;
		// 	break;

		// case FUEL_GAUGE_SBS_REMAINING_CAPACITY_ALARM:
		// 	ret = rt9426a_i2c_read(dev, RT9426A_REMAINING_CAPACITYALARM, (uint8_t
		// *)&tmp_val, 			       RT9426A_LEN_HALF_WORD);
		// val->sbs_remaining_capacity_alarm = tmp_val; 	break;

		// case FUEL_GAUGE_SBS_REMAINING_TIME_ALARM:
		// 	ret = rt9426a_i2c_read(dev, RT9426A_REMAININGTIMEALARM, (uint8_t *)&tmp_val,
		// 			       RT9426A_LEN_HALF_WORD);
		// 	val->sbs_remaining_time_alarm = tmp_val;
		// 	break;

	case FUEL_GAUGE_STATE_OF_HEALTH:
		ret = rt9426a_i2c_read(dev, RT9426A_STATE_OF_HEALTH, (uint8_t *)&tmp_val,
				       RT9426A_LEN_BYTE);
		val->state_of_health = tmp_val;
		break;

	default:
		ret = -ENOTSUP;
		break;
	}

	return ret;
}

void RT9426A_Press_ov_irq(const struct device *dev)
{
	LOG_DBG("RT9426A_Press_ov_irq");
	uint16_t regval;
	int ret;
	rt9426a_i2c_read(dev, RT9426A_FLAG1, (uint8_t *)&regval, RT9426A_LEN_HALF_WORD);
	if (regval & 0x2000) {
		ret = rt9426a_ext_access_unseal(dev);
		if (!ret) {
			rt9426a_ext_cmd_write(dev, 3);
			uint16_t val = 0xFFFF; // 0x00FF
			// I2C_Write_Word(RT9426A_SLAVE_ADDR,RT9426A_EXTENDED_SWINDOW5,0xFFFF);
			// 报警电压OV_DET = 3000ma+10ma*value  0xFF：disable  关闭产生中断
			rt9426a_i2c_write(dev, RT9426A_EXTENDED_SWINDOW5, (uint8_t *)&val,
					  RT9426A_LEN_HALF_WORD);

			val = 0;
			rt9426a_i2c_write(dev, RT9426A_DUMMY, (uint8_t *)&val,
					  RT9426A_LEN_HALF_WORD);

			// Delay_ms(DELAY_1MS);
		}
	}
	// if(voltameter_irq_count){
	// 	 voltameter_irq_count--;
	// 	 gauge_irq_status = ERRCODE_SUCC;
	// }
}

// static int rt9426a_enable_alert_soc(const struct device *dev, bool enabled)
// {
// 	LOG_DBG("rt9426a_enable_alert_soc");
// 	const struct rt9426a_config *cfg = dev->config;
// 	uint16_t regval;
// 	rt9426a_i2c_read(dev, RT9426A_FLAG1, (uint8_t *)&regval, RT9426A_LEN_HALF_WORD);
// ret = rt9426a_ext_access_unseal(dev);
// 	rt9426a_ext_cmd_write(dev, 1);
// 	int ret;
// 	uint8_t offset = RT9426A_OPCFG2_SC_EN_OFFSET - 8;
// 	uint8_t val = enabled << offset;
// 	ret = i2c_reg_update_byte_dt(&cfg->i2c, RT9426A_EXTENDED_REG_2, BIT(offset), val);
// 	if (ret < 0) {
// 		LOG_ERR("i2c_reg_update_byte_dt failed for address %d: %d", val, ret);
// 	}
// 	regval = 0;
// 	rt9426a_i2c_write(dev, RT9426A_DUMMY, (uint8_t *)&regval, RT9426A_LEN_HALF_WORD);
// 	return ret;
// }

static int rt9426a_get_temp_pfc(const struct device *dev)
{
	// const struct rt9426a_config *cfg = dev->config;
	uint16_t regval;

	rt9426a_i2c_read(dev, RT9426A_FLAG1, (uint8_t *)&regval, RT9426A_LEN_HALF_WORD);

	rt9426a_ext_access_unseal(dev);

	rt9426a_ext_cmd_read(dev, RT9426A_OPCFG1_PAGE);
	rt9426a_i2c_read(dev, RT9426A_OPCFG1_ADDR, (uint8_t *)&regval, RT9426A_LEN_HALF_WORD);
	LOG_DBG("RT9426A_OPCFG1: 0x%x", regval);

	// rt9426a_ext_cmd_write(dev, RT9426A_OPCFG1_PAGE);
	int ret;
	// uint16_t val = RT9426A_OPCFG1_TEMP_PFC_LOW_NTC_HIGH_INTERNAL <<
	// RT9426A_OPCFG1_TEMP_PFC_OFFSET; rt9426a_i2c_write(dev, RT9426A_OPCFG1_ADDR,
	// RT9426A_OPCFG1_TEMP_PFC, val); regval = 0; rt9426a_i2c_write(dev, RT9426A_DUMMY, (uint8_t
	// *)&regval, RT9426A_LEN_HALF_WORD);
	return ret;
}

static int rt9426a_get_interrupt_source(const struct device *dev, uint8_t *int_a)
{
	uint16_t buf;
	int ret;

	ret = rt9426a_i2c_read(dev, RT9426A_IRQ, (uint8_t *)&buf, RT9426A_LEN_HALF_WORD);

	if (int_a) {
		*int_a = buf;
	}
	return ret;
}

static int rt9426a_enable_interrupt_pin(const struct device *dev, bool enabled)
{
	const struct rt9426a_config *cfg = dev->config;
	gpio_flags_t flags;
	int ret;

	flags = enabled ? GPIO_INT_EDGE_TO_ACTIVE : GPIO_INT_DISABLE;

	ret = gpio_pin_interrupt_configure_dt(&cfg->int_gpio, flags);
	if (ret < 0) {
		LOG_ERR("Could not %s interrupt GPIO callback: %d", enabled ? "enable" : "disable",
			ret);
	}

	return ret;
}

static void rt9426a_int_routine_work_handler(struct k_work *work)
{
	struct rt9426a_data *data = CONTAINER_OF(work, struct rt9426a_data, int_routine_work);
	uint8_t int_src;
	int ret;

	ret = rt9426a_get_interrupt_source(data->dev, &int_src);
	if (unlikely(ret < 0)) {
		LOG_WRN("Failed to read interrupt source: %d", ret);
		return;
	}

	LOG_DBG("Interrupt received: %x", int_src);
	// if (int_src)
	// {
	// 	struct RT9426A_IRQ_REG irq;
	// 	memcpy(&irq, &int_src, 1);
	// 	if (irq.SC_IRQ)
	// 	{
	// 		/* code */
	// 	}
	// }

	// ret = rt9426a_get_status(data->dev, &data->charger_status);
	// if (ret < 0) {
	// 	LOG_WRN("Failed to read charger status: %d", ret);
	// 	return;
	// }

	// ret = rt9426a_get_online(data->dev, &data->charger_online);
	// if (ret < 0) {
	// 	LOG_WRN("Failed to read charger online %d", ret);
	// 	return;
	// }

	if (data->fuel_gauge_status_notifier != NULL) {
		data->fuel_gauge_status_notifier();
	}
	// if (data->charger_online_notifier != NULL) {
	// 	data->charger_online_notifier(data->charger_online);
	// }

	// if (data->charger_online != CHARGER_ONLINE_OFFLINE) {
	// 	(void)rt9426a_update_properties(data->dev);
	// }

	ret = k_work_reschedule(&data->int_enable_work, INT_ENABLE_DELAY);
	if (ret < 0) {
		LOG_WRN("Could not reschedule int_enable_work: %d", ret);
	}
}

static void rt9426a_int_enable_work_handler(struct k_work *work)
{
	struct k_work_delayable *dwork = k_work_delayable_from_work(work);
	struct rt9426a_data *data = CONTAINER_OF(dwork, struct rt9426a_data, int_enable_work);

	(void)rt9426a_enable_interrupt_pin(data->dev, true);
}

static void rt9426a_gpio_callback(const struct device *dev, struct gpio_callback *cb, uint32_t pins)
{
	struct rt9426a_data *data = CONTAINER_OF(cb, struct rt9426a_data, gpio_cb);
	int ret;

	(void)rt9426a_enable_interrupt_pin(data->dev, false);

	ret = k_work_submit(&data->int_routine_work);
	if (ret < 0) {
		LOG_WRN("Could not submit int work: %d", ret);
	}
}

static int rt9426a_configure_interrupt_pin(const struct device *dev)
{
	struct rt9426a_data *data = dev->data;
	const struct rt9426a_config *config = dev->config;
	int ret;

	ret = gpio_is_ready_dt(&config->int_gpio) ? 0 : -ENODEV;
	if (ret < 0) {
		LOG_ERR("Interrupt GPIO device not ready: %d", ret);
		return ret;
	}

	ret = gpio_pin_configure_dt(&config->int_gpio, GPIO_INPUT);
	if (ret < 0) {
		LOG_ERR("Could not configure interrupt GPIO: %d", ret);
		return ret;
	}

	gpio_init_callback(&data->gpio_cb, rt9426a_gpio_callback, BIT(config->int_gpio.pin));
	ret = gpio_add_callback_dt(&config->int_gpio, &data->gpio_cb);
	if (ret < 0) {
		LOG_ERR("Could not add interrupt GPIO callback: %d", ret);
		return ret;
	}

	return 0;
}

static int rt9426a_verify_flag(const struct device *dev)
{
	// for (size_t i = 0; i < 100; i++)
	// {
	//----Polling [RI] or [RDY] flag to allow execute initial flow----//
	uint16_t regval;
	rt9426a_i2c_read(dev, RT9426A_FLAG2, (uint8_t *)&regval, RT9426A_LEN_HALF_WORD);
	uint16_t flag3;
	rt9426a_i2c_read(dev, RT9426A_FLAG3, (uint8_t *)&flag3, RT9426A_LEN_HALF_WORD);
	if (((regval & RT9426A_FLAG2_RDY_MSK) && (regval != 0xFFFF)) ||
	    ((flag3 & RT9426A_FLAG3_RI_MSK) && (flag3 != 0xFFFF))) {
		LOG_DBG("init flag pass");
	} else {
		LOG_WRN("init flag fail");
	}
	// }

	return false;
}

static int rt9426a_verify_id(const struct device *dev)
{
	struct rt9426a_data *data = dev->data;
	uint16_t val;
	rt9426a_i2c_read(dev, RT9426A_DEVICE_ID_ADDR, (uint8_t *)&val, RT9426A_LEN_HALF_WORD);
	val = sys_get_le16((const uint8_t *)&val);
	LOG_DBG("id 0x%x", val);
	if (val != RT9426A_DEVICE_ID) {
		LOG_ERR("unknown id 0x%x", val);
		return -ENODEV;
	}

	rt9426a_i2c_read(dev, RT9426A_VERSION, (uint8_t *)&val, RT9426A_LEN_HALF_WORD);
	data->version = sys_get_le16((const uint8_t *)&val);
	LOG_DBG("version 0x%x", data->version);
	
	return false;
}

static int rt9426a_get_user_checksum(const struct device *dev)
{
	total_chksum_target = RT9426A_Checksum_Calculate(dev, extend_table);

	rt9426a_set_total_checksum(dev);

	return false;
}

static int rt9426a_async_init_configure_stop(const struct device *dev)
{
	struct rt9426a_data *data = dev->data;
	if (data->re_init) {
		int ret;
		uint16_t total_checksum_curr = rt9426a_get_total_checksum(dev);
		LOG_DBG("Total Checksum, Target: 0x%x, Current: 0x%x", total_chksum_target,
			total_checksum_curr);

		if (total_checksum_curr == total_chksum_target) {
			if (data->ocv_checksum != RT9426A_USR_OCV_TABLE[76]) {
				rt9426a_quick_start(dev);
			}

			rt9426a_flag3_ri_clear(dev);

			ret = rt9426a_ext_access_seal(dev);
			// return ret;
		} else {
			LOG_ERR("Write Extend Register Fail");
			// return RT9426A_FAIL;
			ret = RT9426A_FAIL;
		}

		if (!ret) {
			LOG_DBG("initialized");
		} else {
			LOG_ERR("initialization failed");
			return ret;
		}
	}
	
	return false;
}

static int rt9426a_async_init_configure_start(const struct device *dev)
{
	// rt9426a_get_temp_pfc(dev);
	// RT9426A_Press_ov_irq(dev);
	// rt9426a_enable_alert_soc(dev, true);

	LOG_DBG("rt9426a_opcfg1_reg: 0x%x", *(uint16_t *)&rt9426a_opcfg1_reg);

	struct rt9426a_data *data = dev->data;
	uint16_t regval;
	//----check RI Flag & Total checksum----//
	rt9426a_i2c_read(dev, RT9426A_FLAG3, (uint8_t *)&regval, RT9426A_LEN_HALF_WORD);

	uint16_t total_chksum = rt9426a_get_total_checksum(dev);

	if ((regval & RT9426A_FLAG3_RI_MSK) || (total_chksum != total_chksum_target)) {
		data->re_init = true;

		int ret;
		ret = rt9426a_ext_access_unseal(dev);
		if (unlikely(ret)) {
			return ret;
		}

		rt9426a_ocv_table_cmd_read(dev, 9);
		rt9426a_i2c_read(dev, RT9426A_EXTENDED_SWINDOW5, (uint8_t *)&data->ocv_checksum,
				 RT9426A_LEN_HALF_WORD);

		ret = rt9426a_ocv_table_set(dev);
		if (unlikely(ret)) {
			return ret;
		}

		ret = rt9426a_i2c_read(dev, RT9426A_IRQ, (uint8_t *)&regval, RT9426A_LEN_HALF_WORD);

		rt9426a_ext_reg_set(dev, extend_table);

		rt9426a_set_total_checksum(dev);
	}

	return false;
}

static int rt9426a_init_configure(const struct device *dev)
{
	struct rt9426a_data *data = dev->data;
	uint16_t regval;
	//----check RI Flag & Total checksum----//
	rt9426a_i2c_read(dev, RT9426A_FLAG3, (uint8_t *)&regval, RT9426A_LEN_HALF_WORD);

	uint16_t total_chksum = rt9426a_get_total_checksum(dev);

	if ((regval & RT9426A_FLAG3_RI_MSK) || (total_chksum != total_chksum_target)) {
		int ret = rt9426a_write_mfr_parameter(dev, extend_table);
		if (!ret) {
			LOG_DBG("initialized");
		} else {
			LOG_ERR("initialization failed");
			return ret;
		}
	}

	data->ready = true;

	return false;
}

static void rt9426a_async_init(struct k_work *work)
{
	struct rt9426a_data *data = CONTAINER_OF(work, struct rt9426a_data, init_work.work);
	const struct device *dev = data->dev;

	LOG_DBG("async init step %d", data->async_init_step);

	data->err = async_init_fn[data->async_init_step](dev);
	if (data->err) {
		LOG_ERR("initialization failed");
	} else {
		data->async_init_step++;

		if (data->async_init_step == ASYNC_INIT_STEP_COUNT) {
			data->ready = true;
			LOG_INF("initialized");
		} else {
			k_work_schedule(&data->init_work,
					K_MSEC(async_init_delay[data->async_init_step]));
		}
	}
}

static int rt9426a_init(const struct device *dev)
{
	const struct rt9426a_config *cfg = (const struct rt9426a_config *)dev->config;
	struct rt9426a_data *data = dev->data;

	if (!device_is_ready(cfg->i2c.bus)) {
		LOG_ERR("Bus device is not ready");
		return -ENODEV;
	}

	int ret;

#ifdef CONFIG_RT9426A_INTERRUPT
	data->dev = dev;

	k_work_init(&data->int_routine_work, rt9426a_int_routine_work_handler);
	k_work_init_delayable(&data->int_enable_work, rt9426a_int_enable_work_handler);

	ret = rt9426a_configure_interrupt_pin(dev);
	if (ret < 0) {
		return ret;
	}

	ret = rt9426a_enable_interrupt_pin(dev, true);
	if (ret < 0) {
		return ret;
	}
#endif

#if CONFIG_RT9426A_ASYNC_INIT
	k_work_init_delayable(&data->init_work, rt9426a_async_init);
	k_work_schedule(&data->init_work, K_MSEC(async_init_delay[data->async_init_step]));
#else
	rt9426a_verify_flag(dev);
	rt9426a_verify_id(dev);
	rt9426a_get_user_checksum(dev);
	k_msleep(RT9426A_DELAY_MS_TOTAL_CHKSUM);
	rt9426a_init_configure(dev);
#endif

	return 0;
}

static DEVICE_API(fuel_gauge, rt9426a_driver_api) = {
	.get_property = &rt9426a_get_prop,
	// .get_buffer_property = &rt9426a_get_buffer_prop,
	.set_property = &rt9426a_set_prop,
	// .battery_cutoff = &rt9426a_battery_cutoff
};

#define RT9426A_INIT(inst)                                                                         \
	struct rt9426a_config rt9426a_config_##inst = {                                            \
		.i2c = I2C_DT_SPEC_INST_GET(inst),                                                 \
		IF_ENABLED(CONFIG_RT9426A_INTERRUPT, (.int_gpio = GPIO_DT_SPEC_INST_GET(inst, int_gpios),)) };                  \
	struct rt9426a_data rt9426a_data_##inst = {.version = 0};  \
                                                                                                   \
	DEVICE_DT_INST_DEFINE(inst, &rt9426a_init, NULL, &rt9426a_data_##inst,                     \
			      &rt9426a_config_##inst, POST_KERNEL,                                 \
			      CONFIG_FUEL_GAUGE_INIT_PRIORITY, &rt9426a_driver_api);

DT_INST_FOREACH_STATUS_OKAY(RT9426A_INIT)
