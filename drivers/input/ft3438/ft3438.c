/*
 * Copyright (c) 2020,2023 NXP
 * Copyright (c) 2020 Mark Olsson <mark@markolsson.se>
 * Copyright (c) 2020 Teslabs Engineering S.L.
 *
 * SPDX-License-Identifier: Apache-2.0
 */

#define DT_DRV_COMPAT focaltech_ft3438

#include <zephyr/kernel.h>
#include <zephyr/drivers/sensor.h>
#include <zephyr/device.h>
#include <zephyr/sys/byteorder.h>
#include <zephyr/drivers/gpio.h>
#include <zephyr/drivers/i2c.h>
#include <zephyr/pm/device.h>
#include <zephyr/pm/device_runtime.h>
#include <zephyr/sys/util.h>
#include <zephyr/sys/atomic.h>
#include <zephyr/sys/reboot.h>

#include "zephyr/input/ft3438.h"
#include "ft3438_reg.h"

#ifdef CONFIG_SENSOR_ASYNC_API1
#include <zephyr/rtio/rtio.h>
#endif

#include <zephyr/logging/log.h>
LOG_MODULE_REGISTER(ft3438, CONFIG_FT3438_LOG_LEVEL);

/* Atomic flag to indicate system is entering power off mode
 * Reference: NCS v3.1.1 buttons.c implementation
 */
static atomic_t system_power_off = ATOMIC_INIT(false);
static atomic_t system_wakeup_sense_configured = ATOMIC_INIT(false);
static uint16_t ft3438_fw_version = 0;
static uint16_t ft3438_chip_id = 0;

static void ft3438_work_handler(struct k_work *work)
{
	struct ft3438_data *data = CONTAINER_OF(work, struct ft3438_data, work);

	// ft3438_process(data->dev);

	sensor_trigger_handler_t handler;
	int err = 0;
	const struct device *dev = data->dev;
	const struct ft3438_config *config = dev->config;

	k_spinlock_key_t key = k_spin_lock(&data->lock);

	handler = data->data_ready_handler;
	k_spin_unlock(&data->lock, key);

	if (!handler) {
		return;
	}

	struct sensor_trigger trig = {
		.type = SENSOR_TRIG_DATA_READY,
		.chan = SENSOR_CHAN_ALL,
	};
	
	handler(dev, &trig);

	key = k_spin_lock(&data->lock);
	if (data->data_ready_handler) {
		err = gpio_pin_interrupt_configure_dt(&config->int_gpio, GPIO_INT_EDGE_TO_INACTIVE);
	}
	k_spin_unlock(&data->lock, key);

	if (unlikely(err)) {
		LOG_ERR("Cannot re-enable IRQ");
		k_panic();
	}
}

#ifdef CONFIG_FT3438_INTERRUPT
static void ft3438_isr_handler(const struct device *gpiob, struct gpio_callback *cb, uint32_t pins)
{
	struct ft3438_data *data = CONTAINER_OF(cb, struct ft3438_data, int_gpio_cb);

	const struct device *dev = data->dev;
	const struct ft3438_config *config = dev->config;

	/* Reference: NCS v3.1.1 buttons.c implementation
	 * If system is in power off sequence, instantly reboot to prevent system power off
	 * with GPIO interrupts disabled. This prevents the system from getting stuck.
	 */
	if (atomic_get(&system_power_off)) {
		/* Instantly reboot the system to prevent system power off with GPIO
		 * interrupts disabled.
		 */
		sys_reboot(SYS_REBOOT_WARM);
		return;
	}

	int err = gpio_pin_interrupt_configure_dt(&config->int_gpio, GPIO_INT_DISABLE);
	if (unlikely(err)) {
		LOG_ERR("Cannot disable IRQ");
		k_panic();
	}

	k_work_submit(&data->work);
}
#else
static void ft3438_timer_handler(struct k_timer *timer)
{
	struct ft3438_data *data = CONTAINER_OF(timer, struct ft3438_data, timer);

	k_work_submit(&data->work);
}
#endif

static int ft3438_version_get(const struct device *dev)
{
	const struct ft3438_config *config = dev->config;
	int r;

	uint8_t version;
	r = i2c_reg_read_byte_dt(&config->bus, FTS_REG_FW_VER, &version);
	ft3438_fw_version = version;
	LOG_INF("version H: %d", version);
	r = i2c_reg_read_byte_dt(&config->bus, FTS_REG_FW_DBG_VER, &version);
	ft3438_fw_version <<= 8;
	ft3438_fw_version |= version;
	LOG_INF("version L: %d  FW: %x", version,ft3438_fw_version);

	return r;
}

static int ft3438_boot_id_get(const struct device *dev)
{
	const struct ft3438_config *config = dev->config;
	int r;
	uint8_t val[2];

	// for (int i = 0; i < 5; i++) {
	r = i2c_burst_read_dt(&config->bus, FTS_REG_BOOT_ID, val, 2);
	if (r < 0) {
		LOG_ERR("fts_read_reg fail: 0x%x", r);
	}

	uint16_t boot_id;
	boot_id = sys_get_be16(val);
	if (boot_id != FT3438_BOOT_ID) {
		LOG_ERR("boot id invaild: 0x%x", boot_id);
		return -1;
	} else {
		LOG_INF("boot id: 0x%x", boot_id);
	}
	// }

	return false;
}

static int ft3438_chip_id_get(const struct device *dev)
{
	const struct ft3438_config *config = dev->config;
	int r;
	uint8_t val[2];
	// for (int i = 0; i < 5; i++) {
	r = i2c_reg_read_byte_dt(&config->bus, FTS_REG_CHIP_ID_H, val);
	if (r < 0) {
		LOG_ERR("FTS_REG_CHIP_ID_H fail: 0x%x", r);
	}

	r = i2c_reg_read_byte_dt(&config->bus, FTS_REG_CHIP_ID_L, val + 1);
	if (r < 0) {
		LOG_ERR("FTS_REG_CHIP_ID_L fail: 0x%x", r);
	}

	uint16_t chip_id;
	chip_id = sys_get_be16(val);
	// if (chip_id != FT3438_CHIP_ID) {
	if (val[0] != FT3438_CHIP_ID_H) {
		LOG_ERR("chip id invaild: 0x%x", chip_id);
		// LOG_ERR("read chip ID fail, read boot id");
		return -1;
	} else {
		LOG_INF("chip id: 0x%x", chip_id);
	}
	// k_msleep(200);
	// }

	ft3438_chip_id = chip_id;

	return false;
}

static int ft3438_id_get(const struct device *dev)
{
	int r;
	r = ft3438_chip_id_get(dev);
	if (r < 0) {
		r = ft3438_boot_id_get(dev);
		if (r < 0) {
			// return r;
		}
		// return r;
		return 0;
	}

	return r;
}

/* * Protocol format:
 * Write: FF FF packet_len 51 len data[0] ... data[n] checksum
 * Read:  FF FF packet_len 50 addr len checksum
 */


#define FT3438_MAX_READ_LEN     56
#define CMD_WRITE_OP            0x51
#define CMD_READ_SETUP_OP       0x50

static struct k_spinlock hid_state_lock;
static uint32_t g_pending_read_len = 0;
static uint8_t  g_pending_buf[FT3438_HID_REPORT_SIZE] = {0};

static int ft3438_hid_set_report(const struct device *dev, uint8_t *data, uint32_t datalen)
{
    if (data == NULL || datalen < 5) {
        LOG_ERR("HID SET_REPORT payload too short");
        return -EINVAL;
    }

    uint8_t command = data[3];
    const struct ft3438_config *config = dev->config;

    /* Write operation */
    if (command == CMD_WRITE_OP) {
        if (datalen < 6) {
            return -EINVAL;
        }
        
        uint8_t i2c_payload_len = data[4];
        
        if (datalen < (6U + i2c_payload_len)) {
            LOG_ERR("HID write payload length mismatch");
            return -EINVAL;
        }

        uint8_t *i2c_payload = &data[5]; 
        return i2c_write_dt(&config->bus, i2c_payload, i2c_payload_len);
        
    /* Read Setup operation */
    } else if (command == CMD_READ_SETUP_OP) {
        if (datalen < 7) {
            return -EINVAL;
        }

        uint8_t cmd = data[4]; 
        uint8_t len = data[5]; 

        if (len > FT3438_MAX_READ_LEN) {
            LOG_ERR("Read length (%d) exceeds maximum allowed (%d)", len, FT3438_MAX_READ_LEN);
            return -EINVAL;
        }

        uint8_t local_buf[FT3438_HID_REPORT_SIZE];
        memset(local_buf, 0xFF, sizeof(local_buf));
		
        if (cmd == 0xFF) {
            int ret = i2c_read_dt(&config->bus, &local_buf[6], len);
            if (ret < 0) {
                LOG_ERR("read cmd 0x%02X fail ret: %d", cmd, ret);
                return ret;
            }
        } else {
            int ret = i2c_burst_read_dt(&config->bus, cmd, &local_buf[6], len);
            if (ret < 0) {
                LOG_ERR("read cmd 0x%02X fail ret: %d", cmd, ret);
                return ret;
            }
		}
        
        local_buf[0] = 0xFF;
        local_buf[1] = 0xFF;
        local_buf[2] = 0x40;  
        local_buf[3] = 0x50;  
        local_buf[4] = cmd;
        local_buf[5] = len;
        local_buf[62] = 0x00;

        k_spinlock_key_t key = k_spin_lock(&hid_state_lock);
        memcpy(g_pending_buf, local_buf, FT3438_HID_REPORT_SIZE);
		LOG_HEXDUMP_DBG(g_pending_buf, FT3438_HID_REPORT_SIZE, "eztool");
        g_pending_read_len = len;
        k_spin_unlock(&hid_state_lock, key);
        
        return 0; 
    }

    LOG_ERR("Unsupported Command ID: 0x%02X", command);
    return -ENOTSUP;
}

static int ft3438_hid_get_report(const struct device *dev, uint8_t *buf, uint32_t *len)
{
    k_spinlock_key_t key = k_spin_lock(&hid_state_lock);
    
    if (g_pending_read_len == 0) {
        k_spin_unlock(&hid_state_lock, key);
        *len = 0;
        return -ENODATA;
    }

    memcpy(buf, g_pending_buf, FT3438_HID_REPORT_SIZE);
    g_pending_read_len = 0; 
    
    k_spin_unlock(&hid_state_lock, key);
    
    *len = FT3438_HID_REPORT_SIZE; 
    
    return 0;
}

int ft3438_hid2std(const struct device *dev, int mode)
{
	const struct ft3438_config *config = dev->config;
	int ret = 0;
	uint8_t buf[3] = {0xEB, 0xAA, 0x09};
	uint8_t val[3];

	if (mode == 1) {
		/* Don't need delay */
		ret = i2c_write_read_dt(&config->bus, buf, 3, val, 3);
		if (ret < 0) {
			LOG_ERR("send hid2std cmd failed");
			return ret;
		}
	} else {
		ret = i2c_write_dt(&config->bus, buf, 3);
		if (ret < 0) {
			LOG_ERR("hid2std cmd write fail");
			return ret;
		}
		k_msleep(10);

		ret = i2c_read_dt(&config->bus, val, 3);
		if (ret < 0) {
			LOG_ERR("hid2std cmd read fail");
			return ret;
		}
	}

	if ((0xEB == val[0]) && (0xAA == val[1]) && (0x08 == val[2])) {
		LOG_INF("i2c hid change to i2c std successful");
	} else {
		LOG_INF("i2c hid change to i2c std not support or fail");
	}

	return false;
}

static int ft3438_enter_upgrade_mode(const struct device *dev)
{
	const struct ft3438_config *config = dev->config;
	int r;

	LOG_INF("send 0x%x and 0x%x to FW, reset to boot environment", FTS_UPGRADE_AA,
		FTS_UPGRADE_55);
	r = i2c_reg_write_byte_dt(&config->bus, FTS_REG_UPGRADE, FTS_UPGRADE_AA);
	if (r < 0) {
		LOG_ERR("write FC=0x%x fail", FTS_UPGRADE_AA);
		return r;
	}
	k_msleep(FTS_DELAY_UPGRADE_AA);

	r = i2c_reg_write_byte_dt(&config->bus, FTS_REG_UPGRADE, FTS_UPGRADE_55);
	if (r < 0) {
		LOG_ERR("write FC=0x%x fail", FTS_UPGRADE_55);
		return r;
	}
	k_msleep(FTS_DELAY_UPGRADE_RESET);
	return r;
}

static int ft3438_fwupg_check_flash_status(const struct device *dev, uint16_t flash_status,
					   int retries, int retries_delay)
{
	const struct ft3438_config *config = dev->config;
	int ret;
	uint16_t read_status;
	int i;
	uint8_t buf[2];
	// uint8_t cmd;

	LOG_INF("check flash status");
	for (i = 0; i < retries; i++) {
		ret = i2c_burst_read_dt(&config->bus, FTS_CMD_FLASH_STATUS, buf, sizeof(buf));
		// cmd = FTS_CMD_FLASH_STATUS;
		// ret = i2c_write_read_dt(&config->bus, &cmd, 1, buf, 2);
		if (ret < 0) {
			return ret;
		}

		read_status = sys_get_be16(buf);
		if (flash_status == read_status) {
			LOG_INF("flash status ok");
			return true;
		} else {
			LOG_ERR("loop flash status fail. flash:%04x, read:%04x, retries:%d",
				flash_status, read_status, i);
		}
		// watchdog_reload();
		k_msleep(retries_delay);
	}
	LOG_ERR("flash status fail. flash:%04x, read:%04x, retries:%d", flash_status, read_status,
		i);
	return ret;
}

static int ft3438_fwupg_erase(const struct device *dev, uint32_t delay)
{
	const struct ft3438_config *config = dev->config;
	int r;

	LOG_INF("erase now");
	uint8_t buf;
	buf = FTS_CMD_ERASE_APP;
	r = i2c_write_dt(&config->bus, &buf, sizeof(buf));
	if (r < 0) {
		LOG_ERR("erase cmd fail");
		return r;
	}
	k_msleep(delay);

	bool flag = ft3438_fwupg_check_flash_status(dev, FTS_CMD_FLASH_STATUS_ERASE_OK,
						    FTS_RETRIES_REASE, FTS_RETRIES_DELAY_REASE);
	if (!flag) {
		LOG_ERR("ecc flash status check fail");
		return -1;
	}
	return r;
}
#if 0
static int ft3438_ft5z8b_crc16_calc_host(uint16_t ecc_pre, const uint8_t *pbuf, uint32_t length)
{
	uint16_t ecc = ecc_pre;
	uint32_t i = 0;
    uint32_t j = 0;

	for ( i = 0; i < length; i += 2 ) {
        ecc ^= ((pbuf[i] << 8) | (pbuf[i + 1]));
        for (j = 0; j < 16; j ++) {
            if (ecc & 0x01)
                ecc = (uint16_t)((ecc >> 1) ^ AL2_FCS_COEF);
            else
                ecc >>= 1;
        }
    }
	return ecc;
}
#endif

static int ft3438_flash_write_buf(const struct device *dev, uint32_t saddr, const uint8_t *buf,
				  uint32_t len, uint32_t delay, uint16_t ecc_pre)
{
	const struct ft3438_config *config = dev->config;
	int ret;
	uint32_t i;
	uint32_t j;
	uint32_t packet_number;
	uint32_t packet_len;
	uint32_t addr;
	uint32_t offset;
	uint32_t remainder;
	uint32_t cmdlen;
	uint8_t packet_buf[FTS_FLASH_PACKET_SIZE + 6];
	int ecc_in_host;
	uint8_t cmd;
	uint8_t val[2];
	uint16_t read_status;
	uint16_t wr_ok;
	uint32_t flash_packet_size = FTS_FLASH_PACKET_SIZE;

	LOG_INF("write data to flash");
	if (!buf || !len || (len > 256 * 1024)) {
		LOG_ERR("buf/len(%d) is invalid", len);
		return -1;
	}

	LOG_INF("data buf start addr=0x%x, len=0x%x", saddr, len);
	packet_number = len / flash_packet_size;
	remainder = len % flash_packet_size;
	if (remainder > 0) {
		packet_number++;
	}
	packet_len = flash_packet_size;
	LOG_INF("write data, num:%d remainder:%d", packet_number, remainder);

	for (i = 0; i < packet_number; i++) {
		offset = i * flash_packet_size;
		addr = saddr + offset;

		/* last packet */
		if ((i == (packet_number - 1)) && remainder) {
			packet_len = remainder;

			packet_buf[0] = FTS_CMD_WRITE;
			packet_buf[1] = BYTE_OFF_16(addr);
			packet_buf[2] = BYTE_OFF_8(addr);
			packet_buf[3] = BYTE_OFF_0(addr);
			packet_buf[4] = BYTE_OFF_8(packet_len);
			packet_buf[5] = BYTE_OFF_0(packet_len);
			cmdlen = 6;
		}

		for (j = 0; j < packet_len; j++) {
			packet_buf[cmdlen + j] = buf[offset + j];
			ecc_pre ^= packet_buf[cmdlen + j];
		}

		ret = i2c_write_dt(&config->bus, packet_buf, packet_len + cmdlen);
		if (ret < 0) {
			LOG_ERR("app write fail");
			return ret;
		}
		k_msleep(delay);

		/* read status */
		wr_ok = 0x1000 + addr / packet_len;
		for (j = 0; j < 100; j++) {
			cmd = FTS_CMD_FLASH_STATUS;
			ret = i2c_write_read_dt(&config->bus, &cmd, 1, val, 2);
			read_status = (((uint16_t)val[0]) << 8) + val[1];
			/*  LOG_INF("%x %x", wr_ok, read_status); */
			if (wr_ok == read_status) {
				break;
			}
			k_msleep(1);
		}
		// watchdog_reload();
	}

	// ecc_in_host = ft3438_ft5z8b_crc16_calc_host(ecc_pre, buf, len);
	ecc_in_host = (int)ecc_pre;
	return ecc_in_host;
}

int ft3438_fwupg_ecc_cal(const struct device *dev, uint32_t saddr, uint32_t len)
{
	const struct ft3438_config *config = dev->config;
	int ret;
	// uint32_t i;
	uint32_t cmdlen = 7;
	uint8_t wbuf[7];
	uint8_t val[2];
	int ecc;
	// int ecc_len;
	uint32_t packet_num;
	uint32_t packet_len;
	uint32_t remainder;
	uint32_t addr;
	uint32_t offset;

	/* check sum init */
	wbuf[0] = FTS_CMD_ECC_INIT;
	ret = i2c_write_dt(&config->bus, wbuf, 1);
	if (ret < 0) {
		LOG_ERR("ecc init cmd write fail");
		return ret;
	}
	packet_num = 1;
	remainder = 0;
	packet_len = len;

	LOG_INF("ecc calc num:%d, remainder:%d", packet_num, remainder);

	/* send commond to start checksum */
	wbuf[0] = FTS_CMD_ECC_CAL;
	offset = 0;
	addr = saddr + offset;
	wbuf[1] = BYTE_OFF_16(addr);
	wbuf[2] = BYTE_OFF_8(addr);
	wbuf[3] = BYTE_OFF_0(addr);

	wbuf[4] = BYTE_OFF_16(packet_len);
	wbuf[5] = BYTE_OFF_8(packet_len);
	wbuf[6] = BYTE_OFF_0(packet_len);
	cmdlen = 7;

	LOG_INF("ecc calc startaddr:0x%04x, len:%d", addr, packet_len);
	ret = i2c_write_dt(&config->bus, wbuf, cmdlen);
	if (ret < 0) {
		LOG_ERR("ecc calc cmd write fail");
		return ret;
	}
	// watchdog_reload();
	k_msleep(packet_len / 256);

	/* read status if check sum is finished */
	bool bflag = ft3438_fwupg_check_flash_status(
		dev, FTS_CMD_FLASH_STATUS_ECC_OK, FTS_RETRIES_ECC_CAL, FTS_RETRIES_DELAY_ECC_CAL);
	if (!bflag) {
		LOG_ERR("ecc flash status read fail");
		return -1;
	}

	/* read out check sum */
	wbuf[0] = FTS_CMD_ECC_READ;
	ret = i2c_write_read_dt(&config->bus, wbuf, 1, val, 1);
	if (ret < 0) {
		LOG_ERR("ecc read cmd write fail");
		return ret;
	}
	// ecc = (int)((uint16_t)(val[0] << 8) + val[1]);
	ecc = (int)val[0];

	return ecc;
}

int ft3438_fwupg_reset_in_boot(const struct device *dev)
{
	const struct ft3438_config *config = dev->config;
	int ret;
	uint8_t cmd = 0x07;

	LOG_INF("reset in boot environment");
	ret = i2c_write_dt(&config->bus, &cmd, 1);
	if (ret < 0) {
		LOG_ERR("pram/rom/bootloader reset cmd write fail");
		return ret;
	}
	// board_touchpad_reset();

	k_msleep(FTS_DELAY_UPGRADE_RESET);
	return 0;
}

static int f3438_prepare_for_update(const struct device *dev)
{
	// const struct ft3438_config *config = dev->config;
	int ret;

	ret = ft3438_id_get(dev);

	// if (val == FT3438_CHIP_ID_H) {
	ret = ft3438_enter_upgrade_mode(dev);
	if (ret < 0) {
		LOG_ERR("fts_enter_upgrade_mode fail");
		return ret;
	}
	LOG_INF("fts_enter_upgrade_mode success");

	// ret = ft3438_boot_id_get(dev);
	// } else {
	// 	LOG_ERR("FTS_REG_CHIP_ID_H fail: %d", val);
	// }

	ret = ft3438_hid2std(dev, 0);

	return false;
}

int ft3438_update_error(const struct device *dev)
{
	const struct ft3438_config *config = dev->config;
	int ret;

	LOG_ERR("upgrade fail, reset to normal boot");
	ret = ft3438_fwupg_reset_in_boot(dev);
	if (ret < 0) {
		LOG_ERR("reset to normal boot fail");
	}
	// watchdog_reload();
	gpio_pin_interrupt_configure_dt(&config->int_gpio, GPIO_INT_EDGE_TO_INACTIVE);
	return EC_ERROR_INVAL;
}

int ft3438_update_write_offset_zero(const struct device *dev)
{
	const struct ft3438_config *config = dev->config;
	uint8_t cmd[4];
	uint32_t delay;
	size_t size_fect = CONFIG_TOUCHPAD_VIRTUAL_SIZE;
	int ret;

	gpio_pin_interrupt_configure_dt(&config->int_gpio, GPIO_INT_DISABLE);
	LOG_INF("prepare fw update");
	ret = f3438_prepare_for_update(dev);
	if (ret < 0) {
		return ret;
	}

	cmd[0] = FTS_CMD_APP_DATA_LEN_INCELL;
	cmd[1] = BYTE_OFF_16(size_fect);
	cmd[2] = BYTE_OFF_8(size_fect);
	cmd[3] = BYTE_OFF_0(size_fect);
	ret = i2c_write_dt(&config->bus, cmd, FTS_CMD_DATA_LEN_LEN);
	if (ret < 0) {
		LOG_ERR("data len cmd write fail");
		goto fw_reset;
	}

	cmd[0] = 0x09;
	cmd[1] = 0x0B;
	ret = i2c_write_dt(&config->bus, cmd, 2);
	if (ret < 0) {
		LOG_ERR("upgrade mode(09) cmd write fail");
		goto fw_reset;
	}
	// return EC_SUCCESS;
	//  watchdog_reload();

	delay = FTS_DELAY_ERASE_PAGE * (size_fect / FTS_SIZE_PAGE);
	ret = ft3438_fwupg_erase(dev, delay);
	if (ret < 0) {
		LOG_ERR("erase cmd write fail");
		goto fw_reset;
	}
	// watchdog_reload();
	return false;

fw_reset:
	return ft3438_update_error(dev);
}

int ft3438_update_write(const struct device *dev, int offset, int size, const uint8_t *data)
{
	const struct ft3438_config *config = dev->config;
	uint32_t start_addr;
	uint32_t delay;
	static int ecc_in_host;
	int ecc_in_tp;
	int ret;
	// int i = 0;

	LOG_DBG("offset: 0x%08x, size: %d", offset, size);
	LOG_HEXDUMP_DBG(data, 16, "data");
	// watchdog_reload();
	// return EC_SUCCESS;

	start_addr = offset;
	/* write app */
	delay = 1; //(FTS_FLASH_PACKET_SIZE / FTS_SIZE_PAGE) * 2;
	// k_msleep(5000);
	// return EC_SUCCESS;

	ecc_in_host = ft3438_flash_write_buf(dev, start_addr, data, size, delay, ecc_in_host);
	if (ecc_in_host < 0) {
		LOG_ERR("flash write fail");
		goto fw_reset;
	}
	if (offset + size == CONFIG_TOUCHPAD_VIRTUAL_SIZE) {
		/* ecc */
		// watchdog_reload();
		ecc_in_tp = ft3438_fwupg_ecc_cal(dev, 0, CONFIG_TOUCHPAD_VIRTUAL_SIZE);
		if (ecc_in_tp < 0) {
			LOG_ERR("ecc read fail");
			goto fw_reset;
		}

		LOG_INF("ecc in tp:0x%x, host:0x%x", ecc_in_tp, ecc_in_host);
		if (ecc_in_tp != ecc_in_host) {
			LOG_ERR("ecc check fail");
			goto fw_reset;
		}

		LOG_INF("upgrade success, reset to normal boot");
		ret = ft3438_fwupg_reset_in_boot(dev);
		if (ret < 0) {
			LOG_ERR("reset to normal boot fail");
		}
		ecc_in_host = 0;
		// watchdog_reload();
		k_msleep(200);
		gpio_pin_interrupt_configure_dt(&config->int_gpio, GPIO_INT_EDGE_TO_INACTIVE);
	}
	return EC_SUCCESS;

fw_reset:
	return ft3438_update_error(dev);
}

/* Configure GPIO sense for system off wakeup - called just before entering system off
 * Reference: NCS v3.1.1 buttons.c implementation
 */
static int ft3438_configure_wakeup_sense(const struct device *dev)
{
	const struct ft3438_config *config = dev->config;
	int err = 0;

	if(atomic_get(&system_wakeup_sense_configured)) {
		return 0;
	}

	(void)atomic_set(&system_wakeup_sense_configured, true);

#ifdef CONFIG_FT3438_INTERRUPT
	if (!gpio_is_ready_dt(&config->int_gpio)) {
		LOG_ERR("Interrupt GPIO controller device not ready");
		return -ENODEV;
	}

	/* Lock interrupts to prevent configuration from being overwritten */
	unsigned int key = irq_lock();

	/* Configure level-triggered sense for system off wakeup
	 * For system off mode, only level-triggered sense can wake up the system
	 * FT3438 INT pin is active low, so configure for level low to wake on touch
	 */
	gpio_flags_t wakeup_flags = GPIO_INT_LEVEL_LOW;

	err = gpio_pin_interrupt_configure_dt(&config->int_gpio, wakeup_flags);
	irq_unlock(key);

	if (err) {
		LOG_ERR("Cannot configure wakeup sense for ft3438 (err %d)", err);
	} else {
		LOG_INF("Configured wakeup sense for ft3438: pin %s:%u",
			config->int_gpio.port->name, config->int_gpio.pin);
	}
#endif /* CONFIG_FT3438_INTERRUPT */

	return err;
}

/* Set system power off flag - called when entering system off mode
 * Reference: NCS v3.1.1 buttons.c implementation
 */
int ft3438_set_power_off_flag(const struct device *dev, bool power_off)
{
	/* Set atomic flag to indicate system is entering power off mode
	 * This allows interrupt handler to detect and handle interrupt during
	 * power off sequence by rebooting instead of processing normally
	 */
	(void)atomic_set(&system_power_off, power_off);

	/* Configure wakeup sense just before entering system off mode
	 * This prevents premature wakeup during the power down sequence
	 */
	return ft3438_configure_wakeup_sense(dev);
}

/* Clear system power off flag - called on wakeup */
int ft3438_clear_power_off_flag(const struct device *dev)
{
	ARG_UNUSED(dev);

	(void)atomic_set(&system_wakeup_sense_configured, false);
	/* Clear system power off flag on wakeup */
	(void)atomic_set(&system_power_off, false);
	return 0;
}

static int ft3438_init(const struct device *dev)
{
	const struct ft3438_config *config = dev->config;
	struct ft3438_data *data = dev->data;
	int r;

	if (!device_is_ready(config->bus.bus)) {
		LOG_ERR("I2C controller device not ready");
		return -ENODEV;
	}

	data->dev = dev;

	k_work_init(&data->work, ft3438_work_handler);

	if (config->reset_gpio.port != NULL) {
		/* Enable reset GPIO and assert reset */
		r = gpio_pin_configure_dt(&config->reset_gpio, GPIO_OUTPUT_ACTIVE);
		if (r < 0) {
			LOG_ERR("Could not enable reset GPIO");
			return r;
		}
		/*
		 * Datasheet requires reset be held low 1 ms, or
		 * 1 ms + 100us if powering on controller. Hold low for
		 * 5 ms to be safe.
		 */
		k_sleep(K_MSEC(5));
		/* Pull reset pin high to complete reset sequence */
		r = gpio_pin_set_dt(&config->reset_gpio, 0);
		if (r < 0) {
			return r;
		}
	}

#ifdef CONFIG_FT3438_INTERRUPT
	if (!gpio_is_ready_dt(&config->int_gpio)) {
		LOG_ERR("Interrupt GPIO controller device not ready");
		return -ENODEV;
	}

	r = gpio_pin_configure_dt(&config->int_gpio, GPIO_INPUT);
	if (r < 0) {
		LOG_ERR("Could not configure interrupt GPIO pin");
		return r;
	}

	r = gpio_pin_interrupt_configure_dt(&config->int_gpio,
		GPIO_INT_EDGE_TO_INACTIVE);
	if (r < 0) {
		LOG_ERR("Could not configure interrupt GPIO interrupt.");
		return r;
	}

	gpio_init_callback(&data->int_gpio_cb, ft3438_isr_handler, BIT(config->int_gpio.pin));
	r = gpio_add_callback(config->int_gpio.port, &data->int_gpio_cb);
	if (r < 0) {
		LOG_ERR("Could not set gpio callback");
		return r;
	}
#else
	k_timer_init(&data->timer, ft3438_timer_handler, NULL);
	k_timer_start(&data->timer, K_MSEC(CONFIG_FT3438_PERIOD), K_MSEC(CONFIG_FT3438_PERIOD));
#endif

	r = ft3438_id_get(dev);

	ft3438_version_get(dev);

	r = pm_device_runtime_enable(dev);
	if (r < 0 && r != -ENOTSUP) {
		LOG_ERR("Failed to enable runtime power management");
		return r;
	}

	return 0;
}

static int ft3438_sample_fetch(const struct device *dev, enum sensor_channel chan)
{
	if (unlikely(chan != SENSOR_CHAN_ALL)) {
		return -ENOTSUP;
	}

	struct ft3438_data *data = dev->data;
	struct ft3438_i2c_std_data ft3438_raw_data;
	int r;

	// if (unlikely(!data->ready)) {
	// 	LOG_INF("Device is not initialized yet");
	// 	return -EBUSY;
	// }

	const struct ft3438_config *config = dev->config;
	r = i2c_burst_read_dt(&config->bus, REG_DEBUG, (uint8_t *)&ft3438_raw_data,
			      FT3438_I2C_STD_SIZE);
	if (r < 0) {
		return r;
	}

	if (ft3438_raw_data.debug != FT3438_DEBUG_VALID) {
		LOG_INF("debug != FT3438_DEBUG_VALID");
		return -ENODATA;
	}

	if (ft3438_raw_data.points > FT3438_MAX_POINTS) {
		LOG_INF("points > FT3438_MAX_POINTS");
		return -ENODATA;
	}

	memcpy(&data->ft3438_raw_data, &ft3438_raw_data, sizeof(struct ft3438_i2c_std_data));

	// LOG_HEXDUMP_INF((uint8_t *)&ft3438_raw_data, FT3438_I2C_STD_SIZE, "ft3438_raw_data");
	// LOG_INF("points: %d, tip: %d", ft3438_raw_data.points,
	// ft3438_raw_data.ft3438_finger_data[0].status);

	return 0;
}

static int ft3438_channel_get(const struct device *dev, enum sensor_channel chan,
			      struct sensor_value *val)
{
	struct ft3438_data *data = dev->data;

	switch (chan) {
	case SENSOR_CHAN_ALL:
		val = (struct sensor_value *)&data->ft3438_raw_data;
		break;

	default:
		return -ENOTSUP;
	}

	return 0;
}

static int ft3438_trigger_set(const struct device *dev, const struct sensor_trigger *trig,
			      sensor_trigger_handler_t handler)
{
	struct ft3438_data *data = dev->data;
	const struct ft3438_config *config = dev->config;
	int err;

	if (unlikely(trig->type != SENSOR_TRIG_DATA_READY)) {
		return -ENOTSUP;
	}

	if (unlikely(trig->chan != SENSOR_CHAN_ALL)) {
		return -ENOTSUP;
	}

	// if (unlikely(!data->ready)) {
	// 	LOG_INF("Device is not initialized yet");
	// 	return -EBUSY;
	// }

	k_spinlock_key_t key = k_spin_lock(&data->lock);

	if (handler) {
		err = gpio_pin_interrupt_configure_dt(&config->int_gpio, GPIO_INT_EDGE_TO_INACTIVE);
	} else {
		err = gpio_pin_interrupt_configure_dt(&config->int_gpio, GPIO_INT_DISABLE);
	}

	if (!err) {
		data->data_ready_handler = handler;
	}

	k_spin_unlock(&data->lock, key);

	return err;
}

static int ft3438_attr_set(const struct device *dev, enum sensor_channel chan,
			   enum sensor_attribute attr, const struct sensor_value *val)
{
	// struct ft3438_data *data = dev->data;
	int err;

	if (unlikely(chan != SENSOR_CHAN_ALL)) {
		return -ENOTSUP;
	}

	// if (unlikely(!data->ready)) {
	// 	LOG_INF("Device is not initialized yet");
	// 	return -EBUSY;
	// }

	switch ((uint32_t)attr) {
	case FT3438_ATTR_DFU:
	{	struct ft3438_dfu_header *ft3438_dfu_header = (struct ft3438_dfu_header *)val;
		err = ft3438_update_write(dev, ft3438_dfu_header->offset, ft3438_dfu_header->size,
					  ft3438_dfu_header->data);
		// err = ft3438_update_write(dev, 0, sizeof(fts_fw), fts_fw);
		break;
	}

	case FT3438_ATTR_DFU_PRE:
		err = ft3438_update_write_offset_zero(dev);
		break;

	case FT3438_ATTR_PMOD:
	{	uint8_t reg_val;
		if (val->val1)
		{
			reg_val = PMOD_HIBERNATE;
		} else {
			reg_val = PMOD_RESUME;
		}
		const struct ft3438_config *config = dev->config;
		err = i2c_reg_write_byte_dt(&config->bus, REG_G_PMODE, reg_val);
		break;
	}
	case FT3438_ATTR_EZTOOL:
		LOG_HEXDUMP_DBG(val, FT3438_HID_REPORT_SIZE, "eztool");
		err = ft3438_hid_set_report(dev, (uint8_t *)val, (uint32_t)FT3438_HID_REPORT_SIZE);
		break;
	default:
		LOG_ERR("Unknown attribute");
		return -ENOTSUP;
	}

	return err;
}

/*uint8_t ft3438_get_fw_version(const struct device *dev)
{
	ft3438_version_get(dev);
	return ft3438_fw_version;
}*/

uint16_t ft3438_get_fw_version_test(void)
{
	return ft3438_fw_version;
}

uint16_t ft3438_get_chip_id(void)
{
	return ft3438_chip_id;
}

static int ft3438_attr_get(const struct device *dev, enum sensor_channel chan,
			    enum sensor_attribute attr,
			    struct sensor_value *val)
{
	// struct ft3438_data *data = dev->data;
	int err;

	if (unlikely(chan != SENSOR_CHAN_ALL)) {
		return -ENOTSUP;
	}

	// if (unlikely(!data->ready)) {
	// 	LOG_INF("Device is not initialized yet");
	// 	return -EBUSY;
	// }
	LOG_INF("attr get: %d", (uint32_t)attr);
	switch ((uint32_t)attr) {
	// case FT3438_ATTR_DFU:
	// 	struct ft3438_dfu_header *ft3438_dfu_header = val;
	// 	err = ft3438_update_write(dev, ft3438_dfu_header->offset, ft3438_dfu_header->size, ft3438_dfu_header->data);
	// 	// err = ft3438_update_write(dev, 0, sizeof(fts_fw), fts_fw);
	// 	break;

	// case FT3438_ATTR_DFU_PRE:
	// 	err = ft3438_update_write_offset_zero(dev);
	// 	break;

	// case FT3438_ATTR_PMOD:
	// 	uint8_t reg_val;
	// 	if (val->val1)
	// 	{
	// 		reg_val = PMOD_HIBERNATE;
	// 	} else {
	// 		reg_val = PMOD_RESUME;
	// 	}
	// 	const struct ft3438_config *config = dev->config;
	// 	err = i2c_reg_write_byte_dt(&config->bus, REG_G_PMODE, reg_val);
	// 	break;
	
	case FT3438_ATTR_EZTOOL:
	{	size_t len = FT3438_HID_REPORT_SIZE;
		err = ft3438_hid_get_report(dev, (uint8_t *)val, &len);
		LOG_HEXDUMP_DBG(val, FT3438_HID_REPORT_SIZE, "eztool");
		break;
	}

	default:
		LOG_ERR("Unknown attribute");
		return -ENOTSUP;
	}

	return err;
}

#ifdef CONFIG_PM_DEVICE
static int ft3438_pm_action(const struct device *dev, enum pm_device_action action)
{
	const struct ft3438_config *config = dev->config;
#ifndef CONFIG_FT3438_INTERRUPT
	struct ft3438_data *data = dev->data;
#endif
	int ret;

	if (config->reset_gpio.port == NULL) {
		return -ENOTSUP;
	}

	LOG_INF("ft3438_pm_action: %d", action);

	switch (action) {
	case PM_DEVICE_ACTION_SUSPEND:
		ret = i2c_reg_write_byte_dt(&config->bus, REG_G_PMODE, PMOD_HIBERNATE);
		if (ret < 0) {
			return ret;
		}

#ifndef CONFIG_FT3438_INTERRUPT
		k_timer_stop(&data->timer);
#endif
		break;
	case PM_DEVICE_ACTION_RESUME:
		ret = gpio_pin_set_dt(&config->reset_gpio, 1);
		if (ret < 0) {
			return ret;
		}

		k_sleep(K_MSEC(5));

		ret = gpio_pin_set_dt(&config->reset_gpio, 0);
		if (ret < 0) {
			return ret;
		}

#ifndef CONFIG_FT3438_INTERRUPT
		k_timer_start(&data->timer, K_MSEC(CONFIG_FT3438_PERIOD),
			      K_MSEC(CONFIG_FT3438_PERIOD));
#endif
		break;
	default:
		return -ENOTSUP;
	}

	return 0;
}
#endif

static const struct sensor_driver_api ft3438_driver_api = {
	.sample_fetch = ft3438_sample_fetch,
	.channel_get = ft3438_channel_get,
	.trigger_set = ft3438_trigger_set,
	.attr_set = ft3438_attr_set,
	.attr_get     = ft3438_attr_get,
#ifdef CONFIG_SENSOR_ASYNC_API1
	.submit = ft3438_submit,
// .get_decoder = ft3438_get_decoder,
#endif
};

#ifdef CONFIG_SENSOR_ASYNC_API1
#define FT3438_DEFINE_RTIO(inst)                                                                   \
	I2C_DT_IODEV_DEFINE(ft3438_iodev_##inst, DT_DRV_INST(inst));                               \
	RTIO_DEFINE(ft3438_rtio_ctx_##inst, 8, 8);
#endif

#define FT3438_INIT(inst)                                                                          \
	IF_ENABLED(CONFIG_SENSOR_ASYNC_API1, (FT3438_DEFINE_RTIO(inst)));                            \
	PM_DEVICE_DT_INST_DEFINE(inst, ft3438_pm_action);                                          \
                                                                                                   \
	static const struct ft3438_config ft3438_config_##inst = {                                 \
		.bus = I2C_DT_SPEC_INST_GET(inst),                                                 \
		.reset_gpio = GPIO_DT_SPEC_INST_GET_OR(inst, reset_gpios, {0}),                    \
		IF_ENABLED(CONFIG_FT3438_INTERRUPT,				\
		(.int_gpio = GPIO_DT_SPEC_INST_GET(inst, int_gpios),)) };                  \
                                                                                                   \
	static struct ft3438_data ft3438_data_##inst = {                                           \
		IF_ENABLED(CONFIG_SENSOR_ASYNC_API1, \
		(.rtio = {									   \
			.iodev = &ft3438_iodev_##inst,						   \
			.ctx = &ft3438_rtio_ctx_##inst,					   \
		},)) };    \
                                                                                                   \
	DEVICE_DT_INST_DEFINE(inst, ft3438_init, PM_DEVICE_DT_INST_GET(inst), &ft3438_data_##inst, \
			      &ft3438_config_##inst, POST_KERNEL, CONFIG_SENSOR_INIT_PRIORITY,     \
			      &ft3438_driver_api);

DT_INST_FOREACH_STATUS_OKAY(FT3438_INIT)
