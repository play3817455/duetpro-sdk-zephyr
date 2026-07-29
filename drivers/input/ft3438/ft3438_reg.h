/*
 * Copyright (c) 2020,2023 NXP
 * Copyright (c) 2020 Mark Olsson <mark@markolsson.se>
 * Copyright (c) 2020 Teslabs Engineering S.L.
 *
 * SPDX-License-Identifier: Apache-2.0
 */

#ifndef ZEPHYR_DRIVERS_SENSOR_FT3438_REG_H_
#define ZEPHYR_DRIVERS_SENSOR_FT3438_REG_H_

/* FT3438 used registers */
#define REG_DEBUG		0x00U
#define REG_BUTTON_STATUS		0x01U
#define REG_TD_STATUS		0x02U
#define REG_P1_XH		0x03U
#define REG_P1_Pressure		0x07U
#define REG_P1_AREA		0x08U
#define REG_P2_XH		0x09U
#define REG_P3_XH		0x0fU
#define REG_P4_XH		0x15U
#define REG_P5_XH		0x1bU
#define REG_G_PMODE		0xA5U
#define REG_PN_SIZE		0x06U

/* REG_TD_STATUS: Touch points. */
#define TOUCH_POINTS_POS	0U
#define TOUCH_POINTS_MSK	0x0FU

/* REG_Pn_XH: Events. */
#define EVENT_POS		6U
#define EVENT_MSK		0x03U

#define EVENT_PRESS_DOWN	0x00U
#define EVENT_LIFT_UP		0x01U
#define EVENT_CONTACT		0x02U
#define EVENT_NONE		0x03U

/* REG_Pn_YH: Touch ID */
#define TOUCH_ID_POS		4U
#define TOUCH_ID_MSK		0xF0U
#define TOUCH_STATUS_MSK		0xC0U

#define TOUCH_ID_INVALID	0x0FU

/* REG_Pn_XH and REG_Pn_YH: Position */
#define POSITION_H_MSK		0x0FU

/* REG_G_PMODE: Power Consume Mode */
#define PMOD_HIBERNATE		0x03U
#define PMOD_RESUME		0x00U

#define FT3438_CHIP_ID_H  0x54
#define FT3438_CHIP_ID_L  0x52
#define FT3438_CHIP_ID ((FT3438_CHIP_ID_H << 8) | FT3438_CHIP_ID_L)

#define FT3438_BOOT_ID_H  0x54
#define FT3438_BOOT_ID_L  0x5e
#define FT3438_BOOT_ID ((FT3438_BOOT_ID_H << 8) | FT3438_BOOT_ID_L)

#define FTS_VENDOR_ID  0x2808

#define FTS_REG_UPGRADE                             0xFC
#define FTS_UPGRADE_AA                              0xAA
#define FTS_UPGRADE_55                              0x55
#define FTS_UPGRADE_88                              0x88
#define FTS_DELAY_UPGRADE_AA                        10
#define FTS_DELAY_UPGRADE_RESET                     80
#define FTS_UPGRADE_LOOP                            10
#define FTS_CMD_ERASE_APP                           0x61
#define FTS_CMD_FLASH_STATUS_ECC_OK                 0xF055
#define FTS_CMD_FLASH_STATUS_ERASE_OK               0xF0AA
#define FTS_RETRIES_REASE                           50
#define FTS_RETRIES_DELAY_REASE                     400
#define FTS_CMD_FLASH_STATUS                        0x6A
#define FTS_CMD_WRITE                               0xBF
#define FTS_REG_CHIP_ID_H                           0xA3
#define FTS_REG_FW_VER                              0xA6
#define FTS_REG_FW_DBG_VER                          0xAD
#define FTS_REG_CHIP_ID_L                           0x9F
#define FTS_REG_BOOT_ID                             0x90
#define FTS_CMD_ECC_INIT                            0x64
#define FTS_CMD_ECC_CAL                             0x65
#define FTS_CMD_ECC_READ                            0x66
#define FTS_RETRIES_ECC_CAL                         10
#define FTS_RETRIES_DELAY_ECC_CAL                   50
#define FTS_REG_POWER_MODE                          0xA5
#define FTS_CMD_FLASH_MODE                          0x09
#define FLASH_MODE_WRITE_FLASH_VALUE                0x0A
#define FLASH_MODE_UPGRADE_VALUE                    0x0B
#define FTS_CMD_APP_DATA_LEN_INCELL                 0xB0
#define FTS_CMD_DATA_LEN_LEN                        4
#define FTS_DELAY_ERASE_PAGE            6
#define FTS_SIZE_PAGE                   256
#define FTS_FLASH_PACKET_SIZE           128//1024//max 2048
#define AL2_FCS_COEF                ((1 << 15) + (1 << 10) + (1 << 3))

#define FTS_TOUCH_DOWN                      0
#define FTS_TOUCH_UP                        1
#define FTS_TOUCH_CONTACT                   2
#define EVENT_DOWN(flag)                    ((FTS_TOUCH_DOWN == flag) || (FTS_TOUCH_CONTACT == flag))
#define EVENT_UP(flag)                      (FTS_TOUCH_UP == flag)

#define BYTE_OFF_0(x)           (uint8_t)((x) & 0xFF)
#define BYTE_OFF_8(x)           (uint8_t)(((x) >> 8) & 0xFF)
#define BYTE_OFF_16(x)          (uint8_t)(((x) >> 16) & 0xFF)
#define BYTE_OFF_24(x)          (uint8_t)(((x) >> 24) & 0xFF)

// uint8_t fts_fw[] = {
// 	// #include "FT3438_FMA460CBMA1_V02_D01_20251208_app.i"
// };

// #define CONFIG_TOUCHPAD_VIRTUAL_SIZE sizeof(fts_fw)
#define CONFIG_TOUCHPAD_VIRTUAL_SIZE FT3438_APP_BIN_SIZE
#define EC_SUCCESS false
#define EC_ERROR_INVAL true

#define FT3438_DEBUG_INVALID 0xffU
#define FT3438_DEBUG_VALID 0x00U
#define FT3438_COORDS_INVALID 0x0U
#define FT3438_UNKNOWN_INVALID 0x3U
#define FT3438_BUTTON_INVALID 0xffU
#define FT3438_PN_H_INVALID 0xfU
#define FT3438_INVALID_VAL_BOOTLOADER 0xefU

#endif /* ZEPHYR_DRIVERS_SENSOR_FT3438_REG_H_ */
