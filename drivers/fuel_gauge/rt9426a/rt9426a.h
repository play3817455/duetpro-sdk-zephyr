/**
 * SPDX-FileCopyrightText: Copyright Dachtire <Dachtire@gmail.com>
 *
 * SPDX-License-Identifier: Apache-2.0
 */

#ifndef ZEPHYR_DRIVERS_FUELGAUGE_RT9426A_GAUGE_H_
#define ZEPHYR_DRIVERS_FUELGAUGE_RT9426A_GAUGE_H_

#include <zephyr/kernel.h>

enum rt9426a_regs {
	RT9426A_CONTROL = 0x00, /* R/W */
	RT9426A_REG_RSVD = 0x02,
	RT9426A_CURRENT = 0x04,              /* R/O, Unit: mA, Range: -32768..32767 */
	RT9426A_TEMPERATURE = 0x06,          /* R/O, Unit: 0.1 K, Range: 0..65535 */
	RT9426A_VOLTAGE = 0x08,              /* R/O, Unit: mV, Range: 0..65535 */
	RT9426A_FLAG1 = 0x0A,                /* R/O, Unit: ---, Range: --- */
	RT9426A_FLAG2 = 0x0C,                /* R/O, Unit: ---, Range: --- */
	RT9426A_DEVICE_ID_ADDR = 0x0E,            /* R/O, Unit: ASCII, Range: --- */
	RT9426A_REMAINING_CAPACITY = 0x10,   /* R/O, Unit: mAh, Range: 0..65535 */
	RT9426A_FULL_CHARGE_CAPACITY = 0x12, /* R/O, Unit: mAh, Range: 0..65535 */
	RT9426A_AVERAGE_CURRENT = 0x14,      /* R/O, Unit: mA, Range: -32768..32767 */
	RT9426A_TIME_TO_EMPTY = 0x16,        /* R/O, Unit: minutes, Range: 0..65535 */
	RT9426A_DUMMY = 0x1E,
	RT9426A_VERSION = 0x20,              /* R/O, Unit: ASCII, Range: --- */
	RT9426A_VGCOMP12 = 0x24,             /* R/O, Unit: minutes, Range: 0..65535 */
	RT9426A_VGCOMP34 = 0x26,             /* R/O, Unit: minutes, Range: 0..65535 */
	RT9426A_INTERNAL_TEMPERATURE = 0x28, /* R/O, Unit: 0.1 K, Range: 0..65535 */
	RT9426A_CYCLE_COUNT = 0x2A,          /* R/O, Unit: cycles, Range: 0..65535 */
	RT9426A_STATE_OF_CHARGE = 0x2C,      /* R/O, Unit: percent, Range: 0..100 */
	RT9426A_STATE_OF_HEALTH = 0x2E,      /* R/O, Unit: percent, Range: 0..100 */
	RT9426A_FLAG3 = 0x30,                /* R/O, Unit: ---, Range: --- */
	RT9426A_IRQ = 0x36,                  /* R/O, Unit: ---, Range: 0..65535 */
	RT9426A_DESIGN_CAPACITY = 0x3C,      /* R/O, Unit: mAh, Range: 0..65535 */
	RT9426A_EXTENDED_CONTROL = 0x3E,     /* W/O */
	// RT9426A_EXTENDED_REG_0 = 0x40,       /* R/W */
	// RT9426A_EXTENDED_REG_2 = 0x42,       /* R/W */
	// RT9426A_EXTENDED_REG_4 = 0x44,       /* R/W */
	// RT9426A_EXTENDED_REG_6 = 0x46,       /* R/W */
	// RT9426A_EXTENDED_REG_8 = 0x48,       /* R/W */
	// RT9426A_EXTENDED_REG_A = 0x4A,       /* R/W */
	// RT9426A_EXTENDED_REG_C = 0x4C,       /* R/W */
	// RT9426A_EXTENDED_REG_E = 0x4E,       /* R/W */
	RT9426A_EXTENDED_SWINDOW1 = 0x40,
	RT9426A_EXTENDED_SWINDOW2 = 0x42,
	RT9426A_EXTENDED_SWINDOW3 = 0x44,
	RT9426A_EXTENDED_SWINDOW4 = 0x46,
	RT9426A_EXTENDED_SWINDOW5 = 0x48,
	RT9426A_EXTENDED_SWINDOW6 = 0x4A,
	RT9426A_EXTENDED_SWINDOW7 = 0x4C,
	RT9426A_EXTENDED_SWINDOW8 = 0x4E,
	RT9426A_EXTENDED_SWINDOW9 = 0x50,
	RT9426A_EXTENDED_PAGE_CHECKSUM = 0x50,  /* R/W */
	RT9426A_AVERAGE_VOLTAGE = 0x64,         /* R/O, Unit: mV, Range: 0..65535 */
	RT9426A_AVERAGE_TEMPERATURE = 0x66,     /* R/O, Unit: 0.1 K, Range: 0..65535 */
	RT9426A_EXTENDED_TOTAL_CHECKSUM = 0x68, /* R/W */
	RT9426A_REG_RSVD0x7E = 0x7E,
};

enum rt9426a_opcfg1_temp_pfc {
	RT9426A_OPCFG1_TEMP_PFC_HIGH_NTC_LOW_INTERNAL,
	RT9426A_OPCFG1_TEMP_PFC_HIGH_NTC_LOW_EXTERNAL,
	RT9426A_OPCFG1_TEMP_PFC_LOW_NTC_HIGH_INTERNAL,
	RT9426A_OPCFG1_TEMP_PFC_LOW_NTC_HIGH_EXTERNAL,
};

volatile struct __attribute__((__packed__)) RT9426A_OPCFG1_REG {
	uint8_t AI_FLTR : 2;
	uint8_t AV_FLTR : 2;
	uint8_t AT_FLTR : 2;
	uint8_t RS_SEL : 2;
	uint8_t RESERVED : 4;
	uint8_t TEMP_PFC : 2;
	uint8_t TEMP_SRC : 2;
};

volatile struct __attribute__((__packed__)) RT9426A_OPCFG2_REG {
	uint8_t BD_PRES_EN : 1;
	uint8_t RESERVED : 1;
	uint8_t BD_RTDET_EN : 1;
	uint8_t FST_RSP_EN : 1;
	uint8_t SHDN_LOW_EN : 1;
	uint8_t SHDN_EN : 1;
	uint8_t SLP_EN : 1;
	uint8_t AUTO_SLP_EN : 1;
	uint8_t OT_CURR_BASE : 1;
	uint8_t SC_EN : 1;
	uint8_t TEMP_CHNG_EN : 1;
	uint8_t CURR_IRQ_EN : 1;
	uint8_t BD_IRQ_EN : 1;
	uint8_t SOC_IRQ_EN : 1;
	uint8_t VOL_IRQ_EN : 1;
	uint8_t TEMP_IRQ_EN : 1;
};

volatile struct __attribute__((__packed__)) RT9426A_IRQ_REG {
	uint8_t US_IRQ : 1;
	uint8_t UV_IRQ : 1;
	uint8_t OV_IRQ : 1;
	uint8_t OTD_IRQ : 1;
	uint8_t OTC_IRQ : 1;
	uint8_t BSA_IRQ : 1;
	uint8_t SC_IRQ : 1;
	uint8_t ODC_IRQ : 1;
	uint8_t OCC_IRQ : 1;
	uint8_t TC_IRQ : 1;
	uint8_t RESERVED : 6;
};

volatile struct __attribute__((__packed__)) RT9426A_FLAG3_REG {
	uint8_t EXTEND_ACS : 1;
	uint8_t RESERVED1 : 2;
	uint8_t GAUGE_BUSY : 1;
	uint8_t TBL_IS_PRM : 1;
	uint8_t RESERVED2 : 1;
	uint8_t SC : 1;
	uint8_t BSA : 1;
	uint8_t RI : 1;
	uint8_t RESERVED3 : 4;
	uint8_t TC : 1;
	uint8_t QS_SRC : 2;
};

#endif
