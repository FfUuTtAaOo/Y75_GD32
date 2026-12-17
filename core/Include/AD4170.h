/***************************************************************************//**
 *   @file   AD4170.h
 *   @brief  AD4170 / AD4171 / AD4172 / AD4190 系列 24 位 Sigma-Delta ADC 驱动头文件
 *   @note   自包含版本：不依赖任何外部框架（已剥离 no-OS）。
 *           底层 SPI / GPIO / 延时通过 ad4170_port 结构体中的函数指针由用户实现。
 *
 *           当前默认目标器件：**AD4190-8**（8 差分 / 16 单端，最高 62.5 kSPS）。
 *           AD4190 系列与 AD4170 系列寄存器兼容，共用同一套驱动；
 *           若要换成 AD4170 等其它型号，修改 ad4170_get_default_init_param()
 *           中的 ip->id 即可。
 *
 * ---------------------------------------------------------------------------
 * 移植步骤（只需 3 步）：
 *   1. 实现 struct ad4170_port 里的 spi_xfer / delay_us / delay_ms（必需），
 *      rdy_read（强烈推荐，接 DIG_AUX1 引脚）；
 *   2. 定义一个 struct ad4170_dev 变量（静态或全局，约 800 字节，不要放栈上）；
 *   3. 调用 ad4170_init_default() 或 ad4170_init() 完成初始化，然后采集。
 *
 * 最简示例：
 *   static struct ad4170_dev adc;               // 全局，避免占用栈
 *   struct ad4170_port port = {
 *       .spi_xfer = my_spi_xfer,  .rdy_read = my_rdy_read,
 *       .delay_us = my_delay_us,  .delay_ms = my_delay_ms,
 *   };
 *   if (ad4170_init_default(&adc, &port) == AD4170_OK) {
 *       uint32_t code;
 *       ad4170_read24(&adc, &code, 1);          // 采集 1 个样本
 *       float volt;
 *       ad4170_code_to_voltage(&adc, 0, code, &volt);
 *   }
 * ---------------------------------------------------------------------------
 *
 *   基于 Analog Devices no-OS 官方驱动改写（保留原有寄存器定义与算法）。
 *   Original: Copyright 2020, 2023(c) Analog Devices, Inc.
 *
 *   Redistribution and use in source and binary forms, with or without
 *   modification, are permitted provided that the following conditions are met:
 *   1. Redistributions of source code must retain the above copyright notice,
 *      this list of conditions and the following disclaimer.
 *   2. Redistributions in binary form must reproduce the above copyright notice,
 *      this list of conditions and the following disclaimer in the documentation
 *      and/or other materials provided with the distribution.
 *   3. Neither the name of Analog Devices, Inc. nor the names of its
 *      contributors may be used to endorse or promote products derived from
 *      this software without specific prior written permission.
 *
 *   THIS SOFTWARE IS PROVIDED BY ANALOG DEVICES, INC. "AS IS" AND ANY EXPRESS OR
 *   IMPLIED WARRANTIES ARE DISCLAIMED. IN NO EVENT SHALL ANALOG DEVICES, INC.
 *   BE LIABLE FOR ANY DIRECT, INDIRECT, INCIDENTAL, SPECIAL, EXEMPLARY, OR
 *   CONSEQUENTIAL DAMAGES ARISING IN ANY WAY OUT OF THE USE OF THIS SOFTWARE.
 *******************************************************************************/
#ifndef AD4170_H_
#define AD4170_H_

#include <stdint.h>
#include <stdbool.h>
#include <stddef.h>

#ifdef __cplusplus
extern "C" {
#endif

/* ========================================================================== */
/* 一、返回码（负值，沿用 errno 风格数值，便于理解）                            */
/* ========================================================================== */
#define AD4170_OK              (0)
#define AD4170_ERR             (-1)     /* 一般错误 */
#define AD4170_ERR_INVAL       (-22)    /* 参数非法 */
#define AD4170_ERR_ACCES       (-13)    /* 当前模式下不允许该操作 */
#define AD4170_ERR_BADMSG      (-74)    /* CRC 校验失败 */
#define AD4170_ERR_TIMEDOUT    (-110)   /* 等待 RDY 超时 */
#define AD4170_ERR_FAULT       (-14)    /* 器件 ID / 状态异常 */
#define AD4170_ERR_NOSUP       (-95)    /* 功能未支持（如未接 RDY 引脚） */
#define AD4170_ERR_COMM        (-70)    /* SPI 同步丢失 */
#define AD4170_ERR_NOMEM       (-12)    /* 内存不足 */

/* ========================================================================== */
/* 二、移植层接口 —— 唯一需要用户实现的部分                                     */
/* ========================================================================== */

/**
 * @brief 底层硬件访问接口（由用户实现并填充）
 *
 * 所有回调函数返回 AD4170_OK(0) 表示成功，负值表示失败。
 * user 指针原样传回，可用来携带 SPI 句柄、GPIO 端口等信息。
 */
struct ad4170_port {
	/**
	 * @brief SPI 全双工传输（必需）
	 * @param user  用户私有数据
	 * @param tx    发送缓冲区（不能为 NULL）
	 * @param rx    接收缓冲区（可为 NULL，表示丢弃读到的数据）
	 * @param len   传输字节数
	 * @return 0 成功，负值失败
	 * @note  CS 必须在整个传输期间保持有效（低电平），由本回调内部处理，
	 *        即"拉低 CS -> 收发 len 字节 -> 拉高 CS"。
	 *        AD4170 要求 CPOL=0 / CPHA=1 (SPI Mode 1) 或 Mode 3，
	 *        具体见数据手册；建议先用低速（1~2MHz）调通。
	 */
	int (*spi_xfer)(void *user, const uint8_t *tx, uint8_t *rx, uint16_t len);

	/**
	 * @brief 读取 RDY 引脚电平（推荐）
	 * @param user  用户私有数据
	 * @param level 输出：0 = 低电平（数据就绪），1 = 高电平（转换中）
	 * @return 0 成功，负值失败
	 * @note  对应 AD4170 的 DIG_AUX1 引脚（需配置为 AD4170_DIG_AUX1_RDY）。
	 *        若硬件未连接该引脚，可置为 NULL，驱动会自动改用读状态寄存器轮询
	 *        （速度较慢，但无需额外接线）。
	 */
	int (*rdy_read)(void *user, uint8_t *level);

	/**
	 * @brief 控制 SYNC_IN 引脚（可选）
	 * @param user  用户私有数据
	 * @param level 0 = 拉低（同步有效，低有效），1 = 拉高
	 * @return 0 成功，负值失败；未接该引脚时请置 NULL
	 */
	int (*sync_write)(void *user, uint8_t level);

	/**
	 * @brief 控制 DIG_AUX2 引脚（可选，用于 DAC 的 LDAC / 硬件 Toggle）
	 * 未使用 DAC 硬件触发时置 NULL 即可。
	 */
	int (*aux2_write)(void *user, uint8_t level);

	/** @brief 微秒延时（必需） */
	void (*delay_us)(uint32_t us);

	/** @brief 毫秒延时（必需） */
	void (*delay_ms)(uint32_t ms);

	/** @brief 用户私有数据，会原样传回给上述所有回调 */
	void *user;
};

/* ========================================================================== */
/* 三、通用位操作宏                                                            */
/* ========================================================================== */
#if defined(__GNUC__) || defined(__clang__)
#define AD4170_FFS32(x) __builtin_ffs((int)(x))
#else
static inline int ad4170_ffs32_fallback(uint32_t x)
{
	int i;
	for (i = 1; i <= 32; i++)
		if (x & (1u << (i - 1)))
			return i;
	return 0;
}
#define AD4170_FFS32(x) ad4170_ffs32_fallback((uint32_t)(x))
#endif

#define AD4170_BIT(nr)          (1UL << (nr))
#define AD4170_GENMASK(h, l)    (((~0UL) << (l)) & (~0UL >> (31 - (h))))
#define AD4170_ARRAY_SIZE(a)    (sizeof(a) / sizeof((a)[0]))

/** 把 val 按 mask 的位域位置左移并掩码 */
#define ad4170_field_prep(mask, val) \
	(((uint32_t)(val) << (AD4170_FFS32((uint32_t)(mask)) - 1)) & (uint32_t)(mask))

/** 把寄存器值按 mask 取出并右移到最低位 */
#define ad4170_field_get(mask, val) \
	(((uint32_t)(val) & (uint32_t)(mask)) >> (AD4170_FFS32((uint32_t)(mask)) - 1))

/* ========================================================================== */
/* 四、传输长度与寄存器地址定义                                                 */
/* ========================================================================== */
#define AD4170_R1B              (1ul << 16)
#define AD4170_R2B              (2ul << 16)
#define AD4170_R3B              (3ul << 16)
#define AD4170_R4B              (4ul << 16)
#define AD4170_TRANSF_LEN(x)    ((x) >> 16)
#define AD4170_ADDR(x)          ((x) & 0xFFFF)

#define AD4170_SPI_SYNC_PATTERN             0x2645

#define AD4170_REG_READ_6(x)    (((x) & 0x3F) | 0x40)
#define AD4170_REG_WRITE_6(x)   ((x) & 0x3F)
#define AD4170_REG_READ_14(x)   (((x) & 0x3FFF) | 0x4000)
#define AD4170_REG_WRITE_14(x)  ((x) & 0x3FFF)

#define AD4170_REG_INTERFACE_CONFIG_A       (AD4170_R1B | 0x00)
#define AD4170_REG_INTERFACE_CONFIG_B       (AD4170_R1B | 0x01)
#define AD4170_REG_DEVICE_CONFIG            (AD4170_R1B | 0x02)
#define AD4170_REG_CHIP_TYPE                (AD4170_R1B | 0x03)
#define AD4170_REG_PRODUCT_ID_L             (AD4170_R1B | 0x04)
#define AD4170_REG_PRODUCT_ID_H             (AD4170_R1B | 0x05)
#define AD4170_REG_CHIP_GRADE               (AD4170_R1B | 0x06)
#define AD4170_REG_SCRATCH_PAD              (AD4170_R1B | 0x0a)
#define AD4170_REG_SPI_REVISION             (AD4170_R1B | 0x0b)
#define AD4170_REG_VENDOR_L                 (AD4170_R1B | 0x0c)
#define AD4170_REG_VENDOR_H                 (AD4170_R1B | 0x0d)
#define AD4170_REG_INTERFACE_CONFIG_C       (AD4170_R1B | 0x10)
#define AD4170_REG_INTERFACE_STATUS_A       (AD4170_R1B | 0x11)
#define AD4170_REG_DATA_STATUS              (AD4170_R2B | 0x14)
#define AD4170_REG_DATA_16b                 (AD4170_R2B | 0x16)
#define AD4170_REG_DATA_16b_STATUS          (AD4170_R3B | 0x18)
#define AD4170_REG_DATA_24b                 (AD4170_R3B | 0x1c)
#define AD4170_REG_DATA_24b_STATUS          (AD4170_R4B | 0x20)
#define AD4170_REG_DATA_32b                 (AD4170_R4B | 0x24)
#define AD4170_REG_DATA_PER_CHANNEL(ch)     (AD4170_R3B | (0x28 + 4 * (ch)))
#define AD4170_REG_PIN_MUXING               (AD4170_R2B | 0x68)
#define AD4170_REG_CLOCK_CTRL               (AD4170_R2B | 0x6a)
#define AD4170_REG_STANDBY_CTRL             (AD4170_R2B | 0x6c)
#define AD4170_REG_POWER_DOWN_SW            (AD4170_R2B | 0x6e)
#define AD4170_REG_ADC_CTRL                 (AD4170_R2B | 0x70)
#define AD4170_REG_ERROR_EN                 (AD4170_R2B | 0x72)
#define AD4170_REG_ERROR                    (AD4170_R2B | 0x74)
#define AD4170_REG_CHANNEL_EN               (AD4170_R2B | 0x78)
#define AD4170_REG_ADC_CHANNEL_SETUP(ch)    (AD4170_R2B | (0x80 + 4 * (ch)))
#define AD4170_REG_ADC_CHANNEL_MAP(ch)      (AD4170_R2B | (0x82 + 4 * (ch)))
#define AD4170_REG_ADC_SETUPS_MISC(n)       (AD4170_R2B | (0xc0 + 14 * (n)))
#define AD4170_REG_ADC_SETUPS_AFE(n)        (AD4170_R2B | (0xc2 + 14 * (n)))
#define AD4170_REG_ADC_SETUPS_FILTER(n)     (AD4170_R2B | (0xc4 + 14 * (n)))
#define AD4170_REG_ADC_SETUPS_FILTER_FS(n)  (AD4170_R2B | (0xc6 + 14 * (n)))
#define AD4170_REG_ADC_SETUPS_OFFSET(n)     (AD4170_R3B | (0xc8 + 14 * (n)))
#define AD4170_REG_ADC_SETUPS_GAIN(n)       (AD4170_R3B | (0xcb + 14 * (n)))
#define AD4170_REG_REF_CONTROL              (AD4170_R2B | 0x130)
#define AD4170_REG_V_BIAS                   (AD4170_R2B | 0x134)
#define AD4170_REG_I_PULLUP                 (AD4170_R2B | 0x136)
#define AD4170_REG_CURRENT_SOURCE(n)        (AD4170_R2B | (0x138 + 2 * (n)))
#define AD4170_REG_FIR_CONTROL              (AD4170_R2B | 0x140)
#define AD4170_REG_COEFF_WRITE_DATA         (AD4170_R4B | 0x143)
#define AD4170_REG_COEFF_READ_DATA          (AD4170_R4B | 0x147)
#define AD4170_REG_COEFF_ADDRESS            (AD4170_R2B | 0x14b)
#define AD4170_REG_COEFF_WRRD_STB           (AD4170_R2B | 0x14d)
#define AD4170_REG_DAC_SPAN                 (AD4170_R2B | 0x150)
#define AD4170_REG_DAC_CHANNEL_EN           (AD4170_R2B | 0x152)
#define AD4170_REG_DAC_HW_TOGGLE_MASK       (AD4170_R2B | 0x154)
#define AD4170_REG_DAC_HW_LDAC_MASK         (AD4170_R2B | 0x156)
#define AD4170_REG_DAC_DATA(ch)             (AD4170_R2B | (0x158 + 2 * (ch)))
#define AD4170_REG_DAC_SW_TOGGLE_TRIGGERS   (AD4170_R2B | 0x168)
#define AD4170_REG_DAC_SW_LDAC_TRIGGERS     (AD4170_R2B | 0x16a)
#define AD4170_REG_DAC_INPUTA(ch)           (AD4170_R2B | (0x16c + 2 * (ch)))
#define AD4170_REG_DAC_INPUTB(ch)           (AD4170_R2B | (0x17c + 2 * (ch)))
#define AD4170_REG_GPIO_MODE                (AD4170_R2B | 0x190)
#define AD4170_REG_OUTPUT_DATA              (AD4170_R2B | 0x192)
#define AD4170_REG_INPUT_DATA               (AD4170_R2B | 0x194)

/* AD4170_REG_INTERFACE_CONFIG_A */
#define AD4170_SW_RESET_MSK                 AD4170_BIT(7)
#define AD4170_ADDR_ASCENSION_MSK           AD4170_BIT(5)
#define AD4170_SDO_ENABLE_MSK               AD4170_BIT(4)
#define AD4170_SW_RESETX_MSK                AD4170_BIT(0)

/* AD4170_REG_INTERFACE_CONFIG_B */
#define AD4170_INTERFACE_CONFIG_B_SINGLE_INST_MSK        AD4170_BIT(7)
#define AD4170_INTERFACE_CONFIG_B_SHORT_INSTRUCTION_MSK  AD4170_BIT(3)
#define AD4170_INTERFACE_CONFIG_B_SHORT_INSTRUCTION(x)   (((x) & 0x1) << 3)

/* AD4170_REG_INTERFACE_CONFIG_C */
#define AD4170_INTERFACE_CONFIG_C_CRC_MSK \
	(AD4170_BIT(7) | AD4170_BIT(6) | AD4170_BIT(1) | AD4170_BIT(0))
#define AD4170_INTERFACE_CONFIG_C_CRC(x)   (((~x) & 0x3) | (((x) << 6) & 0xC0))
#define AD4170_INTERFACE_CONFIG_C_STRICT_REG_ACCESS_MSK  AD4170_BIT(5)
#define AD4170_INTERFACE_CONFIG_C_STRICT_REG_ACCESS(x)   (((x) & 0x1) << 5)
#define AD4170_CRC8_POLYNOMIAL              0x7
#define AD4170_CRC8_INITIAL_VALUE           0xA5

/* AD4170_REG_INTERFACE_STATUS_A */
#define AD4170_INTERFACE_STATUS_A_NOT_READY_ERR_MSK      AD4170_BIT(7)
#define AD4170_INTERFACE_STATUS_A_CLOCK_COUNT_ERR_MSK    AD4170_BIT(4)
#define AD4170_INTERFACE_STATUS_A_CRC_ERR_MSK            AD4170_BIT(3)
#define AD4170_INTERFACE_STATUS_A_INVALID_ACCESS_ERR_MSK AD4170_BIT(2)
#define AD4170_INTERFACE_STATUS_A_PARTIAL_ACCESS_ERR_MSK AD4170_BIT(1)
#define AD4170_INTERFACE_STATUS_A_ADDR_INVALID_ERR_MSK   AD4170_BIT(0)

/* 产品 ID */
#define AD4170_PRODUCT_ID_L_VALUE           0x40
#define AD4170_PRODUCT_ID_H_VALUE           0x0
#define AD4190_PRODUCT_ID_L_VALUE           0x48
#define AD4190_PRODUCT_ID_H_VALUE           0x0
#define AD4190_8_PRODUCT_ID_L_VALUE         0x49
#define AD4190_8_PRODUCT_ID_H_VALUE         0x0
#define AD4195_8_PRODUCT_ID_L_VALUE         0x49
#define AD4195_8_PRODUCT_ID_H_VALUE         0x0

/* AD4170_REG_DATA_STATUS */
#define AD4170_DATA_STATUS_MASTER_ERR_S_MSK  AD4170_BIT(7)
#define AD4170_DATA_STATUS_POR_FLAG_S_MSK    AD4170_BIT(6)
#define AD4170_DATA_STATUS_RDYB_MSK          AD4170_BIT(5)
#define AD4170_DATA_STATUS_SETTLED_FIR_MSK   AD4170_BIT(4)
#define AD4170_DATA_STATUS_CH_ACTIVE_MSK     AD4170_GENMASK(3, 0)

/* AD4170_REG_PIN_MUXING */
#define AD4170_PIN_MUXING_CHAN_TO_GPIO_MSK   AD4170_BIT(14)
#define AD4170_PIN_MUXING_DIG_AUX2_CTRL_MSK  AD4170_GENMASK(7, 6)
#define AD4170_PIN_MUXING_DIG_AUX1_CTRL_MSK  AD4170_GENMASK(5, 4)
#define AD4170_PIN_MUXING_SYNC_CTRL_MSK      AD4170_GENMASK(3, 2)
#define AD4170_PIN_MUXING_DIG_OUT_STR_MSK    AD4170_BIT(1)
#define AD4170_PIN_MUXING_SDO_RDBY_DLY_MSK   AD4170_BIT(0)

/* AD4170_REG_CLOCK_CTRL */
#define AD4170_CLOCK_CTRL_DCLK_DIVIDE_MSK    AD4170_GENMASK(7, 6)
#define AD4170_CLOCK_CTRL_CLOCKDIV_MSK       AD4170_GENMASK(5, 4)
#define AD4170_CLOCK_CTRL_CLOCKSEL_MSK       AD4170_GENMASK(1, 0)

/* AD4170_REG_STANDBY_CTRL */
#define AD4170_STANDBY_CTRL_STB_EN_CLOCK_MSK      AD4170_BIT(8)
#define AD4170_STANDBY_CTRL_STB_EN_IPULLUP_MSK    AD4170_BIT(7)
#define AD4170_STANDBY_CTRL_STB_EN_DIAGNOSTICS_MSK AD4170_BIT(6)
#define AD4170_STANDBY_CTRL_STB_EN_DAC_MSK        AD4170_BIT(5)
#define AD4170_STANDBY_CTRL_STB_EN_PDSW1_MSK      AD4170_BIT(4)
#define AD4170_STANDBY_CTRL_STB_EN_PDSW0_MSK      AD4170_BIT(3)
#define AD4170_STANDBY_CTRL_STB_EN_VBIAS_MSK      AD4170_BIT(2)
#define AD4170_STANDBY_CTRL_STB_EN_IEXC_MSK       AD4170_BIT(1)
#define AD4170_STANDBY_CTRL_STB_EN_REFERENCE_MSK  AD4170_BIT(0)

/* AD4170_REG_POWER_DOWN_SW */
#define AD4170_POWER_DOWN_SW_PDSW1_MSK       AD4170_BIT(1)
#define AD4170_POWER_DOWN_SW_PDSW0_MSK       AD4170_BIT(0)

/* AD4170_REG_ADC_CTRL */
#define AD4170_ADC_CTRL_PARALLEL_FILT_EN_MSK      AD4170_BIT(8)
#define AD4170_ADC_CTRL_MULTI_DATA_REG_SEL_MSK    AD4170_BIT(7)
#define AD4170_ADC_CTRL_CONT_READ_STATUS_EN_MSK   AD4170_BIT(6)
#define AD4170_REG_CTRL_CONT_READ_MSK             AD4170_GENMASK(5, 4)
#define AD4170_REG_CTRL_MODE_MSK                  AD4170_GENMASK(3, 0)

/* AD4170_REG_ERROR_EN / AD4170_REG_ERROR */
#define AD4170_ERROR_DEVICE_ERROR_MSK        AD4170_BIT(15)
#define AD4170_ERROR_DLDO_PSM_ERR_MSK        AD4170_BIT(13)
#define AD4170_ERROR_ALDO_PSM_ERR_MSK        AD4170_BIT(12)
#define AD4170_ERROR_IOUT3_COMP_ERR_MSK      AD4170_BIT(11)
#define AD4170_ERROR_IOUT2_COMP_ERR_MSK      AD4170_BIT(10)
#define AD4170_ERROR_IOUT1_COMP_ERR_MSK      AD4170_BIT(9)
#define AD4170_ERROR_IOUT0_COMP_ERR_MSK      AD4170_BIT(8)
#define AD4170_ERROR_REF_DIFF_MIN_ERR_MSK    AD4170_BIT(7)
#define AD4170_ERROR_REF_OV_UV_ERR_MSK       AD4170_BIT(6)
#define AD4170_ERROR_AINM_OV_UV_ERR_MSK      AD4170_BIT(5)
#define AD4170_ERROR_AINP_OV_UV_ERR_MSK      AD4170_BIT(4)
#define AD4170_ERROR_ADC_CONV_ERR_MSK        AD4170_BIT(3)
#define AD4170_ERROR_MM_CRC_ERR_MSK          AD4170_BIT(1)
#define AD4170_ERROR_ROM_CRC_ERR_MSK         AD4170_BIT(0)

/* AD4170_REG_CHANNEL_EN */
#define AD4170_CHANNEL(ch)                   AD4170_BIT(ch)

/* AD4170_REG_ADC_CHANNEL_SETUP */
#define AD4170_CHANNEL_SETUPN_REPEAT_N_MSK   AD4170_GENMASK(15, 8)
#define AD4170_CHANNEL_SETUPN_DELAY_N_MSK    AD4170_GENMASK(6, 4)
#define AD4170_CHANNEL_SETUPN_SETUP_N_MSK    AD4170_GENMASK(2, 0)

/* AD4170_REG_ADC_CHANNEL_MAP */
#define AD4170_CHANNEL_MAPN_AINP_MSK         AD4170_GENMASK(12, 8)
#define AD4170_CHANNEL_MAPN_AINM_MSK         AD4170_GENMASK(4, 0)

/* AD4170_REG_ADC_SETUPS_MISC */
#define AD4170_ADC_SETUPS_MISC_CHOP_IEXC_MSK AD4170_GENMASK(15, 14)
#define AD4170_ADC_SETUPS_MISC_CHOP_ADC_MSK  AD4170_GENMASK(9, 8)
#define AD4170_ADC_SETUPS_MISC_BURNOUT_MSK   AD4170_GENMASK(1, 0)

/* AD4170_REG_ADC_SETUPS_AFE */
#define AD4170_ADC_SETUPS_AFE_REF_BUF_M_MSK  AD4170_GENMASK(11, 10)
#define AD4170_ADC_SETUPS_AFE_REF_BUF_P_MSK  AD4170_GENMASK(9, 8)
#define AD4170_ADC_SETUPS_AFE_REF_SELECT_MSK AD4170_GENMASK(6, 5)
#define AD4170_ADC_SETUPS_AFE_BIPOLAR_MSK    AD4170_BIT(4)
#define AD4170_ADC_SETUPS_AFE_PGA_GAIN_MSK   AD4170_GENMASK(3, 0)

/* AD4170_REG_ADC_SETUPS_FILTER */
#define AD4170_ADC_SETUPS_POST_FILTER_SEL_MSK AD4170_GENMASK(7, 4)
#define AD4170_ADC_SETUPS_FILTER_TYPE_MSK     AD4170_GENMASK(3, 0)

/* AD4170_REG_CURRENT_SOURCE */
#define AD4170_CURRENT_SOURCE_I_OUT_PIN_MSK  AD4170_GENMASK(12, 8)
#define AD4170_CURRENT_SOURCE_I_OUT_VAL_MSK  AD4170_GENMASK(2, 0)

/* AD4170_REG_REF_CONTROL */
#define AD4170_REF_CONTROL_REF_EN_MSK        AD4170_BIT(0)

/* AD4170_REG_FIR_CONTROL */
#define AD4170_FIR_CONTROL_IIR_MODE_MSK      AD4170_BIT(15)
#define AD4170_FIR_CONTROL_FIR_MODE_MSK      AD4170_GENMASK(14, 12)
#define AD4170_FIR_CONTROL_COEFF_SET_MSK     AD4170_BIT(10)
#define AD4170_FIR_CONTROL_FIR_LENGTH_MSK    AD4170_GENMASK(6, 0)

/* DAC 相关 */
#define AD4170_REG_DAC_SPAN_DAC_GAIN_MSK             AD4170_BIT(0)
#define AD4170_REG_DAC_CHANNEL_EN_DAC_EN_MSK         AD4170_BIT(0)
#define AD4170_REG_DAC_HW_TOGGLE_MASK_HW_TOGGLE_EN_MSK AD4170_BIT(0)
#define AD4170_REG_DAC_HW_LDAC_MASK_HW_LDAC_EN_MSK   AD4170_BIT(0)
#define AD4170_REG_DAC_DATA_MSK                      AD4170_GENMASK(11, 0)
#define AD4170_REG_DAC_SW_TOGGLE_TRIGGERS_SW_TOGGLE_MSK AD4170_BIT(0)
#define AD4170_REG_DAC_SW_LDAC_TRIGGERS_SW_LDAC_EN_MSK  AD4170_BIT(0)

/* 器件规模 */
#define AD4170_NUM_CHANNELS        16
#define AD4170_NUM_SETUPS          8
#define AD4170_NUM_CURRENT_SOURCE  4
#define AD4170_FIR_COEFF_MAX_LENGTH 72

/* ADC 分辨率 */
#define AD4170_RESOLUTION          24
#define AD4170_MAX_COUNT_UNIPOLAR  ((uint32_t)((1UL << AD4170_RESOLUTION) - 1))
#define AD4170_MAX_COUNT_BIPOLAR   ((uint32_t)(1UL << (AD4170_RESOLUTION - 1)))

/* 默认参考电压（单位：微伏）。若硬件使用不同基准，请修改这里 */
#define AD4170_VREF_REFIN1_UV      2500000UL   /* REFIN1(+/-) 外部 2.5V */
#define AD4170_VREF_REFIN2_UV      2500000UL   /* REFIN2(+/-) 外部 2.5V */
#define AD4170_VREF_REFOUT_UV      2500000UL   /* 内部 REFOUT 2.5V */
#define AD4170_VREF_AVDD_UV        5000000UL   /* AVDD-AVSS 5.0V */

/* ========================================================================== */
/* 五、枚举与配置结构体                                                        */
/* ========================================================================== */

/** DIG_AUX2 引脚功能 */
enum ad4170_dig_aux2_ctrl {
	AD4170_DIG_AUX2_DISABLED,   /**< 高阻，禁用 */
	AD4170_DIG_AUX2_LDAC,       /**< DAC LDAC 输入 */
	AD4170_DIG_AUX2_SYNC,       /**< START 输入 */
	AD4170_DIG_AUX2_MODOUT      /**< 调制器数据输出 */
};

/** DIG_AUX1 引脚功能 */
enum ad4170_dig_aux1_ctrl {
	AD4170_DIG_AUX1_DISABLED,   /**< 高阻，禁用 */
	AD4170_DIG_AUX1_RDY,        /**< ADC 数据就绪输出（采集时推荐） */
	AD4170_DIG_AUX1_SYNC,       /**< SYNC_OUT 输出 */
	AD4170_DIG_AUX1_MODOUT      /**< 调制器数据输出 */
};

/** SYNC_IN 引脚功能 */
enum ad4170_sync_ctrl {
	AD4170_SYNC_DISABLED,
	AD4170_SYNC_STANDARD,
	AD4170_SYNC_ALTERNATE
};

/** 数字输出驱动强度 */
enum ad4170_dig_out_str {
	AD4170_DIG_STR_DEFAULT,
	AD4170_DIG_STR_HIGH
};

/** 接口复位方式 */
enum ad4170_sdo_rdby_dly {
	AD4170_SDO_RDY_SCLK,        /**< 在最后一个 SCLK 复位 */
	AD4170_SDO_RDY_CSB          /**< 在 CS 边沿复位（推荐，兼容性更好） */
};

/** 通道号是否输出到 GPIO */
enum ad4170_chan_to_gpio {
	AD4170_CHANNEL_NOT_TO_GPIO,
	AD4170_CHANNEL_TO_GPIO
};

/** Pin_Muxing 寄存器配置 */
struct ad4170_pin_muxing {
	enum ad4170_chan_to_gpio chan_to_gpio;
	enum ad4170_dig_aux2_ctrl dig_aux2_ctrl;
	enum ad4170_dig_aux1_ctrl dig_aux1_ctrl;
	enum ad4170_sync_ctrl sync_ctrl;
	enum ad4170_dig_out_str dig_out_str;
	enum ad4170_sdo_rdby_dly sdo_rdby_dly;
};

/** 连续传输数据时钟分频 */
enum ad4170_dclk_div {
	AD4170_DCLKDIVBY1,
	AD4170_DCLKDIVBY2,
	AD4170_DCLKDIVBY4,
	AD4170_DCLKDIVBY8
};

/** 主时钟分频 */
enum ad4170_mclk_div {
	AD4170_CLKDIVBY1,
	AD4170_CLKDIVBY2,
	AD4170_CLKDIVBY4,
	AD4170_CLKDIVBY8
};

/** 时钟源选择 */
enum ad4170_clocksel {
	AD4170_INTERNAL_OSC,        /**< 内部振荡器 */
	AD4170_INTERNAL_OSC_OUTPUT, /**< 内部振荡器并输出到 XTAL2/CLKIO */
	AD4170_EXTERNAL_OSC,        /**< XTAL2/CLKIO 输入外部时钟 */
	AD4170_EXTERNAL_XTAL        /**< XTAL1/XTAL2 接外部晶振 */
};

/** Clock_Ctrl 寄存器配置 */
struct ad4170_clock_ctrl {
	enum ad4170_dclk_div dclk_divide;
	enum ad4170_mclk_div clockdiv;
	enum ad4170_clocksel clocksel;
};

/** 连续读/发送模式 */
enum ad4170_cont_read {
	AD4170_CONT_READ_OFF,       /**< 关闭（普通寄存器访问） */
	AD4170_CONT_READ_ON,        /**< 连续读（SPI） */
	AD4170_CONT_TRANSMIT_ON     /**< 连续发送（TDM，F1 等低端 MCU 不支持） */
};

/** ADC 工作模式 */
enum ad4170_mode {
	AD4170_MODE_CONT,           /**< 连续转换（最常用） */
	AD4170_MODE_CONT_FIR,       /**< 连续转换 + FIR 滤波 */
	AD4170_MODE_CONT_IIR,       /**< 连续转换 + IIR 滤波 */
	AD4170_MODE_SINGLE = 0x4,   /**< 单次转换 */
	AD4170_MODE_STANDBY,        /**< 待机 */
	AD4170_MODE_POWER_DOWN,     /**< 掉电 */
	AD4170_MODE_IDLE,           /**< 空闲 */
	AD4170_MODE_SYS_OFFSET_CAL, /**< 系统失调校准 */
	AD4170_MODE_SYS_GAIN_CAL,   /**< 系统增益校准 */
	AD4170_MODE_SELF_OFFSET_CAL,/**< 内部失调校准 */
	AD4170_MODE_SELF_GAIN_CAL   /**< 内部增益校准 */
};

/** ADC_Ctrl 寄存器配置 */
struct ad4170_adc_ctrl {
	bool parallel_filt_en;      /**< 多通道并行滤波 */
	bool multi_data_reg_sel;    /**< 1 = 所有通道共用 DATA_24B_STATUS（每通道完成一次 RDY 有效）；0 = 每通道独立 DATA_PER_CHANNELn */
	bool cont_read_status_en;   /**< 连续读时输出状态字节 */
	enum ad4170_cont_read cont_read;
	enum ad4170_mode mode;
};

/** 通道切换后插入的延迟 */
enum ad4170_delay_n {
	AD4170_DLY_0,
	AD4170_DLY_16,
	AD4170_DLY_256,
	AD4170_DLY_1024,
	AD4170_DLY_2048,
	AD4170_DLY_4096,
	AD4170_DLY_8192,
	AD4170_DLY_16384
};

/** 模拟输入选择 */
enum ad4170_ain {
	AD4170_AIN0,  AD4170_AIN1,  AD4170_AIN2,  AD4170_AIN3,
	AD4170_AIN4,  AD4170_AIN5,  AD4170_AIN6,  AD4170_AIN7,
	AD4170_AIN8,  AD4170_AIN9,  AD4170_AIN10, AD4170_AIN11,
	AD4170_AIN12, AD4170_AIN13, AD4170_AIN14, AD4170_AIN15,
	AD4170_TEMP_SENSOR_P = 17,
	AD4170_TEMP_SENSOR_N = 17,
	AD4170_AVDD_AVSS_P = 18,
	AD4170_AVDD_AVSS_N = 18,
	AD4170_IOVDD_DGND_P = 19,
	AD4170_IOVDD_DGND_N = 19,
	AD4170_DAC,
	AD4170_ALDO,
	AD4170_DLDO,
	AD4170_AVSS,
	AD4170_DGND,                /**< 单端模式常用作负端 */
	AD4170_REFIN1_P,
	AD4170_REFIN1_N,
	AD4170_REFIN2_P,
	AD4170_REFIN2_N,
	AD4170_REFOUT,
	AD4170_OPEN = 31
};

/** 通道 Setup 配置 */
struct ad4170_channel_setup {
	uint8_t repeat_n;           /**< 该通道重复转换次数（0 = 1 次） */
	enum ad4170_delay_n delay_n;/**< 切换到该通道后的延迟 */
	uint8_t setup_n;            /**< 使用的 Setup 编号（0~7） */
};

/** 通道输入映射 */
struct ad4170_channel_map {
	enum ad4170_ain ainp;       /**< 正输入端 */
	enum ad4170_ain ainm;       /**< 负输入端 */
};

/** 激励电流斩波 */
enum ad4170_chop_iexc {
	AD4170_CHOP_IEXC_OFF,
	AD4170_CHOP_IEXC_AB,
	AD4170_CHOP_IEXC_CD,
	AD4170_CHOP_IEXC_ABCD
};

/** ADC/MUX 斩波 */
enum ad4170_chop_adc {
	AD4170_CHOP_OFF,
	AD4170_CHOP_MUX,
	AD4170_CHOP_ACX_4PIN,
	AD4170_CHOP_ACX_2PIN
};

/** 熔断电流 */
enum ad4170_burnout {
	AD4170_BURNOUT_OFF,
	AD4170_BURNOUT_100N,
	AD4170_BURNOUT_2U,
	AD4170_BURNOUT_10U
};

/** Setup Misc 配置 */
struct ad4170_misc {
	enum ad4170_chop_iexc chop_iexc;
	enum ad4170_chop_adc chop_adc;
	enum ad4170_burnout burnout;
};

/** 参考缓冲 */
enum ad4170_ref_buf {
	AD4170_REF_BUF_PRE,         /**< 预充电缓冲 */
	AD4170_REF_BUF_FULL,        /**< 全缓冲 */
	AD4170_REF_BUF_BYPASS       /**< 旁路 */
};

/** 参考源选择 */
enum ad4170_ref_select {
	AD4170_REFIN_REFIN1,        /**< REFIN1(+/-) */
	AD4170_REFIN_REFIN2,        /**< REFIN2(+/-) */
	AD4170_REFIN_REFOUT,        /**< 内部 REFOUT（需在 ref_control 中使能） */
	AD4170_REFIN_AVDD           /**< AVDD-AVSS */
};

/** PGA 增益 */
enum ad4170_pga_gain {
	AD4170_PGA_GAIN_1,
	AD4170_PGA_GAIN_2,
	AD4170_PGA_GAIN_4,
	AD4170_PGA_GAIN_8,
	AD4170_PGA_GAIN_16,
	AD4170_PGA_GAIN_32,
	AD4170_PGA_GAIN_64,
	AD4170_PGA_GAIN_128,
	AD4170_PGA_GAIN_0P5,        /**< 0.5 倍 */
	AD4170_PGA_GAIN_1_PRECHARGE /**< 1 倍 + 预充电缓冲 */
};

/** AFE 配置 */
struct ad4170_afe {
	enum ad4170_ref_buf ref_buf_m;
	enum ad4170_ref_buf ref_buf_p;
	enum ad4170_ref_select ref_select;
	bool bipolar;               /**< true = 双极性（±Vref/gain），false = 单极性 */
	enum ad4170_pga_gain pga_gain;
};

/** 后置滤波器 */
enum ad4170_post_filter {
	AD4170_POST_FILTER_NONE,
	AD4170_POST_FILTER_40MS,    /**< 50/60Hz 抑制，40ms 建立 */
	AD4170_POST_FILTER_50MS,
	AD4170_POST_FILTER_60MS,
	AD4170_POST_FILTER_FAST_AC,
	AD4170_POST_FILTER_AVG16,
	AD4170_POST_FILTER_AVG20,   /**< 60Hz 抑制，16.7ms 建立 */
	AD4170_POST_FILTER_AVG24    /**< 50Hz 抑制，20ms 建立 */
};

/** Sinc 滤波器类型 */
enum ad4170_filter_type {
	AD4170_FILT_SINC5_AVG = 0x0,/**< Sinc5 + 平均（低噪声，ODR 较低） */
	AD4170_FILT_SINC5 = 0x4,    /**< Sinc5（速度快） */
	AD4170_FILT_SINC3 = 0x6     /**< Sinc3 */
};

/** 滤波器配置 */
struct ad4170_filter {
	enum ad4170_post_filter post_filter_sel;
	enum ad4170_filter_type filter_type;
};

/** 一个完整的 Setup（AFE + 滤波器 + 校准系数） */
struct ad4170_setup {
	struct ad4170_misc misc;
	struct ad4170_afe afe;
	struct ad4170_filter filter;
	uint16_t filter_fs;         /**< 滤波器 FS 字，决定输出数据速率 ODR */
	uint32_t offset;            /**< 失调校准值（默认 0x000000） */
	uint32_t gain;              /**< 增益校准值（默认 0x555555） */
};

/** 内部参考使能 */
struct ad4170_ref_control {
	bool ref_en;
};

/** 激励电流输出引脚 */
enum ad4170_i_out_pin {
	AD4170_I_OUT_AIN0,  AD4170_I_OUT_AIN1,  AD4170_I_OUT_AIN2,
	AD4170_I_OUT_AIN3,  AD4170_I_OUT_AIN4,  AD4170_I_OUT_AIN5,
	AD4170_I_OUT_AIN6,  AD4170_I_OUT_AIN7,  AD4170_I_OUT_AIN8,
	AD4170_I_OUT_AIN9,  AD4170_I_OUT_AIN10, AD4170_I_OUT_AIN11,
	AD4170_I_OUT_AIN12, AD4170_I_OUT_AIN13, AD4170_I_OUT_AIN14,
	AD4170_I_OUT_AIN15, AD4170_I_OUT_AINCOM,
	AD4170_I_OUT_GPIO0, AD4170_I_OUT_GPIO1,
	AD4170_I_OUT_GPIO2, AD4170_I_OUT_GPIO3
};

/** 激励电流值 */
enum ad4170_i_out_val {
	AD4170_I_OUT_0UA,
	AD4170_I_OUT_10UA,
	AD4170_I_OUT_50UA,
	AD4170_I_OUT_100UA,
	AD4170_I_OUT_250UA,
	AD4170_I_OUT_500UA,
	AD4170_I_OUT_1000UA,
	AD4170_I_OUT_1500UA
};

/** 激励电流源配置 */
struct ad4170_current_source {
	enum ad4170_i_out_pin i_out_pin;
	enum ad4170_i_out_val i_out_val;
};

/** FIR 滤波器模式 */
enum ad4170_fir_mode {
	AD4170_FIR_DEFAULT,
	AD4170_FIR_SYM_ODD,
	AD4170_FIR_SYM_EVEN,
	AD4170_FIR_ANTISYM_ODD,
	AD4170_FIR_ANTISYM_EVEN,
	AD4170_FIR_ASYM
};

/** FIR 系数组 */
enum ad4170_fir_coeff_set {
	AD4170_FIR_COEFF_SET0,
	AD4170_FIR_COEFF_SET1
};

/** FIR 配置 */
struct ad4170_fir_control {
	enum ad4170_fir_mode fir_mode;
	enum ad4170_fir_coeff_set coeff_set;
	uint8_t fir_length;
	int32_t *fir_coefficients;  /**< 系数数组（可为 NULL） */
};

/** DAC 输出范围 */
enum ad4170_dac_gain {
	AD4170_DAC_GAIN_1,          /**< 0 ~ REFOUT */
	AD4170_DAC_GAIN_2           /**< 0 ~ 2*REFOUT */
};

/** DAC 配置 */
struct ad4170_dac_config {
	bool enabled;
	enum ad4170_dac_gain gain;
	bool hw_toggle;
	bool hw_ldac;
};

/** SPI 通信设置 */
struct ad4170_spi_settings {
	bool short_instruction;     /**< 使用 7 位短指令地址 */
	bool crc_enabled;           /**< 使能 CRC（关闭可省资源，建议先关） */
	bool sync_loss_detect;      /**< 同步丢失检测 */
};

/** 器件配置总结构体 —— 初始化与数据处理的核心 */
struct ad4170_config {
	struct ad4170_pin_muxing pin_muxing;
	struct ad4170_clock_ctrl clock_ctrl;
	uint16_t standby_ctrl;
	uint16_t powerdown_sw;
	uint16_t error_en;
	struct ad4170_adc_ctrl adc_ctrl;
	uint16_t channel_en;        /**< 通道使能位掩码，如 BIT0|BIT1 */
	struct ad4170_channel_setup setup[AD4170_NUM_CHANNELS];
	struct ad4170_channel_map map[AD4170_NUM_CHANNELS];
	struct ad4170_setup setups[AD4170_NUM_SETUPS];
	struct ad4170_ref_control ref_control;
	uint16_t v_bias;
	uint16_t i_pullup;
	struct ad4170_current_source current_source[AD4170_NUM_CURRENT_SOURCE];
	struct ad4170_fir_control fir_control;
	struct ad4170_dac_config dac;
};

/**
 * 支持的器件型号
 * 括号内为 PRODUCT_ID_L 寄存器期望值，初始化时用于校验芯片是否连上。
 */
enum ad4170_id {
	ID_AD4170,      /**< AD4170-4：4 差分 / 8 单端     (0x40) */
	ID_AD4171,      /**< AD4171  ：8 差分 / 16 单端    (0x40) */
	ID_AD4172,      /**< AD4172  ：3 差分 / 6 单端     (0x40) */
	ID_AD4190,      /**< AD4190-4：4 差分 / 8 单端     (0x48) */
	ID_AD4195,      /**< AD4195-4：4 差分 / 8 单端     (0x48) */
	ID_AD4190_8,    /**< AD4190-8：8 差分 / 16 单端    (0x49) ** 当前默认目标 ** */
	ID_AD4195_8     /**< AD4195-8：8 差分 / 16 单端    (0x49) */
};

/** 初始化参数 */
struct ad4170_init_param {
	enum ad4170_id id;
	struct ad4170_port port;             /**< 用户实现的底层接口 */
	struct ad4170_spi_settings spi_settings;
	uint32_t rdy_conv_timeout;           /**< 等待 RDY 的循环次数（0 = 用默认值） */
	bool skip_id_check;                  /**< 跳过 PRODUCT_ID 校验（非列表内型号时置 true） */
	struct ad4170_config config;
};

/** 器件描述符（约 800 字节，建议定义为全局/静态变量） */
struct ad4170_dev {
	enum ad4170_id id;
	struct ad4170_port port;
	struct ad4170_spi_settings spi_settings;
	uint32_t rdy_conv_timeout;
	bool big_endian;
	struct ad4170_config config;
	bool initialized;
};

/* 复位后芯片的默认配置（供参考/重置使用） */
extern const struct ad4170_config ad4170_config_reset;

/* ========================================================================== */
/* 六、API —— 初始化与生命周期                                                 */
/* ========================================================================== */

/**
 * @brief 用默认配置完成初始化（最简用法）
 * @param dev  用户分配的器件描述符（不可为 NULL）
 * @param port 用户实现的底层接口
 * @return AD4170_OK 或负错误码
 * @note  默认：4 路差分(AIN0/1, 2/3, 4/5, 6/7)、内部时钟、内部 2.5V 参考、
 *        Sinc5+Avg 滤波、连续转换模式、DIG_AUX1 作 RDY。
 */
int ad4170_init_default(struct ad4170_dev *dev, const struct ad4170_port *port);

/** @brief 用自定义配置初始化 */
int ad4170_init(struct ad4170_dev *dev, const struct ad4170_init_param *init_param);

/** @brief 反初始化（停止转换、释放状态；不会 free dev） */
int ad4170_remove(struct ad4170_dev *dev);

/** @brief 软件复位 */
int ad4170_reset(struct ad4170_dev *dev);

/** @brief 获取一份默认配置（用户可在此基础上微调后再调 ad4170_init） */
void ad4170_get_default_config(struct ad4170_config *cfg);

/** @brief 获取默认初始化参数（含默认 config 与 SPI 设置） */
void ad4170_get_default_init_param(struct ad4170_init_param *ip);

/* ========================================================================== */
/* 七、API —— 寄存器访问                                                       */
/* ========================================================================== */
int ad4170_spi_reg_read(struct ad4170_dev *dev, uint32_t reg_addr, uint32_t *reg_data);
int ad4170_spi_reg_write(struct ad4170_dev *dev, uint32_t reg_addr, uint32_t reg_data);
int ad4170_spi_reg_write_mask(struct ad4170_dev *dev, uint32_t reg_addr,
			      uint32_t mask, uint32_t reg_data);
int ad4170_reset_spi_interface(struct ad4170_dev *dev);

/* ========================================================================== */
/* 八、API —— 数据采集                                                         */
/* ========================================================================== */
int ad4170_get_data16(struct ad4170_dev *dev, uint16_t *data);
int ad4170_get_data16s(struct ad4170_dev *dev, uint16_t *data, uint8_t *status);
int ad4170_get_data24(struct ad4170_dev *dev, uint32_t *data);
int ad4170_get_data24s(struct ad4170_dev *dev, uint32_t *data, uint8_t *status);
int ad4170_get_data32(struct ad4170_dev *dev, uint32_t *data);
int ad4170_get_ch_data(struct ad4170_dev *dev, uint8_t ch, uint32_t *data);
int ad4170_get_status(struct ad4170_dev *dev, uint16_t *status);

/** @brief 采集 n 个 24 位样本（按通道顺序轮流存放），等待 RDY 引脚或轮询状态 */
int ad4170_read24(struct ad4170_dev *dev, uint32_t *pbuf, uint16_t nb_samples);

/** @brief 同 ad4170_read24，额外输出每个样本的状态字节 */
int ad4170_read24s(struct ad4170_dev *dev, uint32_t *pbuf, uint16_t nb_samples);

int ad4170_read16(struct ad4170_dev *dev, uint32_t *pbuf, uint16_t nb_samples);
int ad4170_read16s(struct ad4170_dev *dev, uint32_t *pbuf, uint16_t nb_samples);
int ad4170_read32(struct ad4170_dev *dev, uint32_t *pbuf, uint16_t nb_samples);

/** @brief 读取单通道（先只使能该通道，采完恢复原配置）—— 多通道应用常用 */
int ad4170_read_single_channel(struct ad4170_dev *dev, uint8_t ch, uint32_t *data);

int ad4170_continuous_read(struct ad4170_dev *dev, uint32_t *data_out,
			   uint8_t *status_out, uint16_t nb_samples);
int ad4170_continuous_read_exit(struct ad4170_dev *dev);
int ad4170_continuous_transmit_exit(struct ad4170_dev *dev);

/** @brief 等待一次转换完成（内部自动选择 RDY 引脚或状态轮询），返回 false 表示超时 */
bool ad4170_wait_data_ready(struct ad4170_dev *dev);

/* ========================================================================== */
/* 九、API —— 配置                                                             */
/* ========================================================================== */
int ad4170_set_spi_settings(struct ad4170_dev *dev,
			    const struct ad4170_spi_settings *spi_settings);
int ad4170_set_pin_muxing(struct ad4170_dev *dev,
			  struct ad4170_pin_muxing pin_muxing);
int ad4170_set_dclk_div(struct ad4170_dev *dev, enum ad4170_dclk_div clk_div);
int ad4170_set_mclk_div(struct ad4170_dev *dev, enum ad4170_mclk_div clk_div);
int ad4170_set_clocksel(struct ad4170_dev *dev, enum ad4170_clocksel sel);
int ad4170_set_standby_ctrl(struct ad4170_dev *dev, uint16_t standby_ctrl);
int ad4170_set_powerdown_sw(struct ad4170_dev *dev, uint16_t powerdown_sw);
int ad4170_set_error_en(struct ad4170_dev *dev, uint16_t error_en);
int ad4170_set_error(struct ad4170_dev *dev, uint16_t error);
int ad4170_get_error(struct ad4170_dev *dev, uint16_t *error);
int ad4170_set_adc_ctrl(struct ad4170_dev *dev, struct ad4170_adc_ctrl adc_ctrl);
int ad4170_set_channel_en(struct ad4170_dev *dev, uint16_t channel_en);
int ad4170_set_channel_setup(struct ad4170_dev *dev, uint8_t ch,
			     struct ad4170_channel_setup setup);
int ad4170_set_channel_map(struct ad4170_dev *dev, uint8_t ch,
			   struct ad4170_channel_map map);
int ad4170_set_setup(struct ad4170_dev *dev, uint8_t n, struct ad4170_setup setup);
int ad4170_set_ref_control(struct ad4170_dev *dev, bool enable);
int ad4170_set_v_bias(struct ad4170_dev *dev, uint16_t ch_mask);
int ad4170_set_i_pullup(struct ad4170_dev *dev, uint16_t ch_mask);
int ad4170_set_current_source(struct ad4170_dev *dev, uint8_t n,
			      struct ad4170_current_source current_source);
int ad4170_set_fir_control(struct ad4170_dev *dev,
			   struct ad4170_fir_control fir_control);
int ad4170_set_dac_config(struct ad4170_dev *dev, struct ad4170_dac_config config);
int ad4170_set_dac_data(struct ad4170_dev *dev, uint16_t code);
int ad4170_set_dac_inputa(struct ad4170_dev *dev, uint16_t code);
int ad4170_set_dac_inputb(struct ad4170_dev *dev, uint16_t code);
int ad4170_dac_sw_ldac(struct ad4170_dev *dev, bool polarity);
int ad4170_dac_sw_toggle(struct ad4170_dev *dev, bool polarity);
int ad4170_dac_hw_toggle(struct ad4170_dev *dev, bool polarity);

/** @brief 设置某通道的输出数据速率相关参数（滤波器类型 + FS 字） */
int ad4170_set_channel_odr(struct ad4170_dev *dev, uint8_t setup_n,
			   enum ad4170_filter_type filt, uint16_t fs);

/** @brief 设置某通道的增益与极性 */
int ad4170_set_channel_gain(struct ad4170_dev *dev, uint8_t setup_n,
			    enum ad4170_pga_gain gain, bool bipolar);

/* ========================================================================== */
/* 十、API —— 数据处理（码值换算）                                             */
/* ========================================================================== */

/**
 * @brief 24 位原始码值 → 电压（单位 V，浮点）
 * @param dev  器件描述符
 * @param ch   通道号（用于查该通道的 Setup → 极性/增益/参考源）
 * @param code 24 位原始码
 * @param volt 输出电压值
 * @return AD4170_OK 或负错误码
 * @note  需要 float 支持；若 MCU 无 FPU 或追求速度，请用 ad4170_code_to_uv()
 */
int ad4170_code_to_voltage(struct ad4170_dev *dev, uint8_t ch,
			   uint32_t code, float *volt);

/**
 * @brief 24 位原始码值 → 电压（单位 微伏，整数；适合无 FPU 的 MCU）
 * 双极性：uv = code_signed * Vref / (2^23 * gain)   （code_signed 为二进制补码符号扩展）
 * 单极性：uv =  code        * Vref / (2^24 * gain)
 */
int ad4170_code_to_uv(struct ad4170_dev *dev, uint8_t ch,
		      uint32_t code, int32_t *uv);

/** @brief 24 位原始码值 → 有符号 32 位整数（符号扩展， bipolar 时为负） */
int32_t ad4170_sign_extend24(uint32_t code, bool bipolar);

/** @brief 获取某 Setup 的增益值（返回 gain*2，如 1 倍返回 2，0.5 倍返回 1） */
uint16_t ad4170_gain_x2(enum ad4170_pga_gain gain);

/** @brief 获取某 Setup 使用的参考电压（单位 微伏） */
uint32_t ad4170_get_vref_uv(enum ad4170_ref_select ref);

/** @brief 打印（调试用）寄存器映射，需要用户实现 printf；不需要可删掉本函数 */
int ad4170_regmap(struct ad4170_dev *dev);

#ifdef __cplusplus
}
#endif

#endif /* AD4170_H_ */
