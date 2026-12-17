/***************************************************************************//**
 *   @file   AD4170.c
 *   @brief  AD4170 / AD4171 / AD4172 / AD4190 系列 24 位 Sigma-Delta ADC 驱动实现
 *   @note   自包含版本：不依赖 no-OS 框架。SPI / GPIO / 延时全部通过
 *           struct ad4170_port 的函数指针调用，由用户实现。
 *
 *           当前默认目标器件：AD4190-8（8 差分 / 16 单端输入，
 *           输出数据速率 3.8 SPS ~ 62.5 kSPS，32 引脚 LFCSP）。
 *           注意 AD4190 的速率上限远低于 AD4170（500 kSPS）。
 *
 *   本文件包含三部分内容：
 *     1. 驱动核心（寄存器访问、数据采集、配置）
 *     2. 默认初始化配置（ad4170_get_default_config / ad4170_init_default）
 *     3. 数据处理（码值 → 电压，支持有/无 FPU）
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

#include "AD4170.h"
#include <string.h>

/* 仅当启用寄存器打印调试功能时才引入 stdio（避免在 MCU 上拉入 printf 代码） */
#ifdef AD4170_ENABLE_REGMAP
#include <stdio.h>
#endif

/* ========================================================================== */
/* 默认配置参数 —— 用户可直接修改这几个宏来适配自己的应用                      */
/* ========================================================================== */

/**
 * 默认使能的通道数。
 * AD4190-8 / AD4195-8 为 8 差分 / 16 单端，故默认开满 8 路差分。
 * （若换成 AD4170-4 / AD4190-4 等 4 通道型，请改为 4）
 */
#define AD4170_CFG_DEFAULT_CHANNELS     8

/**
 * 默认滤波器 FS 字（Sinc5 + 平均）。
 *
 * ODR(每通道) = f_clk / (32 * FS)
 *   以内部时钟 f_clk = 16MHz 计：FS=100 → 约 5 kSPS / 通道
 *
 * AD4190 系列 ODR 允许范围：3.8 SPS ~ 62.5 kSPS
 *   （AD4170 系列可到 500 kSPS，注意两者上限不同）
 *
 * 吞吐核算（STM32F103，SPI 最高 18MHz，读一个 24 位样本约需 5 字节 = 40 bit）：
 *   8 通道 ×  5 kSPS =  40 kSPS 总吞吐 → 约 1.6 Mbps，可稳定运行（默认）
 *   8 通道 × 25 kSPS = 200 kSPS 总吞吐 → 约 8.0 Mbps，接近极限，容易丢数
 * 若需更高采样率，可减小 FS、减少使能通道数，或改用更快 MCU / DMA。
 */
#define AD4170_CFG_DEFAULT_FS           100

/**
 * 芯片实际可用的差分通道对数（= 模拟输入引脚数 / 2）。
 * AD4190-8 / AD4195-8：16 个模拟输入 → 8 对差分
 * AD4170-4 / AD4190-4：8 个模拟输入  → 4 对差分
 */
#define AD4170_CFG_MAX_DIFF_PAIRS       8

/** 默认等待 RDY 的循环次数（0 表示使用本文件默认值） */
#define AD4170_CFG_DEFAULT_RDY_TIMEOUT  1000000UL

/* ========================================================================== */
/* 内部工具函数                                                                */
/* ========================================================================== */

/** CRC8 查表（多项式 0x07），仅在启用 CRC 时使用 */
static uint8_t _crc8_table[256];
static bool _crc8_table_ready = false;

static void _crc8_populate_msb(uint8_t *table, uint8_t polynomial)
{
	uint16_t n;
	uint8_t bit;
	uint8_t curr_byte;

	for (n = 0; n < 256; n++) {
		curr_byte = (uint8_t)n;
		for (bit = 0; bit < 8; bit++) {
			if (curr_byte & 0x01) {
				curr_byte >>= 1;
				curr_byte ^= polynomial;
			} else {
				curr_byte >>= 1;
			}
		}
		table[n] = curr_byte;
	}
}

static uint8_t _crc8(const uint8_t *table, const uint8_t *pdata,
		     uint16_t nbytes, uint8_t crc)
{
	uint16_t i;
	uint8_t idx;

	for (i = 0; i < nbytes; i++) {
		idx = (uint8_t)(crc ^ pdata[i]);
		crc = table[idx];
	}

	return crc;
}

/** 统计 16 位中置位的个数 */
static uint8_t _hweight16(uint16_t x)
{
	uint8_t cnt = 0;
	while (x) {
		cnt += (uint8_t)(x & 1u);
		x >>= 1;
	}
	return cnt;
}

/** 检测 CPU 字节序 */
static bool _is_big_endian(void)
{
	uint16_t a = 0x0100;
	return (bool)(*(uint8_t *)&a);
}

/**
 * 按指定步长反转字节序。
 * step=3 时：AA BB CC → CC BB AA
 */
static void _memswap64(void *buf, uint32_t bytes, uint32_t step)
{
	uint8_t *p = (uint8_t *)buf;
	uint32_t i, j;
	uint8_t temp[8];

	if (step < 2 || step > 8 || bytes < step || (bytes % step) != 0)
		return;

	for (i = 0; i < bytes; i += step) {
		memcpy(temp, p, step);
		for (j = step; j > 0; j--)
			*p++ = temp[j - 1];
	}
}

/* ---- 底层端口访问封装 ---- */

static int _spi_xfer(struct ad4170_dev *dev, uint8_t *buf, uint16_t len)
{
	if (!dev || !dev->port.spi_xfer)
		return AD4170_ERR_INVAL;

	return dev->port.spi_xfer(dev->port.user, buf, buf, len);
}

static void _delay_us(struct ad4170_dev *dev, uint32_t us)
{
	if (dev && dev->port.delay_us)
		dev->port.delay_us(us);
}

static void _delay_ms(struct ad4170_dev *dev, uint32_t ms)
{
	if (dev && dev->port.delay_ms)
		dev->port.delay_ms(ms);
}

/**
 * 读取 RDY 状态。
 * 若用户提供了 rdy_read 回调则读引脚；否则读 DATA_STATUS 寄存器轮询。
 * level: 0 = 数据就绪，1 = 转换进行中
 */
static int _get_rdy(struct ad4170_dev *dev, uint8_t *level)
{
	uint16_t status;
	int ret;

	if (!dev || !level)
		return AD4170_ERR_INVAL;

	if (dev->port.rdy_read)
		return dev->port.rdy_read(dev->port.user, level);

	/* 无 RDY 引脚：改用状态寄存器（速度较慢但无需接线） */
	ret = ad4170_get_status(dev, &status);
	if (ret)
		return ret;

	*level = (status & AD4170_DATA_STATUS_RDYB_MSK) ? 1u : 0u;

	return AD4170_OK;
}

/** 等待一次转换完成（RDY 由高变低），超时返回 false */
bool ad4170_wait_data_ready(struct ad4170_dev *dev)
{
	uint32_t timeout;
	uint8_t level = 1u;
	int ret;

	if (!dev)
		return false;

	timeout = dev->rdy_conv_timeout ? dev->rdy_conv_timeout
		  : AD4170_CFG_DEFAULT_RDY_TIMEOUT;

	while (timeout--) {
		ret = _get_rdy(dev, &level);
		if (ret)
			return false;
		if (level == 0u)
			return true;
	}

	return false;
}

/** 等待 RDY 重新变高（表示数据已被取走），超时返回 false */
static bool _wait_rdy_high(struct ad4170_dev *dev)
{
	uint32_t timeout;
	uint8_t level = 0u;
	int ret;

	if (!dev)
		return false;

	timeout = dev->rdy_conv_timeout ? dev->rdy_conv_timeout
		  : AD4170_CFG_DEFAULT_RDY_TIMEOUT;

	while (timeout--) {
		ret = _get_rdy(dev, &level);
		if (ret)
			return false;
		if (level == 1u)
			return true;
	}

	return false;
}

/* ========================================================================== */
/* 默认配置                                                                    */
/* ========================================================================== */

/** 复位后芯片的默认状态（与官方驱动一致） */
const struct ad4170_config ad4170_config_reset = {
	.pin_muxing = {
		.sync_ctrl = AD4170_SYNC_STANDARD,
	},
	.channel_en = 0x1,
	.map = {
		{.ainm = AD4170_AIN1}, {.ainm = AD4170_AIN1},
		{.ainm = AD4170_AIN1}, {.ainm = AD4170_AIN1},
		{.ainm = AD4170_AIN1}, {.ainm = AD4170_AIN1},
		{.ainm = AD4170_AIN1}, {.ainm = AD4170_AIN1},
		{.ainm = AD4170_AIN1}, {.ainm = AD4170_AIN1},
		{.ainm = AD4170_AIN1}, {.ainm = AD4170_AIN1},
		{.ainm = AD4170_AIN1}, {.ainm = AD4170_AIN1},
		{.ainm = AD4170_AIN1}, {.ainm = AD4170_AIN1}
	},
	.setups = {
		{ .afe = { .bipolar = true, .ref_select = AD4170_REFIN_REFOUT },
		  .filter_fs = 0x4, .gain = 0x555555 },
		{ .afe = { .bipolar = true, .ref_select = AD4170_REFIN_REFOUT },
		  .filter_fs = 0x4, .gain = 0x555555 },
		{ .afe = { .bipolar = true, .ref_select = AD4170_REFIN_REFOUT },
		  .filter_fs = 0x4, .gain = 0x555555 },
		{ .afe = { .bipolar = true, .ref_select = AD4170_REFIN_REFOUT },
		  .filter_fs = 0x4, .gain = 0x555555 },
		{ .afe = { .bipolar = true, .ref_select = AD4170_REFIN_REFOUT },
		  .filter_fs = 0x4, .gain = 0x555555 },
		{ .afe = { .bipolar = true, .ref_select = AD4170_REFIN_REFOUT },
		  .filter_fs = 0x4, .gain = 0x555555 },
		{ .afe = { .bipolar = true, .ref_select = AD4170_REFIN_REFOUT },
		  .filter_fs = 0x4, .gain = 0x555555 },
		{ .afe = { .bipolar = true, .ref_select = AD4170_REFIN_REFOUT },
		  .filter_fs = 0x4, .gain = 0x555555 },
	},
	.ref_control = {
		.ref_en = true,
	},
	.fir_control = {
		.fir_length = 1,
	}
};

/**
 * @brief 获取一份可直接使用的默认配置
 *
 * 默认（针对 AD4190-8）：8 路差分输入
 *       通道 0~7 依次为 AIN0/1, AIN2/3, AIN4/5, AIN6/7,
 *                      AIN8/9, AIN10/11, AIN12/13, AIN14/15
 *       内部振荡器、内部 2.5V 参考、Sinc5+Avg 滤波、连续转换模式、
 *       DIG_AUX1 配置为 RDY 输出、双极性输入、PGA 增益 1。
 */
void ad4170_get_default_config(struct ad4170_config *cfg)
{
	uint8_t i;

	if (!cfg)
		return;

	memset(cfg, 0, sizeof(*cfg));

	/* 引脚复用：DIG_AUX1 输出 RDY，SYNC_IN 使用标准功能，CS 边沿复位接口 */
	cfg->pin_muxing.chan_to_gpio = AD4170_CHANNEL_NOT_TO_GPIO;
	cfg->pin_muxing.dig_aux2_ctrl = AD4170_DIG_AUX2_DISABLED;
	cfg->pin_muxing.dig_aux1_ctrl = AD4170_DIG_AUX1_RDY;
	cfg->pin_muxing.sync_ctrl = AD4170_SYNC_STANDARD;
	cfg->pin_muxing.dig_out_str = AD4170_DIG_STR_DEFAULT;
	cfg->pin_muxing.sdo_rdby_dly = AD4170_SDO_RDY_CSB;

	/* 时钟：内部 16MHz 振荡器，不分频 */
	cfg->clock_ctrl.dclk_divide = AD4170_DCLKDIVBY1;
	cfg->clock_ctrl.clockdiv = AD4170_CLKDIVBY1;
	cfg->clock_ctrl.clocksel = AD4170_INTERNAL_OSC;

	cfg->standby_ctrl = 0;
	cfg->powerdown_sw = 0;
	cfg->error_en = 0;

	/* ADC 控制：连续转换，非连续读（普通寄存器访问） */
	cfg->adc_ctrl.parallel_filt_en = false;
	cfg->adc_ctrl.multi_data_reg_sel = false;
	cfg->adc_ctrl.cont_read_status_en = false;
	cfg->adc_ctrl.cont_read = AD4170_CONT_READ_OFF;
	cfg->adc_ctrl.mode = AD4170_MODE_CONT;

	/* 8 个 Setup 统一初始化，全部使用 Setup 0 的参数 */
	for (i = 0; i < AD4170_NUM_SETUPS; i++) {
		cfg->setups[i].misc.chop_iexc = AD4170_CHOP_IEXC_OFF;
		cfg->setups[i].misc.chop_adc = AD4170_CHOP_OFF;
		cfg->setups[i].misc.burnout = AD4170_BURNOUT_OFF;

		cfg->setups[i].afe.ref_buf_m = AD4170_REF_BUF_PRE;
		cfg->setups[i].afe.ref_buf_p = AD4170_REF_BUF_PRE;
		cfg->setups[i].afe.ref_select = AD4170_REFIN_REFOUT;
		cfg->setups[i].afe.bipolar = true;
		cfg->setups[i].afe.pga_gain = AD4170_PGA_GAIN_1;

		cfg->setups[i].filter.post_filter_sel = AD4170_POST_FILTER_NONE;
		cfg->setups[i].filter.filter_type = AD4170_FILT_SINC5_AVG;
		cfg->setups[i].filter_fs = AD4170_CFG_DEFAULT_FS;

		cfg->setups[i].offset = 0x000000;
		cfg->setups[i].gain = 0x555555;
	}

	/* 通道映射：默认差分输入，每通道使用 Setup 0。
	 * 仅前 AD4170_CFG_MAX_DIFF_PAIRS 个通道能映射到真实引脚，
	 * 超出的通道（芯片不具备对应引脚）映射到 AIN0 占位，避免使用越界的 AIN 编号。 */
	for (i = 0; i < AD4170_NUM_CHANNELS; i++) {
		cfg->setup[i].repeat_n = 0;
		cfg->setup[i].delay_n = AD4170_DLY_0;
		cfg->setup[i].setup_n = 0;

		if (i < AD4170_CFG_MAX_DIFF_PAIRS) {
			cfg->map[i].ainp = (enum ad4170_ain)(AD4170_AIN0 + 2 * i);
			cfg->map[i].ainm = (enum ad4170_ain)(AD4170_AIN0 + 2 * i + 1);
		} else {
			cfg->map[i].ainp = AD4170_AIN0;
			cfg->map[i].ainm = AD4170_AIN0;
		}
	}

	/* 使能前 N 个通道 */
	cfg->channel_en = 0;
	for (i = 0; i < AD4170_CFG_DEFAULT_CHANNELS && i < AD4170_NUM_CHANNELS; i++)
		cfg->channel_en |= (uint16_t)AD4170_CHANNEL(i);

	cfg->ref_control.ref_en = true;   /* 使能内部 2.5V 参考 */
	cfg->v_bias = 0;
	cfg->i_pullup = 0;

	for (i = 0; i < AD4170_NUM_CURRENT_SOURCE; i++) {
		cfg->current_source[i].i_out_pin = AD4170_I_OUT_AIN0;
		cfg->current_source[i].i_out_val = AD4170_I_OUT_0UA;
	}

	cfg->fir_control.fir_mode = AD4170_FIR_DEFAULT;
	cfg->fir_control.coeff_set = AD4170_FIR_COEFF_SET0;
	cfg->fir_control.fir_length = 1;
	cfg->fir_control.fir_coefficients = NULL;

	cfg->dac.enabled = false;
	cfg->dac.gain = AD4170_DAC_GAIN_1;
	cfg->dac.hw_toggle = false;
	cfg->dac.hw_ldac = false;
}

void ad4170_get_default_init_param(struct ad4170_init_param *ip)
{
	if (!ip)
		return;

	memset(ip, 0, sizeof(*ip));

	/* 默认目标器件：AD4190-8（8 差分 / 16 单端，PRODUCT_ID = 0x49） */
	ip->id = ID_AD4190_8;
	ip->rdy_conv_timeout = AD4170_CFG_DEFAULT_RDY_TIMEOUT;
	ip->skip_id_check = false;

	/* SPI 设置：默认关闭 CRC 与短指令，保证最简可通 */
	ip->spi_settings.short_instruction = false;
	ip->spi_settings.crc_enabled = false;
	ip->spi_settings.sync_loss_detect = false;

	ad4170_get_default_config(&ip->config);
}

/* ========================================================================== */
/* 寄存器访问                                                                  */
/* ========================================================================== */

static bool _is_addr_valid(const struct ad4170_dev *dev, uint32_t reg_addr)
{
	uint8_t reg_size = (uint8_t)AD4170_TRANSF_LEN(reg_addr);
	uint32_t addr = AD4170_ADDR(reg_addr);

	/* 短指令模式下最大可读地址 */
	if (dev->spi_settings.short_instruction && addr > 0x7F)
		return false;

	/* 最大有效地址 */
	if (addr > 0x195)
		return false;

	if (reg_size > 4 || reg_size == 0)
		return false;

	return true;
}

static void _spi_resync(struct ad4170_dev *dev)
{
	uint8_t flush_buf[8];

	memset(flush_buf, 0xff, sizeof(flush_buf));
	_spi_xfer(dev, flush_buf, sizeof(flush_buf));
}

static int _verify_sync_pattern(struct ad4170_dev *dev, uint8_t *buf)
{
	uint16_t sync_pattern;

	if (!dev->spi_settings.sync_loss_detect ||
	    dev->config.adc_ctrl.cont_read == AD4170_CONT_TRANSMIT_ON)
		return AD4170_OK;

	sync_pattern = (uint16_t)((buf[0] & 0x7F) << 8);
	if (dev->spi_settings.short_instruction)
		sync_pattern |= (uint8_t)(AD4170_SPI_SYNC_PATTERN & 0xFF);
	else
		sync_pattern |= buf[1];

	if (sync_pattern != AD4170_SPI_SYNC_PATTERN) {
		_spi_resync(dev);
		return AD4170_ERR_COMM;
	}

	return AD4170_OK;
}

int ad4170_spi_reg_read(struct ad4170_dev *dev, uint32_t reg_addr,
			uint32_t *reg_data)
{
	uint8_t buf[7];
	uint8_t icrc = 0;
	uint8_t ocrc = 0;
	uint16_t sz;
	uint16_t i = 0;
	uint16_t di;
	uint8_t reg_size = (uint8_t)AD4170_TRANSF_LEN(reg_addr);
	uint32_t addr = AD4170_ADDR(reg_addr) + reg_size - 1;
	int ret;

	if (!dev || !reg_data || !_is_addr_valid(dev, reg_addr))
		return AD4170_ERR_INVAL;

	if (dev->config.adc_ctrl.cont_read)
		return AD4170_ERR_ACCES;

	memset(buf, 0, sizeof(buf));
	if (dev->spi_settings.short_instruction) {
		buf[i++] = (uint8_t)AD4170_REG_READ_6(addr);
	} else {
		buf[i++] = (uint8_t)(AD4170_REG_READ_14(addr) >> 8);
		buf[i++] = (uint8_t)addr;
	}

	di = i;  /* 数据起始下标 */

	if (dev->spi_settings.crc_enabled) {
		ocrc = _crc8(_crc8_table, buf, i, AD4170_CRC8_INITIAL_VALUE);
		icrc = ocrc;
	}

	i += reg_size;   /* MOSI 补零（memset 已置 0） */
	sz = i;

	if (dev->spi_settings.crc_enabled) {
		ocrc = _crc8(_crc8_table, &buf[di], reg_size, ocrc);
		buf[i++] = ocrc;
		sz = i;
	}

	ret = _spi_xfer(dev, buf, sz);
	if (ret)
		return ret;

	ret = _verify_sync_pattern(dev, buf);
	if (ret)
		return ret;

	if (dev->spi_settings.crc_enabled) {
		icrc = _crc8(_crc8_table, &buf[di], reg_size, icrc);
		if (icrc != buf[sz - 1])
			return AD4170_ERR_BADMSG;
	}

	*reg_data = 0;
	if (dev->big_endian)
		memcpy((uint8_t *)(reg_data + 1) - reg_size, &buf[di], reg_size);
	else {
		memcpy(reg_data, &buf[di], reg_size);
		_memswap64(reg_data, reg_size, reg_size);
	}

	return AD4170_OK;
}

int ad4170_spi_reg_write(struct ad4170_dev *dev, uint32_t reg_addr,
			 uint32_t reg_data)
{
	uint8_t buf[7];
	uint8_t ocrc = 0;
	uint16_t sz;
	uint16_t i = 0;
	uint8_t reg_size = (uint8_t)AD4170_TRANSF_LEN(reg_addr);
	uint32_t addr = AD4170_ADDR(reg_addr) + reg_size - 1;
	int ret;
	uint32_t data = reg_data;

	if (!dev || !_is_addr_valid(dev, reg_addr))
		return AD4170_ERR_INVAL;

	/* 连续读模式下只允许软复位 */
	if ((dev->config.adc_ctrl.cont_read == AD4170_CONT_READ_ON) &&
	    (reg_addr != AD4170_REG_INTERFACE_CONFIG_A))
		return AD4170_ERR_ACCES;

	/* 连续发送模式下只允许软复位或修改 ADC_CTRL */
	if ((dev->config.adc_ctrl.cont_read == AD4170_CONT_TRANSMIT_ON) &&
	    !((reg_addr == AD4170_REG_INTERFACE_CONFIG_A) ||
	      (reg_addr == AD4170_REG_ADC_CTRL)))
		return AD4170_ERR_ACCES;

	if (dev->spi_settings.short_instruction) {
		buf[i++] = (uint8_t)AD4170_REG_WRITE_6(addr);
	} else {
		buf[i++] = (uint8_t)(AD4170_REG_WRITE_14(addr) >> 8);
		buf[i++] = (uint8_t)addr;
	}

	if (dev->big_endian)
		memcpy(&buf[i], (uint8_t *)(&data + 1) - reg_size, reg_size);
	else {
		_memswap64(&data, reg_size, reg_size);
		memcpy(&buf[i], &data, reg_size);
	}
	i += reg_size;

	sz = i;

	if (dev->spi_settings.crc_enabled) {
		ocrc = _crc8(_crc8_table, buf, i, AD4170_CRC8_INITIAL_VALUE);
		buf[i++] = ocrc;
		sz = i;
	}

	ret = _spi_xfer(dev, buf, sz);
	if (ret)
		return ret;

	ret = _verify_sync_pattern(dev, buf);
	if (ret)
		return ret;

	if (dev->spi_settings.crc_enabled) {
		if (ocrc != buf[sz - 1])
			return AD4170_ERR_BADMSG;
	}

	return AD4170_OK;
}

int ad4170_spi_reg_write_mask(struct ad4170_dev *dev, uint32_t reg_addr,
			      uint32_t mask, uint32_t reg_data)
{
	uint32_t reg;
	int ret;

	ret = ad4170_spi_reg_read(dev, reg_addr, &reg);
	if (ret)
		return ret;

	reg &= ~mask;
	reg |= reg_data;

	return ad4170_spi_reg_write(dev, reg_addr, reg);
}

int ad4170_reset_spi_interface(struct ad4170_dev *dev)
{
	/* 复位序列：71 个 1 + 1 个 0，重复 3 次（CS 需全程保持有效） */
	uint8_t buf[] = {0xff, 0xff, 0xff, 0xff, 0xff, 0xff, 0xff, 0xff, 0xfe,
			 0xff, 0xff, 0xff, 0xff, 0xff, 0xff, 0xff, 0xff, 0xfe,
			 0xff, 0xff, 0xff, 0xff, 0xff, 0xff, 0xff, 0xff, 0xfe
			};

	if (!dev)
		return AD4170_ERR_INVAL;

	return _spi_xfer(dev, buf, sizeof(buf));
}

/* ========================================================================== */
/* 数据读取（单次）                                                            */
/* ========================================================================== */

int ad4170_get_data16(struct ad4170_dev *dev, uint16_t *data)
{
	uint32_t reg;
	int ret;

	if (!data)
		return AD4170_ERR_INVAL;

	ret = ad4170_spi_reg_read(dev, AD4170_REG_DATA_16b, &reg);
	if (ret)
		return ret;

	*data = (uint16_t)reg;

	return AD4170_OK;
}

int ad4170_get_data16s(struct ad4170_dev *dev, uint16_t *data, uint8_t *status)
{
	uint32_t reg;
	int ret;

	if (!data || !status)
		return AD4170_ERR_INVAL;

	ret = ad4170_spi_reg_read(dev, AD4170_REG_DATA_16b_STATUS, &reg);
	if (ret)
		return ret;

	*status = (uint8_t)reg;
	*data = (uint16_t)(reg >> 8);

	return AD4170_OK;
}

int ad4170_get_data24(struct ad4170_dev *dev, uint32_t *data)
{
	uint32_t reg;
	int ret;

	if (!data)
		return AD4170_ERR_INVAL;

	ret = ad4170_spi_reg_read(dev, AD4170_REG_DATA_24b, &reg);
	if (ret)
		return ret;

	*data = reg & 0xFFFFFF;

	return AD4170_OK;
}

int ad4170_get_data24s(struct ad4170_dev *dev, uint32_t *data, uint8_t *status)
{
	uint32_t reg;
	int ret;

	if (!data || !status)
		return AD4170_ERR_INVAL;

	ret = ad4170_spi_reg_read(dev, AD4170_REG_DATA_24b_STATUS, &reg);
	if (ret)
		return ret;

	*status = (uint8_t)reg;
	*data = reg >> 8;

	return AD4170_OK;
}

int ad4170_get_data32(struct ad4170_dev *dev, uint32_t *data)
{
	uint32_t reg;
	int ret;

	if (!data)
		return AD4170_ERR_INVAL;

	ret = ad4170_spi_reg_read(dev, AD4170_REG_DATA_32b, &reg);
	if (ret)
		return ret;

	*data = reg;

	return AD4170_OK;
}

int ad4170_get_ch_data(struct ad4170_dev *dev, uint8_t ch, uint32_t *data)
{
	uint32_t reg;
	int ret;

	if (ch >= AD4170_NUM_CHANNELS || !data)
		return AD4170_ERR_INVAL;

	ret = ad4170_spi_reg_read(dev, AD4170_REG_DATA_PER_CHANNEL(ch), &reg);
	if (ret)
		return ret;

	*data = reg;

	return AD4170_OK;
}

int ad4170_get_status(struct ad4170_dev *dev, uint16_t *status)
{
	int ret;
	uint32_t reg;

	if (!dev || !status)
		return AD4170_ERR_INVAL;

	ret = ad4170_spi_reg_read(dev, AD4170_REG_DATA_STATUS, &reg);
	if (ret)
		return ret;

	*status = (uint16_t)reg;

	return AD4170_OK;
}

/* ========================================================================== */
/* 数据读取（多采样，按通道顺序轮流存放）                                      */
/* ========================================================================== */

static int _ad4170_read(struct ad4170_dev *dev, uint32_t *pbuf,
			uint16_t nb_samples, uint32_t reg)
{
	int ret;
	uint16_t ch, repeat;
	uint32_t *p = pbuf;

	if (!dev || !pbuf)
		return AD4170_ERR_INVAL;

	if (!nb_samples)
		return AD4170_OK;

	while (nb_samples) {
		for (ch = 0; ch < AD4170_NUM_CHANNELS; ch++) {
			repeat = dev->config.setup[ch].repeat_n;
			/* 只使能一个通道时忽略 repeat 设置 */
			if (_hweight16(dev->config.channel_en) == 1)
				repeat = 0;

			do {
				if (!(dev->config.channel_en & AD4170_CHANNEL(ch)))
					continue;

				/* 等待数据就绪 */
				if (!ad4170_wait_data_ready(dev))
					return AD4170_ERR_TIMEDOUT;

				ret = ad4170_spi_reg_read(dev, reg, p);
				if (ret)
					return ret;

				/* 等待 RDY 回到高电平 */
				if (!_wait_rdy_high(dev))
					return AD4170_ERR_TIMEDOUT;

				p++;
				nb_samples--;
			} while (repeat-- && nb_samples);

			if (!nb_samples)
				break;
		}
	}

	return AD4170_OK;
}

int ad4170_read16(struct ad4170_dev *dev, uint32_t *pbuf, uint16_t nb_samples)
{
	return _ad4170_read(dev, pbuf, nb_samples, AD4170_REG_DATA_16b);
}

int ad4170_read16s(struct ad4170_dev *dev, uint32_t *pbuf, uint16_t nb_samples)
{
	return _ad4170_read(dev, pbuf, nb_samples, AD4170_REG_DATA_16b_STATUS);
}

int ad4170_read24(struct ad4170_dev *dev, uint32_t *pbuf, uint16_t nb_samples)
{
	return _ad4170_read(dev, pbuf, nb_samples, AD4170_REG_DATA_24b);
}

int ad4170_read24s(struct ad4170_dev *dev, uint32_t *pbuf, uint16_t nb_samples)
{
	return _ad4170_read(dev, pbuf, nb_samples, AD4170_REG_DATA_24b_STATUS);
}

int ad4170_read32(struct ad4170_dev *dev, uint32_t *pbuf, uint16_t nb_samples)
{
	return _ad4170_read(dev, pbuf, nb_samples, AD4170_REG_DATA_32b);
}

int ad4170_read_single_channel(struct ad4170_dev *dev, uint8_t ch,
			       uint32_t *data)
{
	uint16_t old_en;
	int ret;

	if (!dev || !data || ch >= AD4170_NUM_CHANNELS)
		return AD4170_ERR_INVAL;

	old_en = dev->config.channel_en;

	/* 已处于单通道模式则直接读取，避免不必要的重配置与等待 */
	if (old_en == (uint16_t)AD4170_CHANNEL(ch))
		return ad4170_get_data24(dev, data);

	ret = ad4170_set_channel_en(dev, (uint16_t)AD4170_CHANNEL(ch));
	if (ret)
		return ret;

	/* 切换通道后需等待滤波器重新建立 */
	if (!ad4170_wait_data_ready(dev)) {
		ad4170_set_channel_en(dev, old_en);
		return AD4170_ERR_TIMEDOUT;
	}

	ret = ad4170_get_data24(dev, data);

	/* 恢复原有通道配置（忽略恢复失败，优先返回读取结果） */
	ad4170_set_channel_en(dev, old_en);

	return ret;
}

/* ---- 连续读模式 ---- */

static int _continuous_read_one(struct ad4170_dev *dev, uint32_t *data_out,
				uint8_t *status_out, bool exit)
{
	int ret;
	uint8_t icrc;
	uint8_t buf[5];
	uint16_t sz = 3;
	bool status_en = dev->config.adc_ctrl.cont_read_status_en;

	sz += (uint16_t)(status_en ? 1 : 0);
	sz += (uint16_t)(dev->spi_settings.crc_enabled ? 1 : 0);

	if (!status_out && status_en)
		return AD4170_ERR_INVAL;

	memset(buf, 0, sz);
	if (exit)
		buf[0] = 0xa5;

	if (!ad4170_wait_data_ready(dev))
		return AD4170_ERR_TIMEDOUT;

	ret = _spi_xfer(dev, buf, sz);
	if (ret)
		return ret;

	*data_out = ((uint32_t)buf[0] << 16) | ((uint32_t)buf[1] << 8) | buf[2];
	if (status_en)
		*status_out = buf[3];

	if (dev->spi_settings.crc_enabled && !exit) {
		icrc = _crc8(_crc8_table, buf, (uint16_t)(sz - 1),
			     AD4170_CRC8_INITIAL_VALUE);
		if (icrc != buf[sz - 1])
			return AD4170_ERR_BADMSG;
	}

	if (!_wait_rdy_high(dev))
		return AD4170_ERR_TIMEDOUT;

	return AD4170_OK;
}

int ad4170_continuous_read(struct ad4170_dev *dev, uint32_t *data_out,
			   uint8_t *status_out, uint16_t nb_samples)
{
	int ret;
	uint16_t ch, repeat, i = 0;

	if (!data_out || !status_out)
		return AD4170_ERR_INVAL;

	if (!nb_samples)
		return AD4170_OK;

	while (nb_samples) {
		for (ch = 0; ch < AD4170_NUM_CHANNELS; ch++) {
			repeat = dev->config.setup[ch].repeat_n;
			if (_hweight16(dev->config.channel_en) == 1)
				repeat = 0;

			do {
				if (!(dev->config.channel_en & AD4170_CHANNEL(ch)))
					continue;

				ret = _continuous_read_one(dev, &data_out[i],
							   &status_out[i], false);
				if (ret)
					return ret;

				i++;
				nb_samples--;
			} while (repeat-- && nb_samples);

			if (!nb_samples)
				break;
		}
	}

	return AD4170_OK;
}

int ad4170_continuous_read_exit(struct ad4170_dev *dev)
{
	int ret;
	uint32_t data;
	uint8_t status;

	if (!dev)
		return AD4170_ERR_INVAL;

	if (dev->config.adc_ctrl.cont_read != AD4170_CONT_READ_ON)
		return AD4170_ERR_ACCES;

	ret = _continuous_read_one(dev, &data, &status, true);

	if (!ret)
		dev->config.adc_ctrl.cont_read = AD4170_CONT_READ_OFF;

	return ret;
}

int ad4170_continuous_transmit_exit(struct ad4170_dev *dev)
{
	int ret;
	struct ad4170_adc_ctrl adc_ctrl;

	if (!dev)
		return AD4170_ERR_INVAL;

	if (dev->config.adc_ctrl.cont_read != AD4170_CONT_TRANSMIT_ON)
		return AD4170_ERR_ACCES;

	adc_ctrl = dev->config.adc_ctrl;
	adc_ctrl.cont_read = AD4170_CONT_READ_OFF;

	ret = ad4170_set_adc_ctrl(dev, adc_ctrl);
	/* TDM 模式下从机可能仍在 MISO 上输出数据导致 CRC 失败，忽略该错误 */
	if (ret && ret != AD4170_ERR_BADMSG)
		return ret;

	dev->config.adc_ctrl.cont_read = AD4170_CONT_READ_OFF;

	return AD4170_OK;
}

/* ========================================================================== */
/* 复位与配置                                                                  */
/* ========================================================================== */

int ad4170_reset(struct ad4170_dev *dev)
{
	int ret;

	if (!dev)
		return AD4170_ERR_INVAL;

	ret = ad4170_spi_reg_write_mask(dev,
					AD4170_REG_INTERFACE_CONFIG_A,
					AD4170_SW_RESET_MSK | AD4170_SW_RESETX_MSK,
					AD4170_SW_RESET_MSK | AD4170_SW_RESETX_MSK);
	if (ret)
		return ret;

	/* 上电建立时间 */
	_delay_us(dev, 200);

	/* 同步驱动内部状态与芯片复位后的默认值 */
	dev->config = ad4170_config_reset;

	return AD4170_OK;
}

int ad4170_set_spi_settings(struct ad4170_dev *dev,
			    const struct ad4170_spi_settings *spi_settings)
{
	int ret;

	if (!dev || !spi_settings)
		return AD4170_ERR_INVAL;

	dev->spi_settings.sync_loss_detect = spi_settings->sync_loss_detect;

	/* 先下发 CRC 配置，确保后续指令带正确 CRC */
	ret = ad4170_spi_reg_write_mask(dev,
					AD4170_REG_INTERFACE_CONFIG_C,
					AD4170_INTERFACE_CONFIG_C_CRC_MSK,
					AD4170_INTERFACE_CONFIG_C_CRC((uint8_t)spi_settings->crc_enabled));
	if (ret)
		return ret;
	else
		dev->spi_settings.crc_enabled = spi_settings->crc_enabled;

	ret = ad4170_spi_reg_write_mask(dev,
					AD4170_REG_INTERFACE_CONFIG_B,
					AD4170_INTERFACE_CONFIG_B_SHORT_INSTRUCTION_MSK,
					AD4170_INTERFACE_CONFIG_B_SHORT_INSTRUCTION(spi_settings->short_instruction));
	if (ret)
		return ret;

	dev->spi_settings.short_instruction = spi_settings->short_instruction;

	return AD4170_OK;
}

int ad4170_set_pin_muxing(struct ad4170_dev *dev,
			  struct ad4170_pin_muxing pin_muxing)
{
	uint32_t reg;
	int ret;

	if (!dev)
		return AD4170_ERR_INVAL;

	reg = ad4170_field_prep(AD4170_PIN_MUXING_CHAN_TO_GPIO_MSK,
				pin_muxing.chan_to_gpio);
	reg |= ad4170_field_prep(AD4170_PIN_MUXING_DIG_AUX2_CTRL_MSK,
				 pin_muxing.dig_aux2_ctrl);
	reg |= ad4170_field_prep(AD4170_PIN_MUXING_DIG_AUX1_CTRL_MSK,
				 pin_muxing.dig_aux1_ctrl);
	reg |= ad4170_field_prep(AD4170_PIN_MUXING_SYNC_CTRL_MSK,
				 pin_muxing.sync_ctrl);
	reg |= ad4170_field_prep(AD4170_PIN_MUXING_DIG_OUT_STR_MSK,
				 pin_muxing.dig_out_str);
	reg |= ad4170_field_prep(AD4170_PIN_MUXING_SDO_RDBY_DLY_MSK,
				 pin_muxing.sdo_rdby_dly);

	ret = ad4170_spi_reg_write(dev, AD4170_REG_PIN_MUXING, reg);
	if (ret)
		return ret;

	dev->config.pin_muxing = pin_muxing;

	return AD4170_OK;
}

int ad4170_set_dclk_div(struct ad4170_dev *dev, enum ad4170_dclk_div div)
{
	int ret;
	uint16_t reg;

	if (!dev)
		return AD4170_ERR_INVAL;
	if (dev->config.clock_ctrl.dclk_divide == div)
		return AD4170_OK;

	reg = (uint16_t)ad4170_field_prep(AD4170_CLOCK_CTRL_DCLK_DIVIDE_MSK, div);
	ret = ad4170_spi_reg_write_mask(dev, AD4170_REG_CLOCK_CTRL,
					AD4170_CLOCK_CTRL_DCLK_DIVIDE_MSK, reg);
	if (ret)
		return ret;

	dev->config.clock_ctrl.dclk_divide = div;

	return AD4170_OK;
}

int ad4170_set_mclk_div(struct ad4170_dev *dev, enum ad4170_mclk_div div)
{
	int ret;
	uint16_t reg;

	if (!dev)
		return AD4170_ERR_INVAL;
	if (dev->config.clock_ctrl.clockdiv == div)
		return AD4170_OK;

	reg = (uint16_t)ad4170_field_prep(AD4170_CLOCK_CTRL_CLOCKDIV_MSK, div);
	ret = ad4170_spi_reg_write_mask(dev, AD4170_REG_CLOCK_CTRL,
					AD4170_CLOCK_CTRL_CLOCKDIV_MSK, reg);
	if (ret)
		return ret;

	dev->config.clock_ctrl.clockdiv = div;

	return AD4170_OK;
}

int ad4170_set_clocksel(struct ad4170_dev *dev, enum ad4170_clocksel sel)
{
	int ret;
	uint16_t reg;

	if (!dev)
		return AD4170_ERR_INVAL;
	if (dev->config.clock_ctrl.clocksel == sel)
		return AD4170_OK;

	reg = (uint16_t)ad4170_field_prep(AD4170_CLOCK_CTRL_CLOCKSEL_MSK, sel);
	ret = ad4170_spi_reg_write_mask(dev, AD4170_REG_CLOCK_CTRL,
					AD4170_CLOCK_CTRL_CLOCKSEL_MSK, reg);
	if (ret)
		return ret;

	dev->config.clock_ctrl.clocksel = sel;

	return AD4170_OK;
}

int ad4170_set_standby_ctrl(struct ad4170_dev *dev, uint16_t standby_ctrl)
{
	int ret;

	if (!dev)
		return AD4170_ERR_INVAL;

	ret = ad4170_spi_reg_write(dev, AD4170_REG_STANDBY_CTRL, standby_ctrl);
	if (ret)
		return ret;

	dev->config.standby_ctrl = standby_ctrl;

	return AD4170_OK;
}

int ad4170_set_powerdown_sw(struct ad4170_dev *dev, uint16_t powerdown_sw)
{
	int ret;

	if (!dev)
		return AD4170_ERR_INVAL;

	ret = ad4170_spi_reg_write(dev, AD4170_REG_POWER_DOWN_SW, powerdown_sw);
	if (ret)
		return ret;

	dev->config.powerdown_sw = powerdown_sw;

	return AD4170_OK;
}

int ad4170_set_error_en(struct ad4170_dev *dev, uint16_t error_en)
{
	int ret;

	if (!dev)
		return AD4170_ERR_INVAL;

	ret = ad4170_spi_reg_write(dev, AD4170_REG_ERROR_EN, error_en);
	if (ret)
		return ret;

	dev->config.error_en = error_en;

	return AD4170_OK;
}

int ad4170_set_error(struct ad4170_dev *dev, uint16_t error)
{
	return ad4170_spi_reg_write(dev, AD4170_REG_ERROR, error);
}

int ad4170_get_error(struct ad4170_dev *dev, uint16_t *error)
{
	int ret;
	uint32_t reg;

	if (!dev || !error)
		return AD4170_ERR_INVAL;

	ret = ad4170_spi_reg_read(dev, AD4170_REG_ERROR, &reg);
	if (ret)
		return ret;

	*error = (uint16_t)reg;

	return AD4170_OK;
}

int ad4170_set_adc_ctrl(struct ad4170_dev *dev, struct ad4170_adc_ctrl adc_ctrl)
{
	uint32_t reg;
	int ret;

	if (!dev)
		return AD4170_ERR_INVAL;

	reg = ad4170_field_prep(AD4170_ADC_CTRL_PARALLEL_FILT_EN_MSK,
				adc_ctrl.parallel_filt_en);
	reg |= ad4170_field_prep(AD4170_ADC_CTRL_MULTI_DATA_REG_SEL_MSK,
				 adc_ctrl.multi_data_reg_sel);
	reg |= ad4170_field_prep(AD4170_ADC_CTRL_CONT_READ_STATUS_EN_MSK,
				 adc_ctrl.cont_read_status_en);
	reg |= ad4170_field_prep(AD4170_REG_CTRL_CONT_READ_MSK, adc_ctrl.cont_read);
	reg |= ad4170_field_prep(AD4170_REG_CTRL_MODE_MSK, adc_ctrl.mode);

	ret = ad4170_spi_reg_write(dev, AD4170_REG_ADC_CTRL, reg);
	if (ret)
		return ret;

	dev->config.adc_ctrl = adc_ctrl;

	return AD4170_OK;
}

int ad4170_set_channel_en(struct ad4170_dev *dev, uint16_t channel_en)
{
	int ret;

	if (!dev)
		return AD4170_ERR_INVAL;

	ret = ad4170_spi_reg_write(dev, AD4170_REG_CHANNEL_EN, channel_en);
	if (ret)
		return ret;

	dev->config.channel_en = channel_en;

	return AD4170_OK;
}

int ad4170_set_channel_setup(struct ad4170_dev *dev, uint8_t ch,
			     struct ad4170_channel_setup setup)
{
	int ret;
	uint32_t reg;

	if (!dev || ch >= AD4170_NUM_CHANNELS)
		return AD4170_ERR_INVAL;

	reg = ad4170_field_prep(AD4170_CHANNEL_SETUPN_REPEAT_N_MSK, setup.repeat_n);
	reg |= ad4170_field_prep(AD4170_CHANNEL_SETUPN_DELAY_N_MSK, setup.delay_n);
	reg |= ad4170_field_prep(AD4170_CHANNEL_SETUPN_SETUP_N_MSK, setup.setup_n);

	ret = ad4170_spi_reg_write(dev, AD4170_REG_ADC_CHANNEL_SETUP(ch), reg);
	if (ret)
		return ret;

	dev->config.setup[ch] = setup;

	return AD4170_OK;
}

int ad4170_set_channel_map(struct ad4170_dev *dev, uint8_t ch,
			   struct ad4170_channel_map map)
{
	int ret;
	uint32_t reg;

	if (!dev || ch >= AD4170_NUM_CHANNELS)
		return AD4170_ERR_INVAL;

	reg = ad4170_field_prep(AD4170_CHANNEL_MAPN_AINP_MSK, map.ainp);
	reg |= ad4170_field_prep(AD4170_CHANNEL_MAPN_AINM_MSK, map.ainm);

	ret = ad4170_spi_reg_write(dev, AD4170_REG_ADC_CHANNEL_MAP(ch), reg);
	if (ret)
		return ret;

	dev->config.map[ch] = map;

	return AD4170_OK;
}

int ad4170_set_setup(struct ad4170_dev *dev, uint8_t n, struct ad4170_setup setup)
{
	int ret;
	uint32_t reg;

	if (!dev || n >= AD4170_NUM_SETUPS)
		return AD4170_ERR_INVAL;

	reg = ad4170_field_prep(AD4170_ADC_SETUPS_MISC_CHOP_IEXC_MSK,
				setup.misc.chop_iexc);
	reg |= ad4170_field_prep(AD4170_ADC_SETUPS_MISC_CHOP_ADC_MSK,
				 setup.misc.chop_adc);
	reg |= ad4170_field_prep(AD4170_ADC_SETUPS_MISC_BURNOUT_MSK,
				 setup.misc.burnout);
	ret = ad4170_spi_reg_write(dev, AD4170_REG_ADC_SETUPS_MISC(n), reg);
	if (ret)
		return ret;

	dev->config.setups[n].misc = setup.misc;

	reg = ad4170_field_prep(AD4170_ADC_SETUPS_AFE_REF_BUF_M_MSK,
				setup.afe.ref_buf_m);
	reg |= ad4170_field_prep(AD4170_ADC_SETUPS_AFE_REF_BUF_P_MSK,
				 setup.afe.ref_buf_p);
	reg |= ad4170_field_prep(AD4170_ADC_SETUPS_AFE_REF_SELECT_MSK,
				 setup.afe.ref_select);
	reg |= ad4170_field_prep(AD4170_ADC_SETUPS_AFE_BIPOLAR_MSK,
				 setup.afe.bipolar);
	reg |= ad4170_field_prep(AD4170_ADC_SETUPS_AFE_PGA_GAIN_MSK,
				 setup.afe.pga_gain);
	ret = ad4170_spi_reg_write(dev, AD4170_REG_ADC_SETUPS_AFE(n), reg);
	if (ret)
		return ret;

	dev->config.setups[n].afe = setup.afe;

	reg = ad4170_field_prep(AD4170_ADC_SETUPS_POST_FILTER_SEL_MSK,
				setup.filter.post_filter_sel);
	reg |= ad4170_field_prep(AD4170_ADC_SETUPS_FILTER_TYPE_MSK,
				 setup.filter.filter_type);
	ret = ad4170_spi_reg_write(dev, AD4170_REG_ADC_SETUPS_FILTER(n), reg);
	if (ret)
		return ret;

	dev->config.setups[n].filter = setup.filter;

	reg = setup.filter_fs;
	ret = ad4170_spi_reg_write(dev, AD4170_REG_ADC_SETUPS_FILTER_FS(n), reg);
	if (ret)
		return ret;

	dev->config.setups[n].filter_fs = setup.filter_fs;

	reg = setup.offset;
	ret = ad4170_spi_reg_write(dev, AD4170_REG_ADC_SETUPS_OFFSET(n), reg);
	if (ret)
		return ret;

	dev->config.setups[n].offset = setup.offset;

	reg = setup.gain;
	ret = ad4170_spi_reg_write(dev, AD4170_REG_ADC_SETUPS_GAIN(n), reg);
	if (ret)
		return ret;

	dev->config.setups[n].gain = setup.gain;

	return AD4170_OK;
}

int ad4170_set_channel_odr(struct ad4170_dev *dev, uint8_t setup_n,
			   enum ad4170_filter_type filt, uint16_t fs)
{
	struct ad4170_setup s;
	int ret;

	if (!dev || setup_n >= AD4170_NUM_SETUPS)
		return AD4170_ERR_INVAL;

	s = dev->config.setups[setup_n];
	s.filter.filter_type = filt;
	s.filter_fs = fs;

	ret = ad4170_spi_reg_write(dev, AD4170_REG_ADC_SETUPS_FILTER(setup_n),
				   ad4170_field_prep(AD4170_ADC_SETUPS_POST_FILTER_SEL_MSK,
						   s.filter.post_filter_sel) |
				   ad4170_field_prep(AD4170_ADC_SETUPS_FILTER_TYPE_MSK, filt));
	if (ret)
		return ret;

	ret = ad4170_spi_reg_write(dev, AD4170_REG_ADC_SETUPS_FILTER_FS(setup_n), fs);
	if (ret)
		return ret;

	dev->config.setups[setup_n] = s;

	return AD4170_OK;
}

int ad4170_set_channel_gain(struct ad4170_dev *dev, uint8_t setup_n,
			    enum ad4170_pga_gain gain, bool bipolar)
{
	struct ad4170_setup s;
	uint32_t reg;
	int ret;

	if (!dev || setup_n >= AD4170_NUM_SETUPS)
		return AD4170_ERR_INVAL;

	s = dev->config.setups[setup_n];
	s.afe.pga_gain = gain;
	s.afe.bipolar = bipolar;

	reg = ad4170_field_prep(AD4170_ADC_SETUPS_AFE_REF_BUF_M_MSK, s.afe.ref_buf_m);
	reg |= ad4170_field_prep(AD4170_ADC_SETUPS_AFE_REF_BUF_P_MSK, s.afe.ref_buf_p);
	reg |= ad4170_field_prep(AD4170_ADC_SETUPS_AFE_REF_SELECT_MSK, s.afe.ref_select);
	reg |= ad4170_field_prep(AD4170_ADC_SETUPS_AFE_BIPOLAR_MSK, bipolar);
	reg |= ad4170_field_prep(AD4170_ADC_SETUPS_AFE_PGA_GAIN_MSK, gain);

	ret = ad4170_spi_reg_write(dev, AD4170_REG_ADC_SETUPS_AFE(setup_n), reg);
	if (ret)
		return ret;

	dev->config.setups[setup_n] = s;

	return AD4170_OK;
}

int ad4170_set_ref_control(struct ad4170_dev *dev, bool enable)
{
	int ret;

	if (!dev)
		return AD4170_ERR_INVAL;

	ret = ad4170_spi_reg_write(dev, AD4170_REG_REF_CONTROL, enable ? 1 : 0);
	if (ret)
		return ret;

	dev->config.ref_control.ref_en = enable;

	return AD4170_OK;
}

int ad4170_set_v_bias(struct ad4170_dev *dev, uint16_t ch_mask)
{
	int ret;

	if (!dev)
		return AD4170_ERR_INVAL;

	ret = ad4170_spi_reg_write(dev, AD4170_REG_V_BIAS, ch_mask);
	if (ret)
		return ret;

	dev->config.v_bias = ch_mask;

	return AD4170_OK;
}

int ad4170_set_i_pullup(struct ad4170_dev *dev, uint16_t ch_mask)
{
	int ret;

	if (!dev)
		return AD4170_ERR_INVAL;

	ret = ad4170_spi_reg_write(dev, AD4170_REG_I_PULLUP, ch_mask);
	if (ret)
		return ret;

	dev->config.i_pullup = ch_mask;

	return AD4170_OK;
}

int ad4170_set_current_source(struct ad4170_dev *dev, uint8_t n,
			      struct ad4170_current_source current_source)
{
	int ret;
	uint32_t reg;

	if (!dev || n >= AD4170_NUM_CURRENT_SOURCE)
		return AD4170_ERR_INVAL;

	reg = ad4170_field_prep(AD4170_CURRENT_SOURCE_I_OUT_PIN_MSK,
				current_source.i_out_pin);
	reg |= ad4170_field_prep(AD4170_CURRENT_SOURCE_I_OUT_VAL_MSK,
				 current_source.i_out_val);

	ret = ad4170_spi_reg_write(dev, AD4170_REG_CURRENT_SOURCE(n), reg);
	if (ret)
		return ret;

	dev->config.current_source[n] = current_source;

	return AD4170_OK;
}

int ad4170_set_fir_control(struct ad4170_dev *dev,
			   struct ad4170_fir_control fir_control)
{
	int ret;
	uint32_t reg;
	uint8_t fir_coeff_wr_start_addr;
	uint8_t fir_coeff_wr_end_addr;
	uint8_t fir_coeff_wr_addr_indx;
	uint8_t fir_coeff_data_indx = 0;

	if (!dev)
		return AD4170_ERR_INVAL;

	reg = ad4170_field_prep(AD4170_FIR_CONTROL_FIR_MODE_MSK,
				fir_control.fir_mode);
	reg |= ad4170_field_prep(AD4170_FIR_CONTROL_COEFF_SET_MSK,
				 fir_control.coeff_set);
	reg |= ad4170_field_prep(AD4170_FIR_CONTROL_FIR_LENGTH_MSK,
				 fir_control.fir_length);
	ret = ad4170_spi_reg_write(dev, AD4170_REG_FIR_CONTROL, reg);
	if (ret)
		return ret;

	if ((fir_control.fir_length > 0) &&
	    (fir_control.fir_length <= AD4170_FIR_COEFF_MAX_LENGTH) &&
	    (fir_control.fir_mode != AD4170_FIR_DEFAULT) &&
	    (fir_control.fir_coefficients != NULL)) {

		if (fir_control.coeff_set == AD4170_FIR_COEFF_SET0) {
			fir_coeff_wr_start_addr = 0;
			fir_coeff_wr_end_addr = fir_control.fir_length;
		} else if (fir_control.coeff_set == AD4170_FIR_COEFF_SET1) {
			fir_coeff_wr_start_addr = AD4170_FIR_COEFF_MAX_LENGTH;
			fir_coeff_wr_end_addr = (uint8_t)(AD4170_FIR_COEFF_MAX_LENGTH +
							 fir_control.fir_length);
		} else {
			return AD4170_ERR_INVAL;
		}

		for (fir_coeff_wr_addr_indx = fir_coeff_wr_start_addr;
		     fir_coeff_wr_addr_indx < fir_coeff_wr_end_addr;
		     fir_coeff_wr_addr_indx++, fir_coeff_data_indx++) {
			ret = ad4170_spi_reg_write(dev, AD4170_REG_COEFF_ADDRESS,
						   fir_coeff_wr_addr_indx);
			if (ret)
				return ret;

			ret = ad4170_spi_reg_write(dev, AD4170_REG_COEFF_WRITE_DATA,
						   (uint32_t)fir_control.fir_coefficients[fir_coeff_data_indx]);
			if (ret)
				return ret;
		}
	}

	dev->config.fir_control = fir_control;

	return AD4170_OK;
}

int ad4170_set_dac_config(struct ad4170_dev *dev, struct ad4170_dac_config config)
{
	int ret;
	uint32_t reg;

	if (!dev)
		return AD4170_ERR_INVAL;

	reg = ad4170_field_prep(AD4170_REG_DAC_SPAN_DAC_GAIN_MSK, config.gain);
	ret = ad4170_spi_reg_write(dev, AD4170_REG_DAC_SPAN, reg);
	if (ret)
		return ret;

	dev->config.dac.gain = config.gain;

	reg = ad4170_field_prep(AD4170_REG_DAC_HW_LDAC_MASK_HW_LDAC_EN_MSK,
				config.hw_ldac);
	ret = ad4170_spi_reg_write(dev, AD4170_REG_DAC_HW_LDAC_MASK, reg);
	if (ret)
		return ret;

	dev->config.dac.hw_ldac = config.hw_ldac;

	if (config.hw_ldac) {
		struct ad4170_pin_muxing pin_muxing = dev->config.pin_muxing;
		pin_muxing.dig_aux2_ctrl = AD4170_DIG_AUX2_LDAC;
		ret = ad4170_set_pin_muxing(dev, pin_muxing);
		if (ret)
			return ret;
	}

	reg = ad4170_field_prep(AD4170_REG_DAC_HW_TOGGLE_MASK_HW_TOGGLE_EN_MSK,
				config.hw_toggle);
	ret = ad4170_spi_reg_write(dev, AD4170_REG_DAC_HW_TOGGLE_MASK, reg);
	if (ret)
		return ret;

	dev->config.dac.hw_toggle = config.hw_toggle;

	reg = ad4170_field_prep(AD4170_REG_DAC_CHANNEL_EN_DAC_EN_MSK, config.enabled);
	ret = ad4170_spi_reg_write(dev, AD4170_REG_DAC_CHANNEL_EN, reg);
	if (ret)
		return ret;

	dev->config.dac.enabled = config.enabled;

	return AD4170_OK;
}

int ad4170_set_dac_data(struct ad4170_dev *dev, uint16_t code)
{
	return ad4170_spi_reg_write(dev, AD4170_REG_DAC_DATA(0),
				    ad4170_field_prep(AD4170_REG_DAC_DATA_MSK, code));
}

int ad4170_set_dac_inputa(struct ad4170_dev *dev, uint16_t code)
{
	return ad4170_spi_reg_write(dev, AD4170_REG_DAC_INPUTA(0),
				    ad4170_field_prep(AD4170_REG_DAC_DATA_MSK, code));
}

int ad4170_set_dac_inputb(struct ad4170_dev *dev, uint16_t code)
{
	return ad4170_spi_reg_write(dev, AD4170_REG_DAC_INPUTB(0),
				    ad4170_field_prep(AD4170_REG_DAC_DATA_MSK, code));
}

int ad4170_dac_sw_ldac(struct ad4170_dev *dev, bool polarity)
{
	return ad4170_spi_reg_write(dev, AD4170_REG_DAC_SW_LDAC_TRIGGERS,
				    ad4170_field_prep(AD4170_REG_DAC_SW_LDAC_TRIGGERS_SW_LDAC_EN_MSK,
						    polarity));
}

int ad4170_dac_sw_toggle(struct ad4170_dev *dev, bool polarity)
{
	return ad4170_spi_reg_write(dev, AD4170_REG_DAC_SW_TOGGLE_TRIGGERS,
				    ad4170_field_prep(AD4170_REG_DAC_SW_TOGGLE_TRIGGERS_SW_TOGGLE_MSK,
						    polarity));
}

int ad4170_dac_hw_toggle(struct ad4170_dev *dev, bool polarity)
{
	if (!dev)
		return AD4170_ERR_INVAL;

	if (!dev->port.aux2_write ||
	    (dev->config.pin_muxing.dig_aux2_ctrl != AD4170_DIG_AUX2_LDAC))
		return AD4170_ERR_NOSUP;

	return dev->port.aux2_write(dev->port.user, polarity ? 1u : 0u);
}

/* ========================================================================== */
/* 初始化                                                                      */
/* ========================================================================== */

static int _scratchpad_test(struct ad4170_dev *dev, uint8_t pattern)
{
	int ret;
	uint32_t reg;

	ret = ad4170_spi_reg_write(dev, AD4170_REG_SCRATCH_PAD, pattern);
	if (ret)
		return ret;

	ret = ad4170_spi_reg_read(dev, AD4170_REG_SCRATCH_PAD, &reg);
	if (ret)
		return ret;

	if (reg != pattern)
		return AD4170_ERR_FAULT;

	return AD4170_OK;
}

int ad4170_init(struct ad4170_dev *dev, const struct ad4170_init_param *init_param)
{
	int ret;
	int32_t ch;
	uint32_t reg;
	uint16_t status;
	uint8_t prod_id_h_expected = 0;
	uint8_t prod_id_l_expected = 0;

	if (!dev || !init_param)
		return AD4170_ERR_INVAL;

	/* 必需回调检查 */
	if (!init_param->port.spi_xfer || !init_param->port.delay_us ||
	    !init_param->port.delay_ms)
		return AD4170_ERR_INVAL;

	memset(dev, 0, sizeof(*dev));

	dev->id = init_param->id;
	dev->port = init_param->port;
	dev->spi_settings = init_param->spi_settings;
	dev->rdy_conv_timeout = init_param->rdy_conv_timeout ?
				init_param->rdy_conv_timeout :
				AD4170_CFG_DEFAULT_RDY_TIMEOUT;
	dev->big_endian = _is_big_endian();
	dev->config = ad4170_config_reset;

	/* CRC 表只需初始化一次 */
	if (!_crc8_table_ready) {
		_crc8_populate_msb(_crc8_table, AD4170_CRC8_POLYNOMIAL);
		_crc8_table_ready = true;
	}

	/* 硬件上电稳定时间 */
	_delay_ms(dev, 100);

	/* 先复位 SPI 接口，再软复位器件 */
	ret = ad4170_reset_spi_interface(dev);
	if (ret)
		return ret;

	ret = ad4170_reset(dev);
	if (ret)
		return ret;

	ret = ad4170_set_spi_settings(dev, &init_param->spi_settings);
	if (ret)
		return ret;

	/* 产品 ID 校验 */
	if (!init_param->skip_id_check) {
		switch (dev->id) {
		case ID_AD4170:
		case ID_AD4171:
		case ID_AD4172:
			prod_id_l_expected = AD4170_PRODUCT_ID_L_VALUE;
			prod_id_h_expected = AD4170_PRODUCT_ID_H_VALUE;
			break;
		case ID_AD4190:
		case ID_AD4195:
			prod_id_l_expected = AD4190_PRODUCT_ID_L_VALUE;
			prod_id_h_expected = AD4190_PRODUCT_ID_H_VALUE;
			break;
		case ID_AD4190_8:
			prod_id_l_expected = AD4190_8_PRODUCT_ID_L_VALUE;
			prod_id_h_expected = AD4190_8_PRODUCT_ID_H_VALUE;
			break;
		case ID_AD4195_8:
			prod_id_l_expected = AD4195_8_PRODUCT_ID_L_VALUE;
			prod_id_h_expected = AD4195_8_PRODUCT_ID_H_VALUE;
			break;
		default:
			return AD4170_ERR_INVAL;
		}

		ret = ad4170_spi_reg_read(dev, AD4170_REG_PRODUCT_ID_L, &reg);
		if (ret)
			return ret;
		if (reg != prod_id_l_expected)
			return AD4170_ERR_FAULT;

		ret = ad4170_spi_reg_read(dev, AD4170_REG_PRODUCT_ID_H, &reg);
		if (ret)
			return ret;
		if (reg != prod_id_h_expected)
			return AD4170_ERR_FAULT;
	}

	/* 检查上电复位标志，确认软复位生效 */
	ret = ad4170_get_status(dev, &status);
	if (ret)
		return ret;
	if (!(status & AD4170_DATA_STATUS_POR_FLAG_S_MSK))
		return AD4170_ERR_FAULT;

	/* 清除 POR 标志 */
	ret = ad4170_spi_reg_write(dev, AD4170_REG_DATA_STATUS,
				   AD4170_DATA_STATUS_POR_FLAG_S_MSK);
	if (ret)
		return ret;

	/* SPI 通信自检 */
	ret = _scratchpad_test(dev, 0xa5);
	if (ret)
		return ret;
	ret = _scratchpad_test(dev, 0x5a);
	if (ret)
		return ret;

	/* 逐项下发配置 */
	ret = ad4170_set_pin_muxing(dev, init_param->config.pin_muxing);
	if (ret)
		return ret;

	ret = ad4170_set_dclk_div(dev, init_param->config.clock_ctrl.dclk_divide);
	if (ret)
		return ret;

	ret = ad4170_set_mclk_div(dev, init_param->config.clock_ctrl.clockdiv);
	if (ret)
		return ret;

	ret = ad4170_set_clocksel(dev, init_param->config.clock_ctrl.clocksel);
	if (ret)
		return ret;

	ret = ad4170_set_standby_ctrl(dev, init_param->config.standby_ctrl);
	if (ret)
		return ret;

	ret = ad4170_set_powerdown_sw(dev, init_param->config.powerdown_sw);
	if (ret)
		return ret;

	ret = ad4170_set_error_en(dev, init_param->config.error_en);
	if (ret)
		return ret;

	ret = ad4170_set_adc_ctrl(dev, init_param->config.adc_ctrl);
	if (ret)
		return ret;

	for (ch = 0; ch < AD4170_NUM_SETUPS; ch++) {
		ret = ad4170_set_setup(dev, (uint8_t)ch, init_param->config.setups[ch]);
		if (ret)
			return ret;
	}

	for (ch = 0; ch < AD4170_NUM_CHANNELS; ch++) {
		if (!(init_param->config.channel_en & AD4170_CHANNEL(ch)))
			continue;

		ret = ad4170_set_channel_setup(dev, (uint8_t)ch,
					       init_param->config.setup[ch]);
		if (ret)
			return ret;

		ret = ad4170_set_channel_map(dev, (uint8_t)ch,
					     init_param->config.map[ch]);
		if (ret)
			return ret;
	}

	ret = ad4170_set_channel_en(dev, init_param->config.channel_en);
	if (ret)
		return ret;

	ret = ad4170_set_ref_control(dev, init_param->config.ref_control.ref_en);
	if (ret)
		return ret;

	ret = ad4170_set_v_bias(dev, init_param->config.v_bias);
	if (ret)
		return ret;

	ret = ad4170_set_i_pullup(dev, init_param->config.i_pullup);
	if (ret)
		return ret;

	for (ch = 0; ch < AD4170_NUM_CURRENT_SOURCE; ch++) {
		ret = ad4170_set_current_source(dev, (uint8_t)ch,
						init_param->config.current_source[ch]);
		if (ret)
			return ret;
	}

	ret = ad4170_set_fir_control(dev, init_param->config.fir_control);
	if (ret)
		return ret;

	ret = ad4170_set_dac_config(dev, init_param->config.dac);
	if (ret)
		return ret;

	dev->initialized = true;

	return AD4170_OK;
}

int ad4170_init_default(struct ad4170_dev *dev, const struct ad4170_port *port)
{
	struct ad4170_init_param ip;
	int ret;

	if (!dev || !port)
		return AD4170_ERR_INVAL;

	ad4170_get_default_init_param(&ip);
	ip.port = *port;

	ret = ad4170_init(dev, &ip);

	return ret;
}

int ad4170_remove(struct ad4170_dev *dev)
{
	if (!dev)
		return AD4170_ERR_INVAL;

	if (dev->initialized) {
		struct ad4170_adc_ctrl standby;

		/* 退出连续模式并进入待机，降低功耗 */
		if (dev->config.adc_ctrl.cont_read == AD4170_CONT_READ_ON)
			ad4170_continuous_read_exit(dev);

		standby = dev->config.adc_ctrl;
		standby.cont_read = AD4170_CONT_READ_OFF;
		standby.mode = AD4170_MODE_STANDBY;
		ad4170_set_adc_ctrl(dev, standby);
	}

	dev->initialized = false;

	return AD4170_OK;
}

/* ========================================================================== */
/* 数据处理                                                                    */
/* ========================================================================== */

int32_t ad4170_sign_extend24(uint32_t code, bool bipolar)
{
	code &= 0xFFFFFFUL;

	if (!bipolar)
		return (int32_t)code;   /* 单极性：0 ~ 2^24-1 */

	/*
	 * 双极性输出为二进制补码（twos complement，见数据手册 Table 31）：
	 *   0x800000 = 负满量程
	 *   0x000000 = 零点（0 V 差分）
	 *   0x7FFFFF = 正满量程
	 * 因此 bit23 是符号位，结果范围为 -2^23 ~ +(2^23 - 1)。
	 */
	if (code & 0x800000UL)
		return (int32_t)code - (int32_t)(1UL << 24);

	return (int32_t)code;
}

uint16_t ad4170_gain_x2(enum ad4170_pga_gain gain)
{
	switch (gain) {
	case AD4170_PGA_GAIN_0P5:
		return 1;    /* 0.5 x 2 */
	case AD4170_PGA_GAIN_1:
	case AD4170_PGA_GAIN_1_PRECHARGE:
		return 2;    /* 1   x 2 */
	case AD4170_PGA_GAIN_2:
		return 4;
	case AD4170_PGA_GAIN_4:
		return 8;
	case AD4170_PGA_GAIN_8:
		return 16;
	case AD4170_PGA_GAIN_16:
		return 32;
	case AD4170_PGA_GAIN_32:
		return 64;
	case AD4170_PGA_GAIN_64:
		return 128;
	case AD4170_PGA_GAIN_128:
		return 256;
	default:
		return 2;
	}
}

uint32_t ad4170_get_vref_uv(enum ad4170_ref_select ref)
{
	switch (ref) {
	case AD4170_REFIN_REFIN1:
		return AD4170_VREF_REFIN1_UV;
	case AD4170_REFIN_REFIN2:
		return AD4170_VREF_REFIN2_UV;
	case AD4170_REFIN_REFOUT:
		return AD4170_VREF_REFOUT_UV;
	case AD4170_REFIN_AVDD:
	default:
		return AD4170_VREF_AVDD_UV;
	}
}

int ad4170_code_to_uv(struct ad4170_dev *dev, uint8_t ch, uint32_t code,
		      int32_t *uv)
{
	uint8_t setup_n;
	bool bipolar;
	uint16_t gain2;
	uint32_t vref_uv;
	int64_t num, den;

	if (!dev || !uv || ch >= AD4170_NUM_CHANNELS)
		return AD4170_ERR_INVAL;

	setup_n = dev->config.setup[ch].setup_n;
	if (setup_n >= AD4170_NUM_SETUPS)
		return AD4170_ERR_INVAL;

	bipolar = dev->config.setups[setup_n].afe.bipolar;
	gain2 = ad4170_gain_x2(dev->config.setups[setup_n].afe.pga_gain);
	vref_uv = ad4170_get_vref_uv(dev->config.setups[setup_n].afe.ref_select);

	code &= 0xFFFFFFUL;

	if (bipolar) {
		/* uv = code_signed * Vref / (2^23 * gain)
		 *    = code_signed * vref_uv * 2 / (2^23 * gain_x2)
		 * code_signed 为二进制补码符号扩展结果（0x000000 = 0 V） */
		num = (int64_t)ad4170_sign_extend24(code, true) *
		      (int64_t)vref_uv * 2;
		den = (int64_t)(1UL << 23) * gain2;
	} else {
		/* uv = code * Vref / (2^24 * gain) */
		num = (int64_t)code * (int64_t)vref_uv * 2;
		den = (int64_t)(1UL << 24) * gain2;
	}

	if (den == 0)
		return AD4170_ERR_INVAL;

	*uv = (int32_t)(num / den);

	return AD4170_OK;
}

int ad4170_code_to_voltage(struct ad4170_dev *dev, uint8_t ch, uint32_t code,
			   float *volt)
{
	int32_t uv;
	int ret;

	if (!volt)
		return AD4170_ERR_INVAL;

	ret = ad4170_code_to_uv(dev, ch, code, &uv);
	if (ret)
		return ret;

	*volt = (float)uv / 1000000.0f;

	return AD4170_OK;
}

/* ========================================================================== */
/* 调试：寄存器映射打印（需定义 AD4170_ENABLE_REGMAP 并提供 printf）           */
/* ========================================================================== */

int ad4170_regmap(struct ad4170_dev *dev)
{
#ifdef AD4170_ENABLE_REGMAP
	uint32_t reg;
	int ret;
	uint32_t ri;
	static const uint32_t regs[] = {
		AD4170_REG_INTERFACE_CONFIG_A,
		AD4170_REG_INTERFACE_CONFIG_B,
		AD4170_REG_DEVICE_CONFIG,
		AD4170_REG_CHIP_TYPE,
		AD4170_REG_PRODUCT_ID_L,
		AD4170_REG_PRODUCT_ID_H,
		AD4170_REG_CHIP_GRADE,
		AD4170_REG_SCRATCH_PAD,
		AD4170_REG_SPI_REVISION,
		AD4170_REG_VENDOR_L,
		AD4170_REG_VENDOR_H,
		AD4170_REG_INTERFACE_CONFIG_C,
		AD4170_REG_INTERFACE_STATUS_A,
		AD4170_REG_DATA_STATUS,
		AD4170_REG_PIN_MUXING,
		AD4170_REG_CLOCK_CTRL,
		AD4170_REG_STANDBY_CTRL,
		AD4170_REG_POWER_DOWN_SW,
		AD4170_REG_ADC_CTRL,
		AD4170_REG_ERROR_EN,
		AD4170_REG_ERROR,
		AD4170_REG_CHANNEL_EN,
		AD4170_REG_ADC_CHANNEL_SETUP(0),
		AD4170_REG_ADC_CHANNEL_MAP(0),
		AD4170_REG_ADC_CHANNEL_SETUP(1),
		AD4170_REG_ADC_CHANNEL_MAP(1),
		AD4170_REG_ADC_CHANNEL_SETUP(2),
		AD4170_REG_ADC_CHANNEL_MAP(2),
		AD4170_REG_ADC_CHANNEL_SETUP(3),
		AD4170_REG_ADC_CHANNEL_MAP(3),
		AD4170_REG_ADC_SETUPS_AFE(0),
		AD4170_REG_ADC_SETUPS_FILTER(0),
		AD4170_REG_ADC_SETUPS_FILTER_FS(0),
		AD4170_REG_ADC_SETUPS_OFFSET(0),
		AD4170_REG_ADC_SETUPS_GAIN(0),
		AD4170_REG_REF_CONTROL,
		AD4170_REG_V_BIAS,
		AD4170_REG_I_PULLUP,
		AD4170_REG_CURRENT_SOURCE(0),
		AD4170_REG_FIR_CONTROL,
	};

	printf("[register]: [value]\n");
	for (ri = 0; ri < AD4170_ARRAY_SIZE(regs); ri++) {
		ret = ad4170_spi_reg_read(dev, regs[ri], &reg);
		if (ret) {
			printf("error %d while reading reg 0x%lx\n",
			       ret, (unsigned long)AD4170_ADDR(regs[ri]));
			return ret;
		}
		printf("0x%.4lx: 0x%lx\n",
		       (unsigned long)AD4170_ADDR(regs[ri]), (unsigned long)reg);
	}

	return AD4170_OK;
#else
	(void)dev;
	return AD4170_ERR_NOSUP;
#endif
}
