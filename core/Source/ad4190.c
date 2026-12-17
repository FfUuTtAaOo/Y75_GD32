/******************************************************************************
 * @file   ad4190.c
 * @brief  AD4190-8 板级支持层实现
 *
 *         分三部分：
 *           1. 移植层：AD4170 通用驱动所需的 SPI / RDY / 延时回调
 *           2. 初始化：按本板卡硬件连接配置 AD4190
 *           3. 采集：保持与原 LHA7668 驱动一致的对外接口
 ******************************************************************************/

#include "ad4190.h"

#include <stdio.h>
#include <string.h>

#include "spi.h"
#include "systick.h"
#include "usart.h"

/* ========================================================================== */
/* 内部常量与全局对象                                                          */
/* ========================================================================== */

/** 单次 SPI 传输的最大字节数（驱动内部最长的是 SPI 接口复位序列，27 字节） */
#define AD4190_SPI_XFER_MAX         32U

/** RDY 引脚：PB0（仅 AD4190_USE_RDY_PIN=1 时使用） */
#define AD4190_RDY_PORT             GPIOB
#define AD4190_RDY_PIN              GPIO_PIN_0

/** AD4190 FS 字下限（对应 62.5 kSPS 上限） */
#define AD4190_FS_MIN               4U

/** 器件描述符约 800 字节，必须定义为静态/全局，不能放在栈上 */
static struct ad4170_dev g_ad4190_dev;

/** 移植层接口（内容在 ad4190_init 中填充） */
static struct ad4170_port g_ad4190_port;

/** 初始化成功标志；所有采集接口都会先检查它，避免未初始化时访问硬件 */
static bool g_ad4190_ready = false;

/** 失败信息格式化缓冲（放静态区，避免推高 ad4190_init 的栈占用） */
static char g_ad4190_fail_msg[80];

/* ========================================================================== */
/* 一、移植层：给 AD4170 通用驱动用的底层回调                                   */
/* ========================================================================== */

/* 调试输出走当前串口（GD32 上为 USART0 + RS485 自动收发方向切换） */
static void ad4190_debug(const char *msg)
{
    if(NULL != msg) {
        usart_send_bytes((const uint8_t *)msg, (uint16_t)strlen(msg));
    }
}

static void ad4190_cs_low(void)
{
    gpio_bit_reset(ADC_SPI_CS_PORT, ADC_SPI_CS_PIN);
}

static void ad4190_cs_high(void)
{
    gpio_bit_set(ADC_SPI_CS_PORT, ADC_SPI_CS_PIN);
}

/**
 * @brief SPI 全双工传输，CS 在整个传输期间保持有效（低电平）
 * @note  驱动调用时 tx 与 rx 是同一个缓冲区，因此这里先把待发送数据拷贝到
 *        独立的发送缓冲，避免收发共用缓冲时互相覆盖。
 */
static int ad4190_spi_xfer(void *user, const uint8_t *tx, uint8_t *rx, uint16_t len)
{
    uint8_t txbuf[AD4190_SPI_XFER_MAX];
    uint8_t rxbuf[AD4190_SPI_XFER_MAX];
    uint8_t *prx;
    int ret;

    (void)user;

    if (len == 0U) {
        return AD4170_OK;
    }
    if ((tx == NULL) || (len > AD4190_SPI_XFER_MAX)) {
        return AD4170_ERR_INVAL;
    }

    memcpy(txbuf, tx, len);
    prx = (rx != NULL) ? rx : rxbuf;

    ad4190_cs_low();
    if(0 != adc_spi_transfer(txbuf, prx, len)) {
        ret = AD4170_ERR_COMM;
    } else {
        ret = AD4170_OK;
    }
    ad4190_cs_high();

    return ret;
}

/**
 * @brief 扫描 4 种 SPI 模式（CPOL/CPHA），定位芯片实际应答的时序
 * @note  仅用于排障：若极性与相位和器件要求不符，读回的数据会"稳定但错位"
 *        （ID 读成 0x00、状态寄存器却非零），单看寄存器值很难区分是断线还是时序错。
 *        正确模式下 PRODUCT_ID_L 应为 0x49，SCRATCH_PAD 应原样回读 0xA5。
 */
static void ad4190_spi_mode_scan(void)
{
    static const uint32_t modes[4] = {
        SPI_CK_PL_LOW_PH_1EDGE,   /* CPOL=0 CPHA=0 */
        SPI_CK_PL_LOW_PH_2EDGE,   /* CPOL=0 CPHA=1 */
        SPI_CK_PL_HIGH_PH_1EDGE,  /* CPOL=1 CPHA=0 */
        SPI_CK_PL_HIGH_PH_2EDGE   /* CPOL=1 CPHA=1 */
    };
    uint32_t p, q;

    for (p = 0U; p < 2U; p++) {
        for (q = 0U; q < 2U; q++) {
            uint32_t id_l = 0U, scr = 0U;
            uint16_t st = 0U;

            adc_spi_set_mode(modes[p * 2U + q]);

            (void)ad4170_reset_spi_interface(&g_ad4190_dev);
            (void)ad4170_spi_reg_read(&g_ad4190_dev,
                                      AD4170_REG_PRODUCT_ID_L, &id_l);
            (void)ad4170_spi_reg_write(&g_ad4190_dev,
                                       AD4170_REG_SCRATCH_PAD, 0xA5U);
            (void)ad4170_spi_reg_read(&g_ad4190_dev,
                                      AD4170_REG_SCRATCH_PAD, &scr);
            (void)ad4170_get_status(&g_ad4190_dev, &st);

            snprintf(g_ad4190_fail_msg, sizeof(g_ad4190_fail_msg),
                     "SCAN CPOL=%u CPHA=%u IDL=0x%02X SCR=0x%02X "
                     "ST=0x%04X\r\n",
                     (unsigned int)p, (unsigned int)q,
                     (unsigned int)id_l, (unsigned int)scr,
                     (unsigned int)st);
            ad4190_debug(g_ad4190_fail_msg);
        }
    }

    /* 恢复 SPI 初始化时的默认模式 Mode 0 */
    adc_spi_set_mode(SPI_CK_PL_LOW_PH_1EDGE);

    /* MISO 浮空判定：把 PA6 改成上拉输入再读一次 ID。
     * 读出 0xFF ⇒ 从机根本没驱动 MISO（断线 / 未被选中 / 没上电）；
     * 读出 0x00 或原值 ⇒ MISO 有驱动，问题在时序或寄存器地址。 */
    {
        uint32_t id_pu = 0U;

        gpio_mode_set(GPIOA, GPIO_MODE_INPUT, GPIO_PUPD_PULLUP, GPIO_PIN_6);

        (void)ad4170_spi_reg_read(&g_ad4190_dev,
                                  AD4170_REG_PRODUCT_ID_L, &id_pu);

        snprintf(g_ad4190_fail_msg, sizeof(g_ad4190_fail_msg),
                 "MISO PULLUP IDL=0x%02X\r\n", (unsigned int)id_pu);
        ad4190_debug(g_ad4190_fail_msg);

        /* 恢复 PA6 复用功能（SPI0_MISO） */
        gpio_mode_set(GPIOA, GPIO_MODE_AF, GPIO_PUPD_NONE, GPIO_PIN_6);
        gpio_output_options_set(GPIOA, GPIO_OTYPE_PP, GPIO_OSPEED_LEVEL2, GPIO_PIN_6);
    }
}

#if AD4190_USE_RDY_PIN
/** 读 RDY 引脚：0 = 数据就绪，1 = 转换进行中 */
static int ad4190_rdy_read(void *user, uint8_t *level)
{
    (void)user;

    if (level == NULL) {
        return AD4170_ERR_INVAL;
    }

    *level = (gpio_input_bit_get(AD4190_RDY_PORT, AD4190_RDY_PIN) == RESET) ? 0U : 1U;

    return AD4170_OK;
}
#endif

/** 微秒级忙等延时（无定时器依赖，仅用于上电/复位等待这类短延时） */
static void ad4190_delay_us(uint32_t us)
{
    uint32_t n;

    if (us == 0U) {
        return;
    }

    /* 粗略标定：一次循环约 4 个时钟周期（NOP + 递减 + 比较 + 跳转） */
    n = (SystemCoreClock / 1000000UL) * us / 4UL;
    while (n--) {
        __NOP();
    }
}

static void ad4190_delay_ms(uint32_t ms)
{
    delay_1ms(ms);
}

/* ========================================================================== */
/* 二、初始化                                                                  */
/* ========================================================================== */

/**
 * @brief 按本板卡硬件连接填充一份 AD4190 配置
 * @param cfg 待填充的配置结构体
 * @param fs  滤波器 FS 字（决定输出速率）
 */
static void ad4190_build_config(struct ad4170_config *cfg, uint16_t fs)
{
    uint8_t i;

    if (fs < AD4190_FS_MIN) {
        fs = (uint16_t)AD4190_FS_MIN;
    }

    /* ---- 引脚复用：DIG_AUX1 输出 RDY，CS 边沿复位 SPI 接口（驱动默认值） ---- */

    /* ---- 时钟：内部振荡器，不分频（驱动默认值） ---- */

    /* ---- ADC 控制：连续转换 + 普通寄存器访问（非连续读） ----
     * multi_data_reg_sel 必须为 true：所有使能通道共用 DATA_24B_STATUS 寄存器，
     * 每完成一个通道 RDY 就有效一次，状态字节里的 CH_ACTIVE 标明归属通道。
     * 若为 false（芯片默认），各通道结果写入独立的 DATA_PER_CHANNELn 寄存器，
     * DATA_24B_STATUS 不更新，读取会一直失败。 */
    cfg->adc_ctrl.parallel_filt_en    = false;
    cfg->adc_ctrl.multi_data_reg_sel  = true;
    cfg->adc_ctrl.cont_read_status_en = false;
    cfg->adc_ctrl.cont_read           = AD4170_CONT_READ_OFF;
    cfg->adc_ctrl.mode                = AD4170_MODE_CONT;

    /* ---- 8 个 Setup 全部配成同一份参数，保证任意 setup_n 都可用 ---- */
    for (i = 0; i < AD4170_NUM_SETUPS; i++) {
        cfg->setups[i].misc.chop_iexc  = AD4170_CHOP_IEXC_OFF;
        cfg->setups[i].misc.chop_adc   = AD4170_CHOP_OFF;
        cfg->setups[i].misc.burnout    = AD4170_BURNOUT_OFF;

        cfg->setups[i].afe.ref_buf_m   = AD4190_REF_BUF;
        cfg->setups[i].afe.ref_buf_p   = AD4190_REF_BUF;
        cfg->setups[i].afe.ref_select  = AD4190_REF_SELECT;
        cfg->setups[i].afe.bipolar     = AD4190_BIPOLAR;
        cfg->setups[i].afe.pga_gain    = AD4190_PGA_GAIN;

        cfg->setups[i].filter.post_filter_sel = AD4170_POST_FILTER_NONE;
        cfg->setups[i].filter.filter_type     = AD4190_FILTER_TYPE;
        cfg->setups[i].filter_fs              = fs;

        cfg->setups[i].offset = 0x000000U;
        cfg->setups[i].gain   = 0x555555U;
    }

    /* ---- 通道映射：6 路差分，全部使用 Setup 0 ---- */
    cfg->channel_en = 0U;
    for (i = 0; i < AD4170_NUM_CHANNELS; i++) {
        if (i < AD4190_NUM_CHANNELS) {
            cfg->setup[i].repeat_n = 0U;
            cfg->setup[i].delay_n  = AD4170_DLY_0;
            cfg->setup[i].setup_n  = 0U;

            cfg->map[i].ainp = (enum ad4170_ain)(AD4170_AIN0 + 2U * i + 4U);
            cfg->map[i].ainm = (enum ad4170_ain)(AD4170_AIN0 + 2U * i + 1U + 4U);

            cfg->channel_en |= (uint16_t)AD4170_CHANNEL(i);
        }
    }

    /* ---- 使用外部 REFIN1，因此关闭内部 2.5V 参考 ---- */
    cfg->ref_control.ref_en = false;

    cfg->v_bias   = 0U;
    cfg->i_pullup = 0U;
    cfg->error_en = 0U;
}

int ad4190_init(uint16_t fs)
{
    struct ad4170_init_param ip;
    int ret;
    int attempt;
    uint8_t fail_code = 0U;

    g_ad4190_ready = false;

    /* CS 空闲电平必须是高。spi.c 初始化时已置高，这里再确保一次，
       否则第一次传输没有 CS 下降沿，AD4190 无法识别帧起始。 */
    ad4190_cs_high();

    /* ---- 组装移植层接口 ---- */
    memset(&g_ad4190_port, 0, sizeof(g_ad4190_port));
    g_ad4190_port.spi_xfer   = ad4190_spi_xfer;
    g_ad4190_port.delay_us   = ad4190_delay_us;
    g_ad4190_port.delay_ms   = ad4190_delay_ms;
#if AD4190_USE_RDY_PIN
    g_ad4190_port.rdy_read   = ad4190_rdy_read;
#else
    g_ad4190_port.rdy_read   = NULL;   /* NULL = 驱动自动改为轮询 DATA_STATUS */
#endif
    g_ad4190_port.sync_write = NULL;
    g_ad4190_port.aux2_write = NULL;
    g_ad4190_port.user       = NULL;

    /* ---- 初始化，失败重试 ---- */
    for (attempt = 0; attempt < AD4190_INIT_RETRY; attempt++) {
        ad4170_get_default_init_param(&ip);

        ip.port             = g_ad4190_port;
        ip.id               = ID_AD4190_8;              /* AD4190-8: PRODUCT_ID_L = 0x49 */
        ip.rdy_conv_timeout = AD4190_RDY_TIMEOUT;
        ip.skip_id_check    = false;

        ad4190_build_config(&ip.config, fs);

        ret = ad4170_init(&g_ad4190_dev, &ip);
        if (ret == AD4170_OK) {
            g_ad4190_ready = true;
            ad4190_debug("AD4190 init OK\r\n");
            return 0;
        }

        /* 把负错误码取绝对值后上报，方便上位机定位失败原因
         *  14 = 器件 ID / 状态异常（读 PRODUCT_ID 不符，多为 SPI 不通）
         *  70 = SPI 同步丢失        110 = 等待 RDY 超时
         *  22 = 参数非法            13 = 当前模式下不允许该操作 */
        fail_code = (uint8_t)(-ret);
        snprintf(g_ad4190_fail_msg, sizeof(g_ad4190_fail_msg),
                 "AD4190 init failed, code=%u\r\n", (unsigned int)fail_code);
        ad4190_debug(g_ad4190_fail_msg);
        usart_send_byte(fail_code);

        /* 诊断：读出全部 ID 类寄存器，并做 SCRATCH_PAD 写入/回读环回。
         * SCRATCH_PAD 能原样回读 ⇒ SPI 双向通信完全正常，问题在寄存器地址/型号；
         * 回读为 00 或 FF    ⇒ SPI 没真正连通（接线、CS、速率、供电）。 */
        if (g_ad4190_dev.port.spi_xfer != NULL) {
            uint32_t chip = 0U, id_l = 0U, id_h = 0U, grade = 0U;
            uint32_t vend_l = 0U, vend_h = 0U, rev = 0U;
            uint32_t s1 = 0U, s2 = 0U;
            uint16_t st = 0U;

            (void)ad4170_reset_spi_interface(&g_ad4190_dev);

            (void)ad4170_spi_reg_read(&g_ad4190_dev,
                                      AD4170_REG_CHIP_TYPE, &chip);
            (void)ad4170_spi_reg_read(&g_ad4190_dev,
                                      AD4170_REG_PRODUCT_ID_L, &id_l);
            (void)ad4170_spi_reg_read(&g_ad4190_dev,
                                      AD4170_REG_PRODUCT_ID_H, &id_h);
            (void)ad4170_spi_reg_read(&g_ad4190_dev,
                                      AD4170_REG_CHIP_GRADE, &grade);
            (void)ad4170_spi_reg_read(&g_ad4190_dev,
                                      AD4170_REG_VENDOR_L, &vend_l);
            (void)ad4170_spi_reg_read(&g_ad4190_dev,
                                      AD4170_REG_VENDOR_H, &vend_h);
            (void)ad4170_spi_reg_read(&g_ad4190_dev,
                                      AD4170_REG_SPI_REVISION, &rev);

            snprintf(g_ad4190_fail_msg, sizeof(g_ad4190_fail_msg),
                     "TYPE=0x%02X IDL=0x%02X IDH=0x%02X GR=0x%02X "
                     "VEND=0x%02X%02X REV=0x%02X\r\n",
                     (unsigned int)chip, (unsigned int)id_l,
                     (unsigned int)id_h, (unsigned int)grade,
                     (unsigned int)vend_h, (unsigned int)vend_l,
                     (unsigned int)rev);
            ad4190_debug(g_ad4190_fail_msg);

            (void)ad4170_spi_reg_write(&g_ad4190_dev,
                                       AD4170_REG_SCRATCH_PAD, 0xA5U);
            (void)ad4170_spi_reg_read(&g_ad4190_dev,
                                      AD4170_REG_SCRATCH_PAD, &s1);
            (void)ad4170_spi_reg_write(&g_ad4190_dev,
                                       AD4170_REG_SCRATCH_PAD, 0x5AU);
            (void)ad4170_spi_reg_read(&g_ad4190_dev,
                                      AD4170_REG_SCRATCH_PAD, &s2);

            (void)ad4170_get_status(&g_ad4190_dev, &st);

            snprintf(g_ad4190_fail_msg, sizeof(g_ad4190_fail_msg),
                     "SCRATCH w=A5 r=0x%02X  w=5A r=0x%02X  "
                     "STATUS=0x%04X\r\n",
                     (unsigned int)s1, (unsigned int)s2,
                     (unsigned int)st);
            ad4190_debug(g_ad4190_fail_msg);
        }

        /* 首次失败时扫描 4 种 SPI 模式，确认器件实际要求的时钟极性/相位 */
        if (attempt == 0U) {
            ad4190_spi_mode_scan();
        }

        ad4190_delay_ms(50U);
    }

    return -1;
}

int ad4190_deinit(void)
{
    int ret;

    if (!g_ad4190_ready) {
        return 0;
    }

    ret = ad4170_remove(&g_ad4190_dev);
    g_ad4190_ready = false;

    return ret;
}

bool ad4190_ready(void)
{
    return g_ad4190_ready;
}

struct ad4170_dev *ad4190_get_dev(void)
{
    return &g_ad4190_dev;
}

int ad4190_get_error(uint16_t *err)
{
    if (err == NULL) {
        return AD4170_ERR_INVAL;
    }

    return ad4170_get_error(&g_ad4190_dev, err);
}

void ad4190_diag(void)
{
    static char msg[200];
    uint32_t d24s = 0U, ctrl = 0U, chen = 0U, mux = 0U;
    uint32_t chset = 0U, map = 0U, afe0 = 0U, fs0 = 0U;
    uint16_t stat = 0U, err = 0U;
    uint8_t i;

    if (!g_ad4190_ready) {
        return;
    }

    (void)ad4170_get_status(&g_ad4190_dev, &stat);
    (void)ad4170_spi_reg_read(&g_ad4190_dev, AD4170_REG_DATA_24b_STATUS, &d24s);
    if (ad4170_get_error(&g_ad4190_dev, &err) != AD4170_OK) {
        err = 0xFFFFU;
    }
    (void)ad4170_spi_reg_read(&g_ad4190_dev, AD4170_REG_ADC_CTRL, &ctrl);
    (void)ad4170_spi_reg_read(&g_ad4190_dev, AD4170_REG_CHANNEL_EN, &chen);
    (void)ad4170_spi_reg_read(&g_ad4190_dev, AD4170_REG_PIN_MUXING, &mux);
    (void)ad4170_spi_reg_read(&g_ad4190_dev,
                              AD4170_REG_ADC_SETUPS_AFE(0), &afe0);
    (void)ad4170_spi_reg_read(&g_ad4190_dev,
                              AD4170_REG_ADC_SETUPS_FILTER_FS(0), &fs0);

    /* ERR 位定义（数据手册 Table 93，均 R/W1C）：bit15 DEVICE_ERROR、
       bit13/12 DLDO/ALDO、bit9/8 IOUT1/0 电流顺从、bit7 REF_DIFF_MIN、
       bit6 REF_OV_UV、bit5 AINM_OV_UV、bit4 AINP_OV_UV、
       bit3 ADC_CONV_ERR(输入超量程/溢出)、bit2 SPI_ERR、bit1 MM_CRC_ERR */
    snprintf(msg, sizeof(msg),
             "DIAG STAT=0x%04X D24S=0x%08X ERR=0x%04X CTRL=0x%04X "
             "CHEN=0x%04X MUX=0x%04X AFE0=0x%04X FS0=0x%04X\r\n",
             (unsigned int)stat, (unsigned int)d24s, (unsigned int)err,
             (unsigned int)ctrl, (unsigned int)chen, (unsigned int)mux,
             (unsigned int)afe0, (unsigned int)fs0);
    ad4190_debug(msg);

    /* 逐通道回读 CHANNEL_SETUPn / CHANNEL_MAPn：
       MAPn 期望 = (AINP << 8) | AINM，本板 CH4(TY) 应为 0x0C0D(AIN12/13)。
       复位值是 0x0001，若某通道回读仍是 0x0001，说明那次写没落进芯片，
       该通道实际采的是悬空的 AIN0/AIN1 —— 表现就是这一路读数恒定不动。 */
    for (i = 0U; i < (uint8_t)AD4190_NUM_CHANNELS; i++) {
        (void)ad4170_spi_reg_read(&g_ad4190_dev,
                                  AD4170_REG_ADC_CHANNEL_SETUP(i), &chset);
        (void)ad4170_spi_reg_read(&g_ad4190_dev,
                                  AD4170_REG_ADC_CHANNEL_MAP(i), &map);
        snprintf(msg, sizeof(msg),
                 "CH%u SET=0x%04X MAP=0x%04X P=AIN%02u M=AIN%02u SU=%u\r\n",
                 (unsigned int)i, (unsigned int)chset, (unsigned int)map,
                 (unsigned int)((map >> 8) & 0x1FU),
                 (unsigned int)(map & 0x1FU),
                 (unsigned int)(chset & 0x07U));
        ad4190_debug(msg);
    }
}

/* ========================================================================== */
/* 三、采集                                                                    */
/* ========================================================================== */

/**
 * 读取"数据 + 状态"两个字段，并用状态字节里的 CH_ACTIVE 判定样本归属通道，
 * 而不是按读取顺序假设——这样即使进入时刻不在 CH0，也不会出现通道错位。
 */
int ad4190_read6(uint32_t *raw)
{
    uint32_t buf[AD4190_NUM_CHANNELS];
    uint32_t data;
    uint8_t  status;
    uint8_t  ch;
    uint8_t  got = 0U;
    uint8_t  round;
    int      ret;

    if (!g_ad4190_ready || (raw == NULL)) {
        return -1;
    }

    /* 正常 6 轮集齐；多给一倍余量，容忍进入时刻不在 CH0 的情况 */
    for (round = 0U; round < (AD4190_NUM_CHANNELS * 2U); round++) {
        if (!ad4170_wait_data_ready(&g_ad4190_dev)) {
            return -1;                          /* 转换超时 / SPI 异常 */
        }

        ret = ad4170_get_data24s(&g_ad4190_dev, &data, &status);
        if (ret != AD4170_OK) {
            return -1;
        }

        ch = (uint8_t)(status & AD4170_DATA_STATUS_CH_ACTIVE_MSK);
        if ((ch < AD4190_NUM_CHANNELS) && ((got & (uint8_t)(1U << ch)) == 0U)) {
            buf[ch] = data;                     /* 按通道归位 */
            got    |= (uint8_t)(1U << ch);

            if (got == (uint8_t)((1U << AD4190_NUM_CHANNELS) - 1U)) {
                memcpy(raw, buf, sizeof(buf));  /* 整组齐了才更新输出 */
                return 0;
            }
        }
        /* 重复或多余的样本直接丢弃，继续读下一包 */
    }

    return -1;
}

float adcData(void)
{
    uint32_t data   = 0U;
    uint8_t  status = 0U;
    float    volt   = 0.0f;
    int      ret;

    if (!g_ad4190_ready) {
        return 0.0f;
    }

    if (!ad4170_wait_data_ready(&g_ad4190_dev)) {
        return 0.0f;
    }

    ret = ad4170_get_data24s(&g_ad4190_dev, &data, &status);
    if (ret != AD4170_OK) {
        return 0.0f;
    }

    /* 换算交给通用驱动：AD4190 双极性码值是二进制补码（0 V 差分 = 0x000000），
     *   V = code_signed / 2^23 * Vref / PGA增益
     * 结果是 ADC 输入端真实电压（本配置满量程 ±19.5 mV），与 main.c 里
     * 折算过 PGA×128 的 ±2500 mV 传感器口径相差 128 倍。
     * 增益、参考源、极性取自状态字节 CH_ACTIVE 所指通道的 setup。 */
    ret = ad4170_code_to_voltage(
              &g_ad4190_dev,
              (uint8_t)(status & AD4170_DATA_STATUS_CH_ACTIVE_MSK),
              data, &volt);
    if (ret != AD4170_OK) {
        return 0.0f;
    }

    return volt * 1000.0f;      /* V -> mV */
}
