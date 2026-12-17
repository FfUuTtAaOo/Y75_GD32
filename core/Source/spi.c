#include "spi.h"
#include "gd32f503v_eval.h"

/* 单字节等待标志的超时循环次数（252MHz 下远大于一个字节的 8 个 SCLK 周期） */
#define ADC_SPI_WAIT_TIMEOUT    100000U

/* 当前时钟模式，超时复位 SPI0 后按该模式恢复 */
static uint32_t g_adc_spi_mode = SPI_CK_PL_LOW_PH_1EDGE;

static void adc_spi_periph_config(void)
{
    spi_parameter_struct spi_init_struct;

    /* SPI0: master, full duplex, 8-bit, Mode 0, MSB first
       SCLK = CK_APB2(252MHz) / 32 = 7.875MHz */
    spi_struct_para_init(&spi_init_struct);
    spi_init_struct.trans_mode           = SPI_TRANSMODE_FULLDUPLEX;
    spi_init_struct.device_mode          = SPI_MASTER;
    spi_init_struct.frame_size           = SPI_FRAMESIZE_8BIT;
    spi_init_struct.clock_polarity_phase = g_adc_spi_mode;
    spi_init_struct.nss                  = SPI_NSS_SOFT;
    spi_init_struct.prescale             = SPI_PSC_32;
    spi_init_struct.endian               = SPI_ENDIAN_MSB;
    spi_init(SPI0, &spi_init_struct);

    spi_enable(SPI0);
}

void adc_spi_init(void)
{
    /* enable GPIOA / SPI0 / AF clock */
    rcu_periph_clock_enable(RCU_GPIOA);
    rcu_periph_clock_enable(RCU_SPI0);
    rcu_periph_clock_enable(RCU_AF);

    /* configure SPI0 GPIO: SCK/PA5, MISO/PA6, MOSI/PA7 */
    gpio_af_set(GPIOA, GPIO_AF_0, GPIO_PIN_5 | GPIO_PIN_6 | GPIO_PIN_7);
    gpio_mode_set(GPIOA, GPIO_MODE_AF, GPIO_PUPD_NONE, GPIO_PIN_5 | GPIO_PIN_6 | GPIO_PIN_7);
    gpio_output_options_set(GPIOA, GPIO_OTYPE_PP, GPIO_OSPEED_LEVEL2, GPIO_PIN_5 | GPIO_PIN_6 | GPIO_PIN_7);

    /* configure PA4 as NSS (chip select) */
    gpio_mode_set(ADC_SPI_CS_PORT, GPIO_MODE_OUTPUT, GPIO_PUPD_NONE, ADC_SPI_CS_PIN);
    gpio_output_options_set(ADC_SPI_CS_PORT, GPIO_OTYPE_PP, GPIO_OSPEED_LEVEL3, ADC_SPI_CS_PIN);
    /* CS 空闲必须为高电平，AD4190 靠下降沿识别帧起始 */
    gpio_bit_set(ADC_SPI_CS_PORT, ADC_SPI_CS_PIN);

    g_adc_spi_mode = SPI_CK_PL_LOW_PH_1EDGE;
    adc_spi_periph_config();
}

void adc_spi_set_mode(uint32_t clock_polarity_phase)
{
    g_adc_spi_mode = clock_polarity_phase & (SPI_CTL0_CKPL | SPI_CTL0_CKPH);

    spi_disable(SPI0);
    SPI_CTL0(SPI0) &= ~(SPI_CTL0_CKPL | SPI_CTL0_CKPH);
    SPI_CTL0(SPI0) |= g_adc_spi_mode;
    /* 清掉可能残留的接收数据，避免首字节错位 */
    if(SET == spi_i2s_flag_get(SPI0, SPI_FLAG_RBNE)) {
        (void)spi_i2s_data_receive(SPI0);
    }
    spi_enable(SPI0);
}

int adc_spi_transfer(const uint8_t *tx, uint8_t *rx, uint16_t len)
{
    uint16_t i;
    uint32_t timeout;

    if((NULL == tx) || (0U == len)) {
        return -1;
    }

    /* 清掉可能残留的接收数据，避免首字节错位 */
    if(SET == spi_i2s_flag_get(SPI0, SPI_FLAG_RBNE)) {
        (void)spi_i2s_data_receive(SPI0);
    }

    for(i = 0U; i < len; i++) {
        timeout = ADC_SPI_WAIT_TIMEOUT;
        while(RESET == spi_i2s_flag_get(SPI0, SPI_FLAG_TBE)) {
            if(0U == --timeout) {
                goto fail;
            }
        }
        spi_i2s_data_transmit(SPI0, tx[i]);

        timeout = ADC_SPI_WAIT_TIMEOUT;
        while(RESET == spi_i2s_flag_get(SPI0, SPI_FLAG_RBNE)) {
            if(0U == --timeout) {
                goto fail;
            }
        }
        if(NULL != rx) {
            rx[i] = (uint8_t)spi_i2s_data_receive(SPI0);
        } else {
            (void)spi_i2s_data_receive(SPI0);
        }
    }

    return 0;

fail:
    /* 超时/错误：复位 SPI0 外设并恢复当前模式，避免后续传输永久卡死 */
    spi_i2s_deinit(SPI0);
    adc_spi_periph_config();
    return -1;
}
