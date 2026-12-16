#include "i2c.h"

/* I2C1 引脚定义：PB10 = SCL，PB11 = SDA */
#define I2C_SCL_PORT    GPIOB
#define I2C_SCL_PIN     GPIO_PIN_10
#define I2C_SDA_PORT    GPIOB
#define I2C_SDA_PIN     GPIO_PIN_11

/* AT24C04 挂在 I2C1 上：PB10 = SCL，PB11 = SDA（AF2，开漏 + 上拉） */
void i2c_init(void)
{
    rcu_periph_clock_enable(RCU_GPIOB);
    rcu_periph_clock_enable(RCU_I2C1);

    /* connect PB10 to I2C1_SCL, PB11 to I2C1_SDA */
    gpio_af_set(GPIOB, GPIO_AF_2, GPIO_PIN_10 | GPIO_PIN_11);
    gpio_mode_set(GPIOB, GPIO_MODE_AF, GPIO_PUPD_PULLUP, GPIO_PIN_10 | GPIO_PIN_11);
    gpio_output_options_set(GPIOB, GPIO_OTYPE_OD, GPIO_OSPEED_LEVEL3, GPIO_PIN_10 | GPIO_PIN_11);

    /* 100kHz @ CK_APB1 = 126MHz
       若需要 400kHz（AT24C04 支持）：i2c_timing_config(I2C1, 0, 0xC, 0);
                                    i2c_master_clock_config(I2C1, 0x4B, 0xBC); */
    i2c_timing_config(I2C1, 0x3, 0x6, 0x0);
    i2c_master_clock_config(I2C1, 0x6E, 0x9E);

    i2c_enable(I2C1);
}

/* 总线异常（忙/超时）时，用 GPIO 手动产生 STOP 时序释放总线，再恢复 AF 配置 */
void i2c_bus_reset(void)
{
    GPIO_BC(I2C_SCL_PORT) |= I2C_SCL_PIN;
    GPIO_BC(I2C_SDA_PORT) |= I2C_SDA_PIN;

    gpio_mode_set(I2C_SCL_PORT, GPIO_MODE_OUTPUT, GPIO_PUPD_NONE, I2C_SCL_PIN);
    gpio_output_options_set(I2C_SCL_PORT, GPIO_OTYPE_PP, GPIO_OSPEED_LEVEL3, I2C_SCL_PIN);
    gpio_mode_set(I2C_SDA_PORT, GPIO_MODE_OUTPUT, GPIO_PUPD_NONE, I2C_SDA_PIN);
    gpio_output_options_set(I2C_SDA_PORT, GPIO_OTYPE_PP, GPIO_OSPEED_LEVEL3, I2C_SDA_PIN);

    __NOP();
    __NOP();
    __NOP();
    __NOP();
    __NOP();
    /* SCL 为高时 SDA 拉高，产生 STOP 条件 */
    GPIO_BOP(I2C_SCL_PORT) |= I2C_SCL_PIN;
    __NOP();
    __NOP();
    __NOP();
    __NOP();
    __NOP();
    GPIO_BOP(I2C_SDA_PORT) |= I2C_SDA_PIN;

    gpio_mode_set(I2C_SCL_PORT, GPIO_MODE_AF, GPIO_PUPD_PULLUP, I2C_SCL_PIN);
    gpio_output_options_set(I2C_SCL_PORT, GPIO_OTYPE_OD, GPIO_OSPEED_LEVEL3, I2C_SCL_PIN);
    gpio_mode_set(I2C_SDA_PORT, GPIO_MODE_AF, GPIO_PUPD_PULLUP, I2C_SDA_PIN);
    gpio_output_options_set(I2C_SDA_PORT, GPIO_OTYPE_OD, GPIO_OSPEED_LEVEL3, I2C_SDA_PIN);

    i2c_flag_clear(I2C1, I2C_FLAG_NACK | I2C_FLAG_STPDET | I2C_FLAG_BERR |
                         I2C_FLAG_LOSTARB | I2C_FLAG_TIMEOUT);
}
