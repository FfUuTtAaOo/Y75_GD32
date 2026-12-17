#ifndef _SPI_H_
#define _SPI_H_

#include "main.h"

/* AD4190 片选：PA4，低有效，软件控制 */
#define ADC_SPI_CS_PORT     GPIOA
#define ADC_SPI_CS_PIN      GPIO_PIN_4

/* SPI0 初始化：PA5=SCK PA6=MISO PA7=MOSI，Mode 0，7.875MHz */
void adc_spi_init(void);

/* 切换 SPI0 时钟模式（SPI_CK_PL_xxx），用于初始化失败时的模式扫描 */
void adc_spi_set_mode(uint32_t clock_polarity_phase);

/* 全双工收发（CS 由调用者控制），成功返回 0，超时/错误返回 -1 */
int adc_spi_transfer(const uint8_t *tx, uint8_t *rx, uint16_t len);

#endif
