#ifndef _AT24C04_H_
#define _AT24C04_H_

#include "main.h"

#ifdef __cplusplus
extern "C" {
#endif

/* 8位形式器件基地址：1010 00(P0) R/W，P0 由内部地址 bit8 决定 */
#define AT24C04_I2C_ADDR_WRITE   0xA0u
#define AT24C04_I2C_ADDR_READ    (AT24C04_I2C_ADDR_WRITE | 0x01u)

#define AT24C04_TOTAL_SIZE       512u   /* 4Kbit = 512 bytes */
#define AT24C04_PAGE_SIZE        16u    /* 页大小（字节） */

typedef enum {
    AT24C04_OK = 0,
    AT24C04_ERR_PARAM = 1,
    AT24C04_ERR_TIMEOUT = 2,
    AT24C04_ERR_NACK = 3
} at24c04_status_t;

/**
  * @brief  根据要访问的EEPROM内部地址，计算带P0位的器件地址（8位形式，含R/W位）
  * @param  memAddr: EEPROM内部地址 (0-511)
  * @param  isWrite: 操作类型，1为写，0为读
  * @retval 完整的8位地址（含R/W位）
  */
uint16_t at24c04_getdevaddr(uint16_t memAddr, uint8_t isWrite);
at24c04_status_t at24c04_write(uint16_t memAddr, const uint8_t *pData, uint16_t size);
at24c04_status_t at24c04_read(uint16_t memAddr, uint8_t *pData, uint16_t size);

#ifdef __cplusplus
}
#endif

#endif /* _AT24C04_H_ */
