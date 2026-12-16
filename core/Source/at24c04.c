#include "at24c04.h"
#include "i2c.h"
#include "systick.h"
#include <stddef.h>

#define EEPROM_I2C_TIMEOUT      20000u
#define EEPROM_WRITE_CYCLE_MS   5u
#define MAX_RELOAD_SIZE         255u

/* 等待标志位达到期望状态（expect_set=1 等置位，0 等清零），超时返回错误 */
static at24c04_status_t eeprom_wait_flag(uint32_t flag, uint8_t expect_set)
{
    uint32_t timeout = EEPROM_I2C_TIMEOUT;
    FlagStatus flag_state;

    do {
        flag_state = i2c_flag_get(EEPROM_I2C_PERIPH, flag);
        if(expect_set ? (SET == flag_state) : (RESET == flag_state)) {
            return AT24C04_OK;
        }
    } while(0U != (--timeout));

    return AT24C04_ERR_TIMEOUT;
}

/* 等待 STOP 完成并检查是否被 NACK */
static at24c04_status_t eeprom_wait_stop(void)
{
    at24c04_status_t status;

    status = eeprom_wait_flag(I2C_FLAG_STPDET, 1U);
    if(AT24C04_OK != status) {
        return status;
    }

    if(SET == i2c_flag_get(EEPROM_I2C_PERIPH, I2C_FLAG_NACK)) {
        i2c_flag_clear(EEPROM_I2C_PERIPH, I2C_FLAG_NACK);
        i2c_flag_clear(EEPROM_I2C_PERIPH, I2C_FLAG_STPDET);
        return AT24C04_ERR_NACK;
    }

    i2c_flag_clear(EEPROM_I2C_PERIPH, I2C_FLAG_STPDET);
    return AT24C04_OK;
}

/**
  * @brief  根据要访问的EEPROM内部地址，计算带P0位的器件地址（8位形式，含R/W位）
  * @param  memAddr: EEPROM内部地址 (0-511)
  * @param  isWrite: 操作类型，1为写，0为读
  * @retval 完整的8位地址（含R/W位）
  */
uint16_t at24c04_getdevaddr(uint16_t memAddr, uint8_t isWrite)
{
    uint16_t baseAddr = AT24C04_I2C_ADDR_WRITE;
    /* AT24C04 为 512 字节：内部地址 bit8 即器件地址中的 P0 位（8位形式 bit1） */
    uint16_t pageBit = ((memAddr >> 8) & 0x01u) << 1;
    return (uint16_t)(baseAddr | pageBit | (isWrite ? 0x00u : 0x01u));
}

/* 单页写：memAddr 所在页内写 len 字节（len <= 16，不跨页），带 5ms 写周期由调用者延时 */
static at24c04_status_t eeprom_page_write(uint16_t memAddr, const uint8_t *pData, uint8_t len)
{
    at24c04_status_t status;
    uint16_t devAddr;
    uint8_t i;

    if((0U == len) || (len > AT24C04_PAGE_SIZE)) {
        return AT24C04_ERR_PARAM;
    }

    /* 器件地址（写方向，R/W 位由 I2C_MASTER_TRANSMIT 控制） */
    devAddr = at24c04_getdevaddr(memAddr, 1U) & 0xFFFEu;

    i2c_master_addressing(EEPROM_I2C_PERIPH, devAddr, I2C_MASTER_TRANSMIT);
    /* 传输字节数 = 1 字节字地址 + len 字节数据 */
    i2c_transfer_byte_number_config(EEPROM_I2C_PERIPH, (uint8_t)(len + 1U));
    I2C_STAT(EEPROM_I2C_PERIPH) |= I2C_STAT_TBE;
    i2c_automatic_end_enable(EEPROM_I2C_PERIPH);

    /* 等总线空闲后再发 START */
    status = eeprom_wait_flag(I2C_FLAG_I2CBSY, 0U);
    if(AT24C04_OK != status) {
        goto fail;
    }
    i2c_start_on_bus(EEPROM_I2C_PERIPH);

    /* 地址阶段结束，发送字地址（内部地址低 8 位） */
    status = eeprom_wait_flag(I2C_FLAG_TBE, 1U);
    if(AT24C04_OK != status) {
        goto fail;
    }
    i2c_data_transmit(EEPROM_I2C_PERIPH, (uint8_t)(memAddr & 0xFFu));

    /* 依次发送数据字节 */
    for(i = 0U; i < len; i++) {
        status = eeprom_wait_flag(I2C_FLAG_TI, 1U);
        if(AT24C04_OK != status) {
            goto fail;
        }
        i2c_data_transmit(EEPROM_I2C_PERIPH, pData[i]);
    }

    /* AUTOEND 模式下字节数发完自动产生 STOP */
    status = eeprom_wait_stop();
    if(AT24C04_OK != status) {
        if(AT24C04_ERR_TIMEOUT == status) {
            i2c_bus_reset();
        }
        return status;
    }
    return AT24C04_OK;

fail:
    i2c_bus_reset();
    return status;
}

/* 单块读：从 memAddr 读 len 字节（1..256，不跨 256 字节块，P0 不变） */
static at24c04_status_t eeprom_read_block(uint16_t memAddr, uint8_t *pData, uint16_t len)
{
    at24c04_status_t status;
    uint16_t devAddr;
    uint16_t first_chunk;
    uint16_t remaining;
    uint16_t chunk;
    uint16_t i;

    if((0U == len) || (len > 256U)) {
        return AT24C04_ERR_PARAM;
    }

    devAddr = at24c04_getdevaddr(memAddr, 1U) & 0xFFFEu;

    /* 第一阶段：写方向发送器件地址 + 1 字节字地址，不自动结束 */
    I2C_STAT(EEPROM_I2C_PERIPH) |= I2C_STAT_TBE;
    i2c_master_addressing(EEPROM_I2C_PERIPH, devAddr, I2C_MASTER_TRANSMIT);
    i2c_transfer_byte_number_config(EEPROM_I2C_PERIPH, 1U);
    i2c_automatic_end_disable(EEPROM_I2C_PERIPH);

    status = eeprom_wait_flag(I2C_FLAG_I2CBSY, 0U);
    if(AT24C04_OK != status) {
        goto fail;
    }
    i2c_start_on_bus(EEPROM_I2C_PERIPH);

    status = eeprom_wait_flag(I2C_FLAG_TBE, 1U);
    if(AT24C04_OK != status) {
        goto fail;
    }
    i2c_data_transmit(EEPROM_I2C_PERIPH, (uint8_t)(memAddr & 0xFFu));

    /* 等字地址传输完成，然后准备读方向 */
    status = eeprom_wait_flag(I2C_FLAG_TC, 1U);
    if(AT24C04_OK != status) {
        goto fail;
    }

    /* 第二阶段：器件地址切到读方向 */
    i2c_master_addressing(EEPROM_I2C_PERIPH, devAddr, I2C_MASTER_RECEIVE);
    i2c_reload_enable(EEPROM_I2C_PERIPH);

    first_chunk = (len > MAX_RELOAD_SIZE) ? MAX_RELOAD_SIZE : len;
    i2c_transfer_byte_number_config(EEPROM_I2C_PERIPH, (uint8_t)first_chunk);
    if(len <= MAX_RELOAD_SIZE) {
        /* 一次收完：关闭 reload，打开自动停止 */
        i2c_reload_disable(EEPROM_I2C_PERIPH);
        i2c_automatic_end_enable(EEPROM_I2C_PERIPH);
    }

    /* 重复 START 进入接收 */
    i2c_start_on_bus(EEPROM_I2C_PERIPH);

    remaining = len;
    chunk = first_chunk;
    while(1) {
        status = eeprom_wait_flag(I2C_FLAG_TBE, 1U);
        if(AT24C04_OK != status) {
            goto fail;
        }
        for(i = 0U; i < chunk; i++) {
            status = eeprom_wait_flag(I2C_FLAG_RBNE, 1U);
            if(AT24C04_OK != status) {
                goto fail;
            }
            *pData = i2c_data_receive(EEPROM_I2C_PERIPH);
            pData++;
        }
        remaining -= chunk;
        if(0U == remaining) {
            break;
        }
        /* 超过 255 字节：等 reload 传输完成，再配置下一批 */
        status = eeprom_wait_flag(I2C_FLAG_TCR, 1U);
        if(AT24C04_OK != status) {
            goto fail;
        }
        chunk = (remaining > MAX_RELOAD_SIZE) ? MAX_RELOAD_SIZE : remaining;
        i2c_transfer_byte_number_config(EEPROM_I2C_PERIPH, (uint8_t)chunk);
        if(remaining <= MAX_RELOAD_SIZE) {
            i2c_reload_disable(EEPROM_I2C_PERIPH);
            i2c_automatic_end_enable(EEPROM_I2C_PERIPH);
        }
    }

    status = eeprom_wait_stop();
    if(AT24C04_OK != status) {
        if(AT24C04_ERR_TIMEOUT == status) {
            i2c_bus_reset();
        }
        return status;
    }
    return AT24C04_OK;

fail:
    i2c_bus_reset();
    return status;
}

/**
  * @brief  向AT24C04写入数据（自动按 16 字节页分段，每页后等内部写周期）
  * @param  memAddr: 起始地址 (0-511)
  * @param  pData: 待写入数据指针
  * @param  size: 数据长度（字节）
  * @retval at24c04_status_t 状态
  */
at24c04_status_t at24c04_write(uint16_t memAddr, const uint8_t *pData, uint16_t size)
{
    at24c04_status_t status;
    uint16_t bytesWritten = 0U;
    uint16_t pageRemaining;
    uint16_t toWrite;

    if((NULL == pData) || (0U == size)) {
        return AT24C04_ERR_PARAM;
    }
    if(((uint32_t)memAddr + (uint32_t)size) > AT24C04_TOTAL_SIZE) {
        return AT24C04_ERR_PARAM;
    }

    while(bytesWritten < size) {
        /* 当前页内剩余可写字节数（16 字节页与 256 字节块边界对齐，不会跨块） */
        pageRemaining = AT24C04_PAGE_SIZE - (memAddr % AT24C04_PAGE_SIZE);
        toWrite = ((size - bytesWritten) < pageRemaining) ? (size - bytesWritten) : pageRemaining;

        status = eeprom_page_write(memAddr, pData + bytesWritten, (uint8_t)toWrite);
        if(AT24C04_OK != status) {
            return status;
        }

        bytesWritten += toWrite;
        memAddr += toWrite;

        /* AT24C04 内部写周期典型 5ms，期间不响应 */
        delay_1ms(EEPROM_WRITE_CYCLE_MS);
    }
    return AT24C04_OK;
}

/**
  * @brief  从AT24C04读取数据（自动按 256 字节块分段，切换 P0 页选择位）
  * @param  memAddr: 起始地址 (0-511)
  * @param  pData: 数据存储缓冲区指针
  * @param  size: 数据长度（字节）
  * @retval at24c04_status_t 状态
  */
at24c04_status_t at24c04_read(uint16_t memAddr, uint8_t *pData, uint16_t size)
{
    at24c04_status_t status;
    uint16_t bytesRead = 0U;
    uint16_t blockRemaining;
    uint16_t toRead;

    if((NULL == pData) || (0U == size)) {
        return AT24C04_ERR_PARAM;
    }
    if(((uint32_t)memAddr + (uint32_t)size) > AT24C04_TOTAL_SIZE) {
        return AT24C04_ERR_PARAM;
    }

    while(bytesRead < size) {
        /* 顺序读时 P0 不会自动翻转，按 256 字节块（P0 页）边界分段 */
        blockRemaining = 0x100u - (memAddr & 0xFFu);
        toRead = ((size - bytesRead) < blockRemaining) ? (size - bytesRead) : blockRemaining;

        status = eeprom_read_block(memAddr, pData + bytesRead, toRead);
        if(AT24C04_OK != status) {
            return status;
        }

        bytesRead += toRead;
        memAddr += toRead;
    }
    return AT24C04_OK;
}
