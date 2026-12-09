/*!
    \file    usart.c
    \brief   USART0 收发：DMA 接收 + printf 发送，芯片 GD32F503CC

    - 接收：USART0_RX(PA10) -> DMA0 CH4 -> rxbuffer[0..255]
            以总线空闲（IDLE）作为一帧结束，收满 256 字节也算一帧。
    - 发送：不使用 DMA，printf 直接重定向到 USART0（见 gd32f503v_eval.c 的 fputc）。
*/

#include "usart.h"
#include "gd32f503v_eval.h"

#include <string.h>

#define USART0_DATA_ADDRESS     ((uint32_t)&USART_DATA(USART0))

/* DMA 接收缓冲区，DMA 从 rxbuffer[0] 开始顺序写入，不回绕 */
uint8_t rxbuffer[USART_RX_BUF_SIZE] = { 0 };

/* 最近一帧数据的信息，供主循环使用 */
volatile uint16_t g_rx_len = 0U;
volatile uint8_t  g_rx_frame_flag = 0U;

/* ---------------- RS485 方向控制（手动 DE，PA11） ---------------- */

/*!
    \brief      RS485 切换到发送：DE 拉高，使能收发器驱动器
    \param[in]  none
    \param[out] none
    \retval     none
*/
void rs485_tx_enable(void)
{
    gpio_bit_set(RS485_DE_GPIO_PORT, RS485_DE_PIN);
}

/*!
    \brief      RS485 切回接收：DE 拉低，驱动器关闭、接收器使能
    \param[in]  none
    \param[out] none
    \retval     none
*/
void rs485_rx_enable(void)
{
    gpio_bit_reset(RS485_DE_GPIO_PORT, RS485_DE_PIN);
}

void usart_init(void)
{
    dma_parameter_struct dma_init_struct;

    rcu_periph_clock_enable(RCU_DMA0);
    rcu_periph_clock_enable(RCU_DMAMUX);

    /* PA9 -> USART0_TX, PA10 -> USART0_RX, 115200 8N1 */
    gd_eval_com_init(EVAL_COM0);

    /* ---------------- DMA0 CH4：USART0 接收 ---------------- */
    dma_deinit(DMA0, DMA_CH4);
    dma_struct_para_init(&dma_init_struct);

    dma_init_struct.request      = DMA_REQUEST_USART0_RX;
    dma_init_struct.direction    = DMA_PERIPHERAL_TO_MEMORY;
    dma_init_struct.memory_addr  = (uint32_t)rxbuffer;
    dma_init_struct.memory_inc   = DMA_MEMORY_INCREASE_ENABLE;
    dma_init_struct.memory_width = DMA_MEMORY_WIDTH_8BIT;
    dma_init_struct.number       = USART_RX_BUF_SIZE;
    dma_init_struct.periph_addr  = USART0_DATA_ADDRESS;
    dma_init_struct.periph_inc   = DMA_PERIPH_INCREASE_DISABLE;
    dma_init_struct.periph_width = DMA_PERIPHERAL_WIDTH_8BIT;
    dma_init_struct.priority     = DMA_PRIORITY_HIGH;
    dma_init(DMA0, DMA_CH4, &dma_init_struct);

    /* 单次传输模式：每收完一帧在中断里重新装载 */
    dma_circulation_disable(DMA0, DMA_CH4);
    dma_memory_to_memory_disable(DMA0, DMA_CH4);
    dmamux_synchronization_disable(DMAMUX_MUXCH4);

    /* 收满 256 字节但总线一直不空闲时，也要通知一次"帧完成" */
    dma_interrupt_flag_clear(DMA0, DMA_CH4, DMA_INT_FLAG_GIF);
    dma_interrupt_enable(DMA0, DMA_CH4, DMA_INT_FTF);
    dma_channel_enable(DMA0, DMA_CH4);

    /* 使能 USART0 的 DMA 接收请求 */
    usart_dma_receive_config(USART0, USART_DENR_ENABLE);

    /* 总线空闲中断：判断一帧结束 */
    usart_interrupt_enable(USART0, USART_INT_IDLE);

    nvic_irq_enable(USART0_IRQn, 0, 0);
    nvic_irq_enable(DMA0_Channel4_IRQn, 0, 1);

    /* 上电默认处于接收状态 */
    rs485_rx_enable();
}

/*!
    \brief      USART0 空闲中断 / DMA 传输完成中断里调用：
                结算这一帧的长度，并把 DMA 重新装到 rxbuffer 开头
    \param[in]  none
    \param[out] none
    \retval     none
*/
void usart_rx_dma_restart(void)
{
    uint16_t len;

    dma_channel_disable(DMA0, DMA_CH4);

    /* 已接收字节数 = 缓冲区大小 - DMA 剩余传输个数 */
    len = (uint16_t)(USART_RX_BUF_SIZE - dma_transfer_number_get(DMA0, DMA_CH4));
    if(len > 0U) {
        g_rx_len = len;
        g_rx_frame_flag = 1U;
    }

    /* 下一帧重新从 rxbuffer[0] 开始写 */
    dma_memory_address_config(DMA0, DMA_CH4, (uint32_t)rxbuffer);
    dma_transfer_number_config(DMA0, DMA_CH4, USART_RX_BUF_SIZE);
    dma_interrupt_flag_clear(DMA0, DMA_CH4, DMA_INT_FLAG_GIF);
    dma_channel_enable(DMA0, DMA_CH4);
}

/*!
    \brief      主循环里取一帧数据（复制出来后再慢慢处理，避免被下一帧覆盖）
    \param[in]  dst: 目标缓冲区
    \param[in]  max_len: 目标缓冲区大小
    \param[out] none
    \retval     本次取到的字节数，0 表示没有新数据
*/
uint16_t usart_rx_read(uint8_t *dst, uint16_t max_len)
{
    uint16_t len;

    if((0U == g_rx_frame_flag) || (0U == max_len) || (NULL == dst)) {
        return 0U;
    }

    len = g_rx_len;
    if(len > max_len) {
        len = max_len;
    }

    /* 先清标志再复制：复制期间即使来了新帧，标志也不会被误清 */
    g_rx_frame_flag = 0U;
    memcpy(dst, rxbuffer, len);

    return len;
}

/*!
    \brief      发送单个字节，数值原样上线
                例如 usart_send_byte(0x65) 发送的是一个字节 0x65（十进制 101），
                不是字符 '6'、'5'
    \param[in]  data: 要发送的字节
    \param[out] none
    \retval     none
*/
void usart_send_byte(uint8_t data)
{
    rs485_tx_enable();
    usart_data_transmit(USART0, data);
    while(RESET == usart_flag_get(USART0, USART_FLAG_TBE)) {
    }
    /* 等该字节完全移出移位寄存器再切回接收，避免把尾部截断 */
    while(RESET == usart_flag_get(USART0, USART_FLAG_TC)) {
    }
    rs485_rx_enable();
}

/*!
    \brief      发送一段原始字节，数值原样上线
                例如 buf = {0x65, 0x0A}，串口助手 HEX 显示就是 65 0A
    \param[in]  data: 数据首地址
    \param[in]  len: 字节数
    \param[out] none
    \retval     none
*/
void usart_send_bytes(const uint8_t *data, uint16_t len)
{
    if((NULL == data) || (0U == len)) {
        return;
    }

    rs485_tx_enable();
    while(len > 0U) {
        usart_data_transmit(USART0, *data);
        while(RESET == usart_flag_get(USART0, USART_FLAG_TBE)) {
        }
        data++;
        len--;
    }
    /* 最后一个字节完全移出后再切回接收（DE 拉低），整帧共用一个发送窗口 */
    while(RESET == usart_flag_get(USART0, USART_FLAG_TC)) {
    }
    rs485_rx_enable();
}
