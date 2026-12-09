#ifndef _USART_H_
#define _USART_H_

#include "main.h"
#include <stdio.h>
#include "gd32f50x.h"
#include "gd32f503v_eval.h"

/* DMA 接收缓冲区大小，同时也是单帧最大长度 */
#define USART_RX_BUF_SIZE    256U

/* DMA 接收缓冲区：USART0 收到的数据由 DMA 从 rxbuffer[0] 起顺序写入 */
extern uint8_t rxbuffer[USART_RX_BUF_SIZE];

/* 最近一帧数据的长度和"新帧到达"标志，供主循环使用 */
extern volatile uint16_t g_rx_len;
extern volatile uint8_t  g_rx_frame_flag;

/* 初始化 USART0 + DMA 接收（PA9/PA10，115200 8N1），DE(PA11) 置为接收态 */
void usart_init(void);

/* RS485 方向控制（DE = PA11）：高电平发送、低电平接收 */
void rs485_tx_enable(void);
void rs485_rx_enable(void);

/* 发送单个字节：usart_send_byte(0x65) 线路上就是 0x65 这一个字节
   （串口助手用 HEX 显示看到 65，用文本显示会看到 ASCII 字符 'e'） */
void usart_send_byte(uint8_t data);

/* 发送一段原始字节：buf = {0x65, 0x0A} 线路上就是 0x65、0x0A 两个字节 */
void usart_send_bytes(const uint8_t *data, uint16_t len);

/* 主循环里调用：把最近一帧复制到 dst，返回长度；无新数据返回 0 */
uint16_t usart_rx_read(uint8_t *dst, uint16_t max_len);

/* 仅供 USART0 / DMA0_Channel4 中断服务函数调用：重新装载接收 DMA */
void usart_rx_dma_restart(void);

#endif
