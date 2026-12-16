/*!
    \file    main.c
    \brief   led spark with systick, USART print and key example

    \version 2025-12-17, V1.0.3, firmware for GD32F50x
*/

/*
    Copyright (c) 2025, GigaDevice Semiconductor Inc.

    Redistribution and use in source and binary forms, with or without modification, 
are permitted provided that the following conditions are met:

    1. Redistributions of source code must retain the above copyright notice, this 
       list of conditions and the following disclaimer.
    2. Redistributions in binary form must reproduce the above copyright notice, 
       this list of conditions and the following disclaimer in the documentation 
       and/or other materials provided with the distribution.
    3. Neither the name of the copyright holder nor the names of its contributors 
       may be used to endorse or promote products derived from this software without 
       specific prior written permission.

    THIS SOFTWARE IS PROVIDED BY THE COPYRIGHT HOLDERS AND CONTRIBUTORS "AS IS" 
AND ANY EXPRESS OR IMPLIED WARRANTIES, INCLUDING, BUT NOT LIMITED TO, THE IMPLIED 
WARRANTIES OF MERCHANTABILITY AND FITNESS FOR A PARTICULAR PURPOSE ARE DISCLAIMED. 
IN NO EVENT SHALL THE COPYRIGHT HOLDER OR CONTRIBUTORS BE LIABLE FOR ANY DIRECT, 
INDIRECT, INCIDENTAL, SPECIAL, EXEMPLARY, OR CONSEQUENTIAL DAMAGES (INCLUDING, BUT 
NOT LIMITED TO, PROCUREMENT OF SUBSTITUTE GOODS OR SERVICES; LOSS OF USE, DATA, OR 
PROFITS; OR BUSINESS INTERRUPTION) HOWEVER CAUSED AND ON ANY THEORY OF LIABILITY, 
WHETHER IN CONTRACT, STRICT LIABILITY, OR TORT (INCLUDING NEGLIGENCE OR OTHERWISE) 
ARISING IN ANY WAY OUT OF THE USE OF THIS SOFTWARE, EVEN IF ADVISED OF THE POSSIBILITY 
OF SUCH DAMAGE.
*/

#include "gd32f50x.h"
#include "systick.h"
#include <stdio.h>
#include "main.h"
#include "gd32f503v_eval.h"
#include "spi.h"
#include "i2c.h"
#include "at24c04.h"

/*!
    \brief      toggle the led every 500ms
    \param[in]  none
    \param[out] none
    \retval     none
*/
void led_spark(void)
{
    static __IO uint32_t timingdelaylocal = 0U;

    if(timingdelaylocal){

        if(timingdelaylocal < 500U){
            gd_eval_led_on(LED1);
            gd_eval_led_on(LED2);
        }else{
            gd_eval_led_off(LED1);
            gd_eval_led_off(LED2);
        }

        timingdelaylocal--;
    }else{
        timingdelaylocal = 1000U;
    }
}

/*!
    \brief      main function
    \param[in]  none
    \param[out] none
    \retval     none
*/

int main(void)
{
    /************************************************************/
    /* Enabling the parameter checking feature of the firmware  */
    /* will reduce code execution efficiency. It is recommended */
    /* that the parameter checking feature be used only during  */
    /* the code development phase.                              */
    /************************************************************/
#ifdef __FIRMWARE_VERSION_DEFINE
    uint32_t fw_ver = 0;
#endif
    uint16_t rx_len;
    static uint8_t rx_frame[USART_RX_BUF_SIZE];

    /* configure systick */
    systick_config();
    /* initialize the LEDs, USART and key */
    gpio_init();
    usart_init();
    adc_spi_init();
    i2c_init();

#ifdef __FIRMWARE_VERSION_DEFINE
    fw_ver = gd32f50x_firmware_version_get();
    /* print firmware version */
    printf("\r\ngd32f50x series firmware version: V%d.%d.%d", (uint8_t)(fw_ver >> 24), (uint8_t)(fw_ver >> 16), (uint8_t)(fw_ver >> 8));
#endif /* __FIRMWARE_VERSION_DEFINE */

    /* ---------------- EEPROM (AT24C04 @ I2C1) 读写 demo ---------------- */
    {
        static const char ee_wbuf[] = "Y75_GD32 AT24C04 demo!";
        uint8_t ee_rbuf[sizeof(ee_wbuf)];
        at24c04_status_t ee_status;
        uint16_t ee_len;
        uint16_t i;
        uint8_t match = 1U;

        ee_len = (uint16_t)(sizeof(ee_wbuf) - 1U);
        printf("\r\n==== EEPROM AT24C04 demo ====\r\n");
        printf("write %u bytes to 0x0000: %s\r\n", (unsigned int)ee_len, ee_wbuf);

        ee_status = at24c04_write(0x0000U, (const uint8_t *)ee_wbuf, ee_len);
        if(AT24C04_OK == ee_status) {
            ee_status = at24c04_read(0x0000U, ee_rbuf, ee_len);
        }

        if(AT24C04_OK == ee_status) {
            ee_rbuf[ee_len] = '\0';
            printf("read  %u bytes from 0x0000: ", (unsigned int)ee_len);
            for(i = 0U; i < ee_len; i++) {
                printf("%02X ", ee_rbuf[i]);
                if(ee_rbuf[i] != (uint8_t)ee_wbuf[i]) {
                    match = 0U;
                }
            }
            printf("\r\nascii: %s\r\n", (char *)ee_rbuf);
            printf("EEPROM demo %s\r\n", match ? "PASS" : "FAIL(data mismatch)");
        } else {
            printf("EEPROM demo FAIL, status=%d\r\n", (int)ee_status);
        }
    }

    while (1){
        /* 每收到一帧（空闲或满 256 字节）取出来处理，示例：原样回显 */
        rx_len = usart_rx_read(rx_frame, sizeof(rx_frame));
        if(0U != rx_len){
            usart_send_bytes(rx_frame, rx_len);
        }
    }
}
