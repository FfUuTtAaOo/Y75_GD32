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
#include "ad4190.h"
#include "timer.h"

/* ---------------- AD4190 6 通道采集 demo ---------------- */
#define DEMO_FILTER_WINDOW          30U
#define DEMO_SAMPLE_INTERVAL_MS     1U
#define DEMO_PRINT_DIV              100U

typedef struct {
    float buf[DEMO_FILTER_WINDOW];
    float sum;
    uint8_t index;
    uint8_t initialized;
} demo_ma_filter_t;

static demo_ma_filter_t g_demo_filter[AD4190_NUM_CHANNELS];

/* 原始码值转 mV：AD4190 双极性输出是二进制补码（0 V 差分 = 0x000000，
   -1 LSB = 0xFFFFFF），换算口径与 Y75_4190 的 adc_data_calculate() 一致，
   满量程 ±2500（该刻度已包含 PGA×128 的放大倍率） */
static float demo_raw_to_mv(uint32_t raw)
{
    int32_t code = (int32_t)(raw & 0xFFFFFFU);

    if ((code & 0x800000) != 0) {
        code -= 0x1000000;
    }

    return (float)code * (1.0f / 8388608.0f) * (-2500.0f);
}

/* 30 点滑动平均，逻辑同 Y75_4190 的 FloatFilter */
static float demo_filter_update(uint8_t ch, float sample)
{
    demo_ma_filter_t *f = &g_demo_filter[ch];
    uint8_t i;

    if(0U == f->initialized) {
        for(i = 0U; i < DEMO_FILTER_WINDOW; i++) {
            f->buf[i] = sample;
        }
        f->sum = sample * (float)DEMO_FILTER_WINDOW;
        f->index = 0U;
        f->initialized = 1U;
        return sample;
    }

    f->sum -= f->buf[f->index];
    f->buf[f->index] = sample;
    f->sum += sample;
    f->index++;
    if(f->index >= DEMO_FILTER_WINDOW) {
        f->index = 0U;
    }

    return f->sum / (float)DEMO_FILTER_WINDOW;
}

/* 最小浮点转字符串，避免依赖 printf 的 %f（microlib/精简 C 库可能不支持） */
static int demo_fmt_float(char *dst, int max, float v)
{
    static const uint32_t pow10[6] = { 1UL, 10UL, 100UL, 1000UL, 10000UL, 100000UL };
    uint32_t ip, fp;
    char tmp[12];
    int n = 0, k = 0, i;

    if(max < 2) {
        return 0;
    }

    if(v != v) {
        static const char nan_txt[] = "NaN";
        for(i = 0; (nan_txt[i] != '\0') && (n < (max - 1)); i++) {
            dst[n++] = nan_txt[i];
        }
        dst[n] = '\0';
        return n;
    }

    if(v < 0.0f) {
        if(n < (max - 1)) {
            dst[n++] = '-';
        }
        v = -v;
    }

    ip = (uint32_t)v;
    fp = (uint32_t)((v - (float)ip) * 1000000.0f + 0.5f);
    if(fp >= 1000000UL) {
        ip += 1UL;
        fp = 0UL;
    }

    do {
        tmp[k++] = (char)('0' + (ip % 10UL));
        ip /= 10UL;
    } while((ip != 0UL) && (k < (int)sizeof(tmp)));

    while((k > 0) && (n < (max - 1))) {
        dst[n++] = tmp[--k];
    }
    if(n < (max - 1)) {
        dst[n++] = '.';
    }
    for(i = 5; i >= 0; i--) {
        if(n < (max - 1)) {
            dst[n++] = (char)('0' + ((fp / pow10[i]) % 10UL));
        }
    }
    dst[n] = '\0';
    return n;
}

static int demo_line_append(char *dst, int pos, int cap, const char *s)
{
    while((*s != '\0') && (pos < (cap - 1))) {
        dst[pos++] = *s++;
    }
    return pos;
}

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

    /* configure systick */
    systick_config();
    /* initialize the LEDs, USART and key */
    gpio_init();
    usart_init();
    timer2_init();
    adc_spi_init();
    i2c_init();

#ifdef __FIRMWARE_VERSION_DEFINE
    fw_ver = gd32f50x_firmware_version_get();
    /* print firmware version */
    printf("\r\ngd32f50x series firmware version: V%d.%d.%d", (uint8_t)(fw_ver >> 24), (uint8_t)(fw_ver >> 16), (uint8_t)(fw_ver >> 8));
#endif /* __FIRMWARE_VERSION_DEFINE */

    if(ad4190_init(ADC_SAMPLING_RATE) != 0) {
        printf("AD4190 FAIL\r\n");
    } else {
        printf("AD4190 OK\r\n");
        /* 上电打印一次各通道 SETUP/MAP 回读，确认配置真的写进了芯片 */
        ad4190_diag();
    }

    if(!ad4190_ready()) {
        while (1) {
        }
    }

    {
        uint32_t raw[AD4190_NUM_CHANNELS];
        float filtered[AD4190_NUM_CHANNELS];
        char line[128];
        int pos;
        uint32_t print_cnt = 0U;
        uint32_t fail_cnt = 0U;
        uint8_t i;

        /* 连续读取 6 通道：原始码 -> mV(float) -> 30 点滑动滤波 -> UART 输出 */
        while (1) {
            if(0 == ad4190_read6(raw)) {
                for(i = 0U; i < AD4190_NUM_CHANNELS; i++) {
                    filtered[i] = demo_filter_update(i, demo_raw_to_mv(raw[i]));
                }

                print_cnt++;
                if(print_cnt >= DEMO_PRINT_DIV) {
                    print_cnt = 0U;
                    pos = 0;
                    pos = demo_line_append(line, pos, (int)sizeof(line), "channel: ");
                    for(i = 0U; i < AD4190_NUM_CHANNELS; i++) {
                        if(i > 0U) {
                            pos = demo_line_append(line, pos, (int)sizeof(line), ", ");
                        }
                        pos += demo_fmt_float(line + pos, (int)sizeof(line) - pos, filtered[i]);
                    }
                    pos = demo_line_append(line, pos, (int)sizeof(line), "\r\n");
                    usart_send_bytes((const uint8_t *)line, (uint16_t)pos);
                }
            } else {
                fail_cnt++;
                if(fail_cnt >= DEMO_PRINT_DIV) {
                    fail_cnt = 0U;
                    printf("AD4190 read fail\r\n");
                }
            }

            delay_1ms(DEMO_SAMPLE_INTERVAL_MS);
        }
    }
}
