#include "gpio.h"
#include "gd32f503v_eval.h"

void gpio_init(void)
{
    /* PA11 = RS485_DE，配置为推挽输出 */
    gd_eval_led_init(RS485_DE);
    /* DE 默认低电平：接收状态 */
    gd_eval_led_off(RS485_DE);
}
