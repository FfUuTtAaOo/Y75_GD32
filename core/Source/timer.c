#include "gd32f50x.h"
#include "timer.h"

volatile uint32_t g_tick_ms = 0U;

/*!
    \brief      configure TIMER2 as a 1kHz tick source
    \param[in]  none
    \param[out] none
    \retval     none
    \note       TIMER2 挂在 APB1 上，APB1 = AHB/2 = 126MHz，APB1 分频不为 1 时
                CK_TIMER = 2 x CK_APB1 = 252MHz；分频 252 后计数 1MHz，周期 1000
                产生 1kHz 更新中断，中断里对 g_tick_ms 加 1。
*/
void timer2_init(void)
{
    timer_parameter_struct initpara;

    rcu_periph_clock_enable(RCU_TIMER2);

    timer_deinit(TIMER2);
    timer_struct_para_init(&initpara);
    initpara.prescaler         = 252U - 1U;
    initpara.alignedmode       = TIMER_COUNTER_EDGE;
    initpara.counterdirection  = TIMER_COUNTER_UP;
    initpara.period            = 1000U - 1U;
    initpara.clockdivision     = TIMER_CKDIV_DIV1;
    initpara.repetitioncounter = 0U;
    timer_init(TIMER2, &initpara);

    timer_interrupt_flag_clear(TIMER2, TIMER_INT_FLAG_UP);
    timer_interrupt_enable(TIMER2, TIMER_INT_UP);

    nvic_irq_enable(TIMER2_IRQn, 0U, 0U);

    timer_enable(TIMER2);
}
