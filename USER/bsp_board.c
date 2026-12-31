/**
  ******************************************************************************
  * @file    bsp_board.c
  * @brief   板级支持实现
  ******************************************************************************
  */
#include "bsp_board.h"
#include "main.h"

/* ---- DWT 周期计数器（微秒计时用）----
 *
 * 为什么用 DWT 而不是定时器：
 *   旧工程用 TIM5 的 CNT 当时间戳，结果 TIM5 的捕获通道根本没使能、
 *   计数单位也不是 1µs，算出来的电转速在 -4786 ~ +1781 之间乱跳
 *   （按霍尔边沿率应该是 +1690）。换成 DWT 后不受任何外设配置影响。
 *
 * 频率取自 SystemCoreClock，480MHz 时 1µs = 480 个周期。 */
static uint32_t s_us_per_tick = 1U;         /* 1µs 对应多少个 CPU 周期 */
static volatile uint32_t s_ms_tick;         /* 毫秒节拍计数 */
static bsp_tick_cb_t s_tick_cb;             /* 1ms 回调 */

/* -------------------------------------------------------------------------- */
/* 微秒计时                                                                    */
/* -------------------------------------------------------------------------- */

bool bsp_board_init(void)
{
    /* 1) 打开 DWT（Data Watchpoint and Trace）的周期计数器
     *
     * 顺序固定：先解锁、再使能 CYCCNT、最后清零。
     * 解锁魔数 0xC5ACCE55 是 ARM 规定的（CoreSight 架构）。 */
    CoreDebug->DEMCR |= CoreDebug_DEMCR_TRCENA_Msk;
    DWT->LAR          = 0xC5ACCE55UL;
    DWT->CTRL        |= DWT_CTRL_CYCCNTENA_Msk;
    DWT->CYCCNT       = 0U;

    /* 2) 算 1µs 是多少个周期
     *    SystemCoreClock 是 AHB 上面的 CPU 主频（本工程 480MHz）。 */
    s_us_per_tick = SystemCoreClock / 1000000U;

    if (s_us_per_tick == 0U)
    {
        s_us_per_tick = 1U;     /* 理论上不可能，防除零 */
    }

    s_ms_tick = 0U;
    s_tick_cb = 0;

    return true;
}

uint32_t bsp_now_us(void)
{
    /* CYCCNT 是 32 位、自由运行、溢出后自然回绕。
     * 除法在 480MHz 下约 15 个周期，1kHz 控制节拍里调用完全无压力。 */
    return (uint32_t)(DWT->CYCCNT / s_us_per_tick);
}

/* -------------------------------------------------------------------------- */
/* 毫秒节拍                                                                    */
/* -------------------------------------------------------------------------- */

void bsp_tick_inc(void)
{
    s_ms_tick++;
}

uint32_t bsp_time_ms(void)
{
    return s_ms_tick;
}

void bsp_set_tick_callback(bsp_tick_cb_t cb)
{
    s_tick_cb = cb;
}

/* -------------------------------------------------------------------------- */
/* 1ms 节拍入口（由 TIM6 中断调用）                                            */
/* -------------------------------------------------------------------------- */

void bsp_on_tim6_tick(void)
{
    bsp_tick_inc();

    /* 控制逻辑挂这里跑，保证节拍不受主循环影响。
     *
     * 注意：这是在中断上下文里，回调里不能有阻塞操作
     * （不能 HAL_Delay、不能等串口发送完成）。 */
    if (s_tick_cb != 0)
    {
        s_tick_cb();
    }
}
