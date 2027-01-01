/**
  ******************************************************************************
  * @file    bsp_board.h
  * @brief   板级支持：微秒计时、毫秒节拍、系统启动
  *
  * 这一层只做"和具体芯片/板子打交道"的事，不包含任何电机逻辑。
  * 电机相关的代码只允许通过这里的接口拿时间，不要直接碰 DWT/TIM。
  ******************************************************************************
  */
#ifndef __BSP_BOARD_H
#define __BSP_BOARD_H

#include <stdint.h>
#include <stdbool.h>

/* ---- 板级初始化 ----
 * 必须在所有 MX_xxx_Init() 之后、其他 USER 模块 Init 之前调用。
 * 做的事：打开 DWT 周期计数器（微秒计时）、启动 TIM6 的 1ms 节拍。 */
bool bsp_board_init(void);

/* ---- 微秒时间戳 ----
 * 用 DWT 的 CPU 周期计数器换算。480MHz 下一个周期约 2ns，精度足够。
 *
 * 为什么不用定时器：旧工程吃过亏 —— 用 TIM5 的 CNT 做时间戳，
 * 但 TIM5 捕获没使能、计数单位也不是 1µs，算出来的速度完全离谱
 * （erpm 在 -4786~+1781 之间乱跳）。DWT 不受外设配置影响。 */
uint32_t bsp_now_us(void);

/* ---- 毫秒节拍计数 ----
 * 由 TIM6 的 1ms 中断自增。用于遥测时间戳、超时判断。 */
uint32_t bsp_time_ms(void);
void     bsp_tick_inc(void);        /* 只给 TIM6 中断调用 */

/* ---- 毫秒节拍回调 ----
 * 注册后每个 1ms 被调用一次（在中断上下文里）。
 * 控制逻辑挂这里，保证节拍稳定，不受主循环其他任务影响。 */
typedef void (*bsp_tick_cb_t)(void);
void bsp_set_tick_callback(bsp_tick_cb_t cb);

/* ---- 1ms 节拍入口 ----
 * 只由 TIM6 的更新中断调用（在 main.c 的 HAL_TIM_PeriodElapsedCallback 里）。
 * 它会推进毫秒计数并调用上面注册的回调。 */
void bsp_on_tim6_tick(void);

/* ---- 独立看门狗 ----
 * 超时后硬件复位。复位会关闭 PWM，电机自由滑行（不是主动刹车）。 */
void bsp_iwdg_init(uint32_t timeout_ms);
void bsp_iwdg_feed(void);

/* ---- 黑匣子：记录"最后执行到哪"，复位后可用 !BB 读 ----
 * tag 的含义由调用方定义（见 app_bldc.c 里的 BB_* 宏）。 */
void bsp_bb_mark(uint32_t tag, int32_t d0, int32_t d1, int32_t d2);
bool bsp_bb_read(uint32_t *seq, uint32_t *tag, uint32_t *ms,
                 int32_t *d0, int32_t *d1, int32_t *d2);
void bsp_bb_clear(void);

#endif /* __BSP_BOARD_H */
