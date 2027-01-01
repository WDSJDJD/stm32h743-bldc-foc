/**
  ******************************************************************************
  * @file    hal_motor_pwm.h
  * @brief   TIM1 三相互补 PWM 控制
  *
  * 硬件：TIM1 中心对齐 10kHz，CH1/2/3 + CH1N/2N/3N（PE8~PE13），死区 100ns。
  *
  * 相与通道的对应关系（**交叉的，别想当然**）：
  *     U 相 → TIM1_CH3 / CH3N  (PE13 / PE12)
  *     V 相 → TIM1_CH2 / CH2N  (PE11 / PE10)
  *     W 相 → TIM1_CH1 / CH1N  (PE9  / PE8 )
  *
  * 这个交叉关系来自板子实际布线（旧工程验证过），
  * 写反了表现为电机抖动、电流三相不平衡。
  ******************************************************************************
  */
#ifndef __HAL_MOTOR_PWM_H
#define __HAL_MOTOR_PWM_H

#include <stdint.h>
#include <stdbool.h>

/* 占空比用"万份比"：0 = 0%，10000 = 100%。
 * 比千分比精确（ARR=12000 时 1 万份 ≈ 1.2 个 CCR 计数）。 */
#define MPWM_DUTY_MAX       10000U

typedef enum
{
    MPWM_PHASE_U = 0,   /* U 相 → TIM1_CH3 */
    MPWM_PHASE_V,       /* V 相 → TIM1_CH2 */
    MPWM_PHASE_W,       /* W 相 → TIM1_CH1 */
    MPWM_PHASE_MAX,
} mpwm_phase_t;

/* 每相的输出状态 —— 六步换相就是给三相各选一种状态 */
typedef enum
{
    MPWM_OFF = 0,   /* 上下管全关，该相悬空 */
    MPWM_LOW,       /* 下管常通（接地），上管关 */
    MPWM_PWM,       /* 上管按占空比斩波，下管互补（带死区） */
} mpwm_mode_t;

/* ---- 初始化 ----
 * 要求 MX_TIM1_Init() 已完成。本函数会启动 TIM1 计数器（ADC 的 TRGO
 * 依赖它），但保持 MOE 关闭、三相全关，不会驱动电机。 */
bool hal_mpwm_init(void);

/* ---- 设置单相状态 ---- */
bool hal_mpwm_set_phase(mpwm_phase_t ph, mpwm_mode_t mode, uint16_t duty);

/* ---- 三相全关（悬空），并把 MOE 关掉 ----
 * 停止电机、故障时都应该先调这个。 */
void hal_mpwm_all_off(void);

/* ---- 转向：交换两相输出 ----
 * dir > 0 正转，dir < 0 反转。
 * ⚠️ 只能在输出关闭时切换（驱动中换映射会让电流矢量突然反相）。 */
void hal_mpwm_set_dir(int8_t dir);

/* ---- 主输出使能（MOE）----
 * 关掉时六路输出全部无效（PWM 信号被硬件的 off-state 逻辑切断）。
 * MOE=0 是"安全态"，上电默认就是关的。 */
void hal_mpwm_output_enable(bool en);

/* ---- 一次性给三相设状态（六步换相用）----
 * 内部先算好三相再统一写寄存器，避免中途出现"两相都导通"的危险窗口。 */
bool hal_mpwm_set_three(mpwm_mode_t u, mpwm_mode_t v, mpwm_mode_t w, uint16_t duty);

/* ==== 正弦调制（FOC / SINE 用）====
 *
 * 六步换相是"一相斩波、一相接地、一相悬空"，而正弦驱动要求三相
 * **同时**都在斩波，各自按正弦规律给不同的占空比。
 *
 * 参数是三相占空比（万份比 0~10000）。调用内部会：
 *   1. 把三相都设成 MPWM_PWM 模式（上下管互补、带死区）
 *   2. 分别写入各自的 CCR
 *
 * 注意：这是 FOC 的最终输出级。SVPWM 算出来的三相占空比直接喂给这里。 */
bool hal_mpwm_set_duty_abc(uint16_t da, uint16_t db, uint16_t dc);

/* ---- 改占空比（保持当前相状态不变）----
 * 六步换相时相状态由霍尔决定，只有占空比随油门变化，
 * 所以调油门走这个接口，不用重设相状态。 */
void hal_mpwm_set_duty(uint16_t duty);

/* ---- 读当前占空比（万份比）---- */
uint16_t hal_mpwm_get_duty(void);

/* ---- DRV8323H 控制 ----
 * ENABLE(PD2)：拉高才输出，上电默认低（安全）
 * CAL(PD3)：校准电流运放偏置，需要给一个高脉冲
 * nFAULT(PD4)：低有效故障指示 */
void hal_drv8323_enable(bool en);
bool hal_drv8323_calibrate(void);
bool hal_drv8323_fault(void);       /* true = 有故障（nFAULT 为低） */

#endif /* __HAL_MOTOR_PWM_H */
