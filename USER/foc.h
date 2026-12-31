/**
  ******************************************************************************
  * @file    foc.h
  * @brief   FOC 核心：正弦调制、Clarke/Park 变换、电流环
  *
  * 为什么必须用正弦驱动（SINE/FOC）而不是六步换相：
  *   六步换相是方波驱动，每 60° 电角度电流突然换相一次，
  *   转矩天生有 6 倍频脉动 —— 震动和噪音是原理性的，调不掉。
  *   只有三相同时按正弦调制、让合成矢量平滑旋转，
  *   转矩才连续，才能做到低噪音。
  ******************************************************************************
  */
#ifndef __FOC_H
#define __FOC_H

#include <stdint.h>
#include <stdbool.h>

/* ---- 正弦调制输出 ----
 *
 * theta_deg : 电角度（0~360）
 * amp       : 调制幅值（0~0.95）。
 *             三相占空比 = 0.5 ± amp·cos(θ - 2πk/3)，
 *             所以 amp=0.05 时占空比在 45%~55% 之间，峰峰值 10%。
 *
 * 内部只做数学，不碰硬件；输出通过 hal_mpwm_set_duty_abc 下发。 */
void foc_sine_output(float theta_deg, float amp);

/* ---- Clarke 变换：三相 → αβ ----
 * 输入是三相电流（mA），输出 αβ 分量（mA）。
 * 用等幅值变换：iα = ia，iβ = (ia + 2·ib)/√3 */
void foc_clarke(float ia, float ib, float ic, float *ialpha, float *ibeta);

/* ---- Park 变换：αβ → dq ----
 * theta_deg 是电角度 */
void foc_park(float ialpha, float ibeta, float theta_deg, float *id, float *iq);

/* ---- 反 Park：dq → αβ ---- */
void foc_inv_park(float vd, float vq, float theta_deg, float *valpha, float *vbeta);

/* ---- 反 Clarke + 中心化：αβ → 三相占空比（0~1）----
 * 返回的是 0~1 的相对占空比（0.5 是零点）。 */
void foc_inv_clarke_duty(float valpha, float vbeta,
                         float *da, float *db, float *dc);

/* ---- 输出 dq 电压（FOC 电流环的最终一步）----
 *
 * vd / vq 是归一化电压（0~1，对应母线电压的比例）。
 * 内部做反 Park → 反 Clarke → 正弦调制 → 下发到 TIM1。 */
void foc_output_dq(float vd, float vq, float theta_deg);

/* ---- 角度归一化到 0~360 ---- */
float foc_wrap_deg(float deg);

/* ---- 限幅 ---- */
float foc_clampf(float v, float lo, float hi);

#endif /* __FOC_H */
