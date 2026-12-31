/**
  ******************************************************************************
  * @file    meas.h
  * @brief   物理量换算：ADC 原始值 → 电流(mA) / 电压(mV) / 温度(0.1℃)
  ******************************************************************************
  */
#ifndef __MEAS_H
#define __MEAS_H

#include <stdint.h>
#include <stdbool.h>
#include "hal_adc.h"

/* ---- 一次完整的采样结果 ---- */
typedef struct
{
    int32_t ia_ma;          /* U 相电流（mA，带符号） */
    int32_t ib_ma;          /* V 相电流 */
    int32_t ic_ma;          /* W 相电流 */
    int32_t vbus_mv;        /* 母线电压（mV） */
    int32_t temp_dc;        /* 板温（0.1℃，即 253 表示 25.3℃） */

    uint16_t raw[ADC_IDX_MAX];  /* 原始值，调试用 */
    bool     ok;            /* 本次采样是否可信（DMA 竞态校验通过） */
} meas_t;

/* ---- 初始化：校准电流零点 ----
 * 必须在 DRV8323H **未使能** 时调用（此时分流电阻上无电流，
 * 读到的就是纯零点偏置）。
 *
 * 为什么要校准：分流电阻只有 0.5mΩ、增益 20 倍，
 * 1A 电流在 ADC 输入上才 10mV。而运放本身的失调可能有几 mV，
 * 折算成电流就是几百 mA —— 不校准的话"零电流"会被读成 0.3~1A。 */
bool meas_init(void);

/* ---- 电流零点标定 ----
 *
 * ⚠️ 调用前提（缺一不可，否则标出来的是错的）：
 *   1. DRV8323 已使能（CSA 必须工作着，零电流输出 VREF/2）
 *   2. MOE = 0（PWM 不输出，分流电阻上确实没有电流）
 *   3. TIM1 已在跑（ADC 被 TRGO 触发，DMA 有真实数据）
 *
 * 返回 false 表示有效帧太少（ADC 没启动或触发源不对）。
 *
 * 为什么要单独拿出来：
 *   meas_init() 在开机时被调用，那时 DRV 还没使能 —— CSA 输出无效电平，
 *   标出来的零点完全错（实测 raw≈8100 而真值 34800，差 2000 LSB ≈ 10A）。
 *   所以每次给电机上电前都要在"CSA 工作 + 无电流"状态下重新标一次。 */
bool meas_zero_calibrate(void);

/* 零点是否有效（诊断用） */
bool meas_zero_valid(void);

/* ---- 用最新一帧原始值更新换算结果 ---- */
bool meas_update(meas_t *out);

/* ---- 取最近一次的换算结果（不做新采样）---- */
const meas_t *meas_last(void);

/* ---- 单独换算一个通道（调试用）---- */
int32_t meas_current_ma(uint16_t raw, adc_idx_t idx);

/* ---- 用 Ib+Ic 推算 Ia（默认开启）----
 *
 * 本板 IA 通道（PC0 / ADC 通道 10）有硬件缺陷：引脚存在漏电，
 * 即使分流电阻上无电流，读数也会偏几百 LSB（折算约 -4.6A），
 * 而且这个偏置随温度漂移、无法用零点校准消掉。
 *
 * 旧工程实测确认过这一点（HANDOFF 里记着"ch10 引脚漏电，读数不可信"），
 * 解决办法是用基尔霍夫电流定律：三相星形接法下 ia + ib + ic = 0，
 * 所以 ia = -(ib + ic)。
 *
 * IB(PC1/ch11) 和 IC(PC5/ch8) 两个通道正常，推算出来的 Ia 精度够用。
 * 把参数设成 false 可以关掉，改用 IA 的实测值（对比用）。 */
void meas_set_ia_from_bc(bool enable);

#endif /* __MEAS_H */
