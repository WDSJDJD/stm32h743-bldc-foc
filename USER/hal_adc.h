/**
  ******************************************************************************
  * @file    hal_adc.h
  * @brief   ADC 采样层：三相电流 + 母线电压 + 板温
  *
  * 硬件配置（CubeMX）：
  *   ADC1 规则组 5 通道，TIM1 TRGO（PWM 谷点）触发，DMA Circular 搬运
  *   Rank1=CH10(IA) Rank2=CH11(IB) Rank3=CH8(IC) Rank4=CH18(VBUS) Rank5=CH4(NTC)
  ******************************************************************************
  */
#ifndef __HAL_ADC_H
#define __HAL_ADC_H

#include <stdint.h>
#include <stdbool.h>

/* 逻辑通道顺序，必须和 CubeMX 里 Rank1..5 一致 */
typedef enum
{
    ADC_IDX_IA = 0,     /* U 相电流 */
    ADC_IDX_IB,         /* V 相电流 */
    ADC_IDX_IC,         /* W 相电流 */
    ADC_IDX_VBUS,       /* 母线电压 */
    ADC_IDX_NTC,        /* 板载温感 */
    ADC_IDX_MAX,
} adc_idx_t;

/* ---- 初始化：启动 ADC + DMA ----
 * 必须在 MX_ADC1_Init() / MX_DMA_Init() 之后调用。 */
bool hal_adc_init(void);

/* ---- 读取一次全部通道的原始值 ----
 * out 是长度 ADC_IDX_MAX 的数组。
 *
 * 内部会做"读两次比对"的竞态保护：DMA 每 100µs（10kHz）重写一遍缓冲，
 * 而一次 5 通道序列要 25~37µs，读取随时可能落在写入过程中 ——
 * 那样同一帧里前半是新值、后半是旧值，三相就不同源了（旧工程踩过这个坑，
 * 表现为 ia+ib+ic 不为零、电流读数偶发归零）。 */
bool hal_adc_read(uint16_t out[ADC_IDX_MAX]);

/* ---- 读 ADC 满量程（16 位模式返回 65535）---- */
uint32_t hal_adc_full_scale(void);

/* ---- 诊断：序列被完整读取成功的次数 ---- */
uint32_t hal_adc_read_count(void);

#endif /* __HAL_ADC_H */
