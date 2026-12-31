/**
  ******************************************************************************
  * @file    hal_adc.c
  * @brief   ADC 采样层实现
  ******************************************************************************
  */
#include "hal_adc.h"
#include "main.h"
#include "adc.h"

/* -------------------------------------------------------------------------- */
/* DMA 缓冲区：必须放在 DMA 能访问、且不和 .data/.bss 冲突的地方                */
/* -------------------------------------------------------------------------- */
/* 两个坑都要避开：
 *
 * 坑 1：STM32H743 的 DMA1/DMA2 **访问不到 DTCM**（0x20000000 那 128KB）。
 *       如果缓冲区落在 DTCM，DMA 写入全部丢失，读出来恒 0，
 *       而且编译运行都不报错。
 *
 * 坑 2：本工程的 .data/.bss 被链接器放在 AXI SRAM **起始处**
 *       （0x24000000 附近，SystemCoreClock 就在 0x24000008）。
 *       如果缓冲区也从 0x24000000 开始，DMA 每搬一次就把 .data 覆盖一遍，
 *       表现为 SystemCoreClock 变成 0、其他全局变量莫名其妙被改写。
 *
 * 所以选 AXI SRAM 中间的一块空地址：0x24008000（128KB 里的第 32KB 处），
 * 前面 32KB 给 .data/.bss（实测 ZI-data 只有 2.5KB，余量很大），
 * 后面也还有 96KB 可用。
 *
 * ⚠️ 以后如果往 AXI SRAM 放大数组，要避开 0x24008000~0x24008013。 */
#define ADC_DMA_BUF_ADDR    0x24008000UL

static volatile uint32_t * const s_dma_buf = (volatile uint32_t *)ADC_DMA_BUF_ADDR;

static bool     s_started;
static uint32_t s_read_cnt;

/* -------------------------------------------------------------------------- */

bool hal_adc_init(void)
{
    uint32_t i;

    /* 先清零缓冲区，避免上电时读到随机值被当成有效电流 */
    for (i = 0U; i < (uint32_t)ADC_IDX_MAX; i++)
    {
        s_dma_buf[i] = 0U;
    }

    /* ---- ADC 自校准（必须做，之前一直漏了）----
     *
     * ⚠️ 这是母线电压读数偏大 3% 的根因之一。
     *
     * STM32H7 的 ADC 上电后内部电容阵列没有校准过，自带几十 mV 量级的
     * 偏移和增益误差。不校准直接转换，读数就不准：
     *   实测 VREF+ = 3.2265V、PA4 = 1.7143V，
     *   但 ADC 读出的码折算回来是 1.7665V —— 高了 52mV（3%）。
     *
     * 两种校准模式：
     *   ADC_CALIB_OFFSET            —— 只校偏移，快（几十 µs）
     *   ADC_CALIB_OFFSET_LINEARITY  —— 偏移 + 线性度，慢一些（约 2ms），
     *                                  能一起修增益误差，正是我们要的
     *
     * 先用线性度校准；若这版 HAL 或芯片状态不支持（返回错误），
     * 退回只校偏移 —— 有总比没有强，剩下的误差交给软件系数补。
     *
     * 时机：必须在 HAL_ADC_Start_DMA 之前，而且此时 TIM1 还没启动
     * （main.c 里 bldc_init 在后面），不会有机会主义的触发来干扰校准。 */
    if (HAL_ADCEx_Calibration_Start(&hadc1, ADC_CALIB_OFFSET_LINEARITY,
                                    ADC_SINGLE_ENDED) != HAL_OK)
    {
        if (HAL_ADCEx_Calibration_Start(&hadc1, ADC_CALIB_OFFSET,
                                        ADC_SINGLE_ENDED) != HAL_OK)
        {
            return false;   /* 连偏移都校不了，ADC 不可信，宁可不上电 */
        }
    }

    /* 启动 ADC 的 DMA 循环搬运
     *
     * 注意：这里用的是规则组的 DMA 句柄 hdma_adc1（CubeMX 在 adc.c 里生成）。
     * 启动后 ADC 每收到一次 TIM1 的 TRGO 就自动转 5 个通道，
     * DMA 把结果依次写进 s_dma_buf[0..4]，全程不需要 CPU 参与。 */
    if (HAL_ADC_Start_DMA(&hadc1, (uint32_t *)s_dma_buf, (uint32_t)ADC_IDX_MAX) != HAL_OK)
    {
        return false;
    }

    s_started  = true;
    s_read_cnt = 0U;

    return true;
}

bool hal_adc_read(uint16_t out[ADC_IDX_MAX])
{
    uint32_t b1[ADC_IDX_MAX];
    uint32_t b2[ADC_IDX_MAX];
    uint32_t i;
    uint32_t tries;
    bool     stable = false;

    if (!s_started || (out == 0))
    {
        return false;
    }

    /* ---- 竞态保护：连续读两次，完全一致才采用 ----
     *
     * 为什么要这样：
     *   DMA 每 100µs（10kHz PWM）重写一遍这 5 个值，而一次 5 通道序列
     *   要 25~37µs（取决于 ADC 时钟和采样时间）。本函数被调用时，
     *   DMA **随时可能正写到一半**。
     *
     *   如果直接读，就会拿到"前 2 个是新周期、后 3 个是旧周期"的混合数据 ——
     *   三相不同源，Clarke 出来的 αβ 是错的。旧工程就是因为这个，
     *   排查了很多天"为什么 ia+ib+ic 不等于零"。
     *
     *   两次读一致说明这期间 DMA 没动（即不处于写入窗口），数据可信。
     *   最多重试 4 次；仍不一致就返回上一次的旧值（宁可慢一帧，
     *   也不要一帧里混两个周期）。 */
    for (tries = 0U; tries < 4U; tries++)
    {
        for (i = 0U; i < (uint32_t)ADC_IDX_MAX; i++)
        {
            b1[i] = s_dma_buf[i] & 0xFFFFUL;    /* 16 位右对齐，取低 16 位 */
        }

        for (i = 0U; i < (uint32_t)ADC_IDX_MAX; i++)
        {
            b2[i] = s_dma_buf[i] & 0xFFFFUL;
        }

        stable = true;

        for (i = 0U; i < (uint32_t)ADC_IDX_MAX; i++)
        {
            if (b1[i] != b2[i])
            {
                stable = false;
                break;
            }
        }

        if (stable)
        {
            break;
        }
    }

    if (!stable)
    {
        return false;       /* 让调用方知道这一帧不可信 */
    }

    for (i = 0U; i < (uint32_t)ADC_IDX_MAX; i++)
    {
        out[i] = (uint16_t)b1[i];
    }

    s_read_cnt++;

    return true;
}

uint32_t hal_adc_full_scale(void)
{
    /* 本工程用 16 位分辨率，满量程 65535 */
    return 65535UL;
}

uint32_t hal_adc_read_count(void)
{
    return s_read_cnt;
}
