/**
  ******************************************************************************
  * @file    meas.c
  * @brief   物理量换算实现
  *
  * 所有系数都来自旧工程对这块板子的实测标定，不是照抄数据手册。
  * 改动任何一个都要重新用万用表核对。
  ******************************************************************************
  */
#include "alg_meas.h"
#include "main.h"       /* HAL_Delay */
#include <math.h>

/* -------------------------------------------------------------------------- */
/* 硬件系数（实测标定值，改动需重新核对）                                      */
/* -------------------------------------------------------------------------- */

/* 三相低侧分流电阻：0.5 mΩ */
#define SHUNT_MOHM          0.5f

/* DRV8323H 电流运放增益：GAIN 引脚悬空 = 20 V/V */
#define CSA_GAIN            20.0f

/* 母线分压比：(100k + 8.2k) / 8.2k = 13.195（理论值） */
#define VBUS_DIV            13.195f

/* 母线电压微调系数（默认 1.0，一般不需要动）
 *
 * 有了正确的 VREF 之后母线读数已经准了（误差 <0.3%）。
 * 这个系数只用于以后想再抠那零点几个百分点时用。
 * 标定：VBUS_CAL = 万用表读数 / 固件读数。 */
#define VBUS_CAL            1.0f

/* ADC 参考电压（mV）—— 逐板实测值
 *
 * ⚠️ 2026-12-31 实测：**3226.5 mV**（万用表量 VREF+ 引脚）
 *
 * 之前写 3280，是拿旧板（111）用另一套方法反推的，本板不对。
 * 差 53.5mV = 1.65%，单独造成母线读数偏高约 0.39V。
 *
 * 标定方法：万用表量 VREF+ 引脚（或 VDDA），读数直接填这里。
 *
 * 注意：这个值只修"参考电压"，不修 ADC 自身的偏移/增益误差 ——
 * 那部分由 hal_adc_init() 里的 ADC 自校准负责。
 * 两者是独立的，缺一个都会偏。 */
#define ADC_VREF_MV         3226.5f

/* NTC：10k 上拉到 3.3V，10k NTC 下地；B 值取物料描述的 3987K
 * （型号写 3950，以实际物料参数为准，否则温度会差 2~3℃） */
#define NTC_PULL_KOHM       10.0f
#define NTC_R25_KOHM        10.0f
#define NTC_B               3987.0f
#define NTC_T25_K            298.15f

/* -------------------------------------------------------------------------- */
/* 内部状态                                                                    */
/* -------------------------------------------------------------------------- */

/* 各通道零点（ADC 原始值）。
 *
 * 校准时机：DRV 未使能、电机静止、母线稳定。
 * 温度漂移后要重校（运放失调温漂在几 mV 量级，折算成电流是几百 mA）。 */
static uint16_t s_zero[ADC_IDX_MAX];
static bool     s_zero_valid;

/* 是否用 Ib+Ic 推算 Ia（默认开，原因见 meas_set_ia_from_bc 的说明） */
static bool     s_ia_from_bc = true;

static meas_t   s_last;

/* -------------------------------------------------------------------------- */
/* 换算                                                                        */
/* -------------------------------------------------------------------------- */

/* 电流满量程（A）
 *
 *   运放输入端的最大电压 = VREF
 *   对应的分流电阻电流 = VREF / (GAIN × SHUNT)
 *   代入 3.28V / (20 × 0.0005Ω) = 328 A
 *
 * 所以 1 LSB = 328A / 65535 ≈ 5.0 mA。
 * 注意满量程 328A 远大于实际工作电流（几十安），
 * 好处是分辨率够（5mA/LSB），坏处是零点漂移的影响被放大 —— 必须校准。 */
static int32_t current_ma_from_raw(uint16_t raw, adc_idx_t idx)
{
    int32_t v;
    int32_t zero;

    zero = (s_zero_valid) ? (int32_t)s_zero[idx] : 32768;   /* 未校准时按中点算 */

    v = (int32_t)raw - zero;

    /* ⚠️ 必须用 64 位中间量，否则会整数溢出。
     *
     * 满量程换算：mA = v × 328000 / 65535
     *
     * 当 raw 偏离零点很远时（比如 DRV 没使能、CSA 输出无效电平 8063，
     * 或者零点标错），v 可以到 ±25000，此时
     *     v × 328000 ≈ ±8.2e9
     * **远远超过 int32_t 的 ±2.1e9** —— 溢出后的结果毫无意义。
     *
     * 本次实际踩到：raw=8063 时算出来是 +1038mA，而真值是 -123650mA，
     * 差了两个数量级，导致所有电流判断（过流、FOC 反馈）全部失效。
     *
     * 用 int64_t 做乘除，最后再钳到 int32_t 范围。 */
    {
        int64_t mA = ((int64_t)v * 328000) / 65535;

        if (mA > 2147483000LL) { mA = 2147483000LL; }
        if (mA < -2147483000LL) { mA = -2147483000LL; }

        return (int32_t)mA;
    }
}

static int32_t vbus_mv_from_raw(uint16_t raw)
{
    /* 分压点电压 = raw/65535 × VREF，母线电压 = 分压点 × DIV
     *
     * 再乘 VBUS_CAL：这是逐板实测修正系数（见定义处的说明）。
     * 不加它，本板读数会偏大 5%（23.7V vs 实测 22.567V）。 */
    return (int32_t)(((float)raw * ADC_VREF_MV * VBUS_DIV * VBUS_CAL) / 65535.0f);
}

static int32_t ntc_temp_dc_from_raw(uint16_t raw)
{
    /* 板温用 0.1℃ 为单位（253 = 25.3℃）。
     * 返回 -400 表示读数无效。 */
    float r_ntc;
    float inv_t;
    float temp_c;

    if ((raw == 0U) || (raw >= 65535U))
    {
        return -400;
    }

    /* 分压：上拉 PULL 接 VREF，NTC 下地，ADC 取中点
     *   raw/FS = R_ntc / (PULL + R_ntc)
     *   ⇒ R_ntc = PULL × raw / (FS - raw) */
    r_ntc = (NTC_PULL_KOHM * (float)raw) / (65535.0f - (float)raw);

    if (r_ntc <= 0.0f)
    {
        return -400;
    }

    /* B 值公式：1/T = 1/T25 + ln(R/R25)/B */
    inv_t = (1.0f / NTC_T25_K) + (logf(r_ntc / NTC_R25_KOHM) / NTC_B);

    if (inv_t <= 0.0f)
    {
        return -400;
    }

    temp_c = (1.0f / inv_t) - 273.15f;

    /* 合理性检查：-40~150℃ 之外当作无效 */
    if ((temp_c < -40.0f) || (temp_c > 150.0f))
    {
        return -400;
    }

    return (int32_t)(temp_c * 10.0f);
}

/* -------------------------------------------------------------------------- */
/* 对外接口                                                                    */
/* -------------------------------------------------------------------------- */

bool meas_init(void)
{
    s_zero_valid = false;
    s_last.ok    = false;

    /* 开机时 DRV 还没使能，CSA 输出是无效电平，这里标出来的零点不可用。
     * 真正的零点必须在"DRV 使能 + PWM 不输出"时标定（meas_zero_calibrate）。
     * 这里只把 DMA 跑起来、确认 ADC 有数据，不做零点。 */
    HAL_Delay(5U);

    return true;
}

bool meas_zero_calibrate(void)
{
    uint16_t raw[ADC_IDX_MAX];
    uint32_t sum[ADC_IDX_MAX] = {0};
    uint32_t i;
    uint32_t n = 0U;        /* 有效帧数 */
    uint32_t k;
    uint32_t zero_frames = 0U;

    /* ⚠️ 先等几毫秒，让 ADC 真正开始转换。
     *
     * 本函数紧跟在 HAL_TIM_PWM_Start() 后面调用，而 TIM1 要等计数器
     * 跑到第一个更新事件才会发出 TRGO，ADC 收到 TRGO 才转换、DMA 才搬数据。
     * 如果不等待，读到的全是 DMA 缓冲区的初值 0 —— 而且"读两次一致"
     * 的竞态校验照样通过（0 和 0 一致），于是零被当成真值校准进去了，
     * 表现为三相电流全都不是 0（本次实际踩到：s_zero 全 0，
     * ia 读成 -21A）。 */
    HAL_Delay(5U);

    /* 连续采 64 帧取平均作为零点。
     *
     * 每帧之间要等 —— 一帧 ADC 序列约 22µs，但 DMA 每个 PWM 周期
     * （40µs @25kHz）才更新一次缓冲。连续不停地读，64 次会在几百微秒内
     * 跑完，实际只覆盖几个新周期，平均没有意义。所以每帧隔 2ms，
     * 共约 128ms，校准一次的开机延迟可以接受。
     *
     * 为什么要多帧平均：单次采样噪声约 ±150 LSB（约 750mA），
     * 64 帧平均后降到 ±19 LSB（约 95mA），零点才够准。 */
    for (k = 0U; k < 64U; k++)
    {
        if (!hal_adc_read(raw))
        {
            HAL_Delay(2U);
            continue;       /* 这一帧 DMA 竞态没过，跳过 */
        }

        /* 三个电流通道全为 0 说明 ADC 还没真正开始转换（缓冲区初值） */
        if ((raw[ADC_IDX_IA] == 0U) && (raw[ADC_IDX_IB] == 0U) && (raw[ADC_IDX_IC] == 0U))
        {
            zero_frames++;
            HAL_Delay(2U);
            continue;
        }

        for (i = 0U; i < (uint32_t)ADC_IDX_MAX; i++)
        {
            sum[i] += raw[i];
        }

        n++;

        HAL_Delay(2U);
    }

    if (n < 8U)
    {
        /* 有效帧太少：ADC 没启动、TIM1 没跑（没 TRGO）、或者触发源配错 */
        return false;
    }

    for (i = 0U; i < (uint32_t)ADC_IDX_MAX; i++)
    {
        s_zero[i] = (uint16_t)(sum[i] / n);
    }

    s_zero_valid = true;

    (void)zero_frames;      /* 诊断用，正常应该在个位数 */

    return true;
}

bool meas_zero_valid(void)
{
    return s_zero_valid;
}

bool meas_update(meas_t *out)
{
    uint16_t raw[ADC_IDX_MAX];
    meas_t   m;

    if (!hal_adc_read(raw))
    {
        /* DMA 竞态没过：保持上一次结果，标记不可信 */
        if (out != 0)
        {
            *out = s_last;
            out->ok = false;
        }

        return false;
    }

    m.raw[ADC_IDX_IA]   = raw[ADC_IDX_IA];
    m.raw[ADC_IDX_IB]   = raw[ADC_IDX_IB];
    m.raw[ADC_IDX_IC]   = raw[ADC_IDX_IC];
    m.raw[ADC_IDX_VBUS] = raw[ADC_IDX_VBUS];
    m.raw[ADC_IDX_NTC]  = raw[ADC_IDX_NTC];

    m.ia_ma   = current_ma_from_raw(raw[ADC_IDX_IA],   ADC_IDX_IA);
    m.ib_ma   = current_ma_from_raw(raw[ADC_IDX_IB],   ADC_IDX_IB);
    m.ic_ma   = current_ma_from_raw(raw[ADC_IDX_IC],   ADC_IDX_IC);
    m.vbus_mv = vbus_mv_from_raw(raw[ADC_IDX_VBUS]);
    m.temp_dc = ntc_temp_dc_from_raw(raw[ADC_IDX_NTC]);

    /* IA 通道（PC0/ch10）有硬件漏电缺陷，实测偏置约 -4.6A 且随温度漂移，
     * 零点校准消不掉。改用基尔霍夫定律从 Ib+Ic 推算：
     * 星形接法下 ia + ib + ic = 0，所以 ia = -(ib + ic)。
     * 详见 meas_set_ia_from_bc 的说明。 */
    if (s_ia_from_bc)
    {
        m.ia_ma = -(m.ib_ma + m.ic_ma);
    }

    m.ok = true;

    s_last = m;

    if (out != 0)
    {
        *out = m;
    }

    return true;
}

const meas_t *meas_last(void)
{
    return &s_last;
}

int32_t meas_current_ma(uint16_t raw, adc_idx_t idx)
{
    if ((uint32_t)idx >= (uint32_t)ADC_IDX_MAX)
    {
        return 0;
    }

    return current_ma_from_raw(raw, idx);
}

void meas_set_ia_from_bc(bool enable)
{
    s_ia_from_bc = enable;
}
