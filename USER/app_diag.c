/**
  ******************************************************************************
  * @file    bldc_diag.c
  * @brief   诊断功能：波形记录、转矩统计、霍尔间隔记录
  *
  * 从 bldc_svc.c 拆出来（2027-01-01 重构，纯搬移，逻辑零改动）。
  *
  * 为什么拆这些：它们都是"只读状态、自成一体"的功能 ——
  * 变量只被自己用，采样点由外部喂数据进来。
  * 跟控制逻辑的耦合只有两处入口：
  *   bldc_diag_wave_sample()      ← 10kHz 节拍里每拍调一次
  *   bldc_diag_hall_dt_record()   ← 霍尔边沿处理里调一次
  * 所以搬走后 bldc_svc.c 那边只要保留这两个调用即可。
  ******************************************************************************
  */

#include "app_bldc.h"
#include "hal_adc.h"
#include "alg_meas.h"
#include "bsp_board.h"
/* ========================================================================== */
/* 波形记录（示波器模式）                                                       */
/* ========================================================================== */
/* 为什么需要这个：
 *   串口实时传三相电流波形做不到 —— 3600rpm 时电频率 420Hz，
 *   要看清正弦波至少 10 倍采样率（4kHz+），115200 波特率撑不住。
 *
 * 做法：在 25kHz 的电流环里按拍记录 256 点（10.24ms），
 * 然后由 !WB 命令分块读走。420Hz 时这 10.24ms 覆盖 4.3 个电周期，
 * 足够看出波形形状、相位关系和三相对称性。
 *
 * 缓冲：256 × 3 × 2 字节 = 1536 字节。 */
#define FOC_WAVE_LEN    128U

static int16_t  s_wave_a[FOC_WAVE_LEN];
static int16_t  s_wave_b[FOC_WAVE_LEN];
static int16_t  s_wave_c[FOC_WAVE_LEN];
static volatile uint16_t s_wave_idx;
static volatile bool     s_wave_rec;    /* true = 正在记录 */
static uint32_t          s_wave_start_ms;

/* 累加器：每 4 个原始采样平均成一个记录点
 *
 * ⚠️ 为什么必须平均：
 *
 *   实测 CSA + ADC 的噪声峰峰约 2~3A（375~600 LSB），而且这个噪声
 *   **不随电流大小变化** —— 用 !VEC 给 2‰/5‰/8‰/12‰ 四种幅值，
 *   纹波始终 1.5~3A。说明它不是开关耦合，是模拟通道本身的噪声。
 *
 *   对电流环影响不大（PI 有低通特性，转速一直稳在 0.2%），
 *   但画波形时这些毛刺会把正弦淹掉：1500rpm 时实测峰值读到 32.8A，
 *   而实际只有 3A 左右。
 *
 *   4 点平均把噪声降到 1/2，同时把记录密度降到每 160µs 一点：
 *   195Hz 电频率下 32 点/周期，足够看清正弦形状。 */
#define FOC_WAVE_AVG    4U

static int32_t  s_wave_acc_a;
static int32_t  s_wave_acc_b;
static int32_t  s_wave_acc_c;
static uint8_t  s_wave_acc_n;

/* 记录超时：正常 256 点只要 10.24ms，给 300ms 足够。
 *
 * ⚠️ 没有这个超时会卡死：记录代码在 bldc_foc_step 里，
 *    而那个函数只在 FOC 运行时才被 25kHz 中断调用。
 *    电机静止时发 !WAVE，s_wave_rec 永远为 true、idx 永远是 0，
 *    之后每次 !WAVE 都返回 BUSY，功能彻底不可用。
 *    实测踩到：静止时 WAVE → WLEN 返回 len=0,busy=1，卡住。 */
#define FOC_WAVE_TIMEOUT_MS   300U

/* ---- 霍尔边沿间隔记录（诊断转矩脉动用）----
 *
 * 为什么不用电流波形诊断：波形里有 2~3A 的模拟噪声，零交叉检测会误判，
 * 采样点数又少（一个电周期只有 30 点），做不出可靠的频谱。
 *
 * 霍尔信号是干净的方波，边沿间隔直接反映转速的瞬时值。
 * 如果存在与电角度同步的转矩脉动，转速会在每个扇区里快慢交替，
 * 边沿间隔序列就会呈现周期性起伏 —— 而且能直接读出幅度。
 *
 * 记录 36 个间隔（= 6 个电周期），足够看出周期性。 */
#define HALL_DT_LEN     36U

static uint16_t s_hall_dt[HALL_DT_LEN];
static uint8_t  s_hall_dt_step[HALL_DT_LEN];    /* 该间隔结束时所处的扇区（=上一个扇区）*/
static uint8_t  s_prev_hall_step;               /* 上一个扇区号，用于归类 */
static volatile uint8_t  s_hall_dt_idx;
static volatile bool     s_hall_dt_rec;
static uint32_t          s_hall_dt_start_ms;

#define HALL_DT_TIMEOUT_MS    800U

/* ---- 按电角度分桶统计 iq（转矩脉动前馈的标定用）----
 *
 * 为什么 !TBQ 不够：
 *   !TBQ 按"霍尔扇区"分组，只有 6 个桶，看到的是扇区**平均**转矩。
 *   它证明各扇区之间存在差异（1 倍频），但看不到扇区**内部**的变化。
 *   6 倍频脉动（每 60° 一次）在扇区平均里会被抹平。
 *
 * 做法：把 0~360° 分成 60 个桶（每桶 6°），在 25kHz 中断里按当前 θ
 * 把 iq 累加到对应桶。攒够样本后每桶求平均，就得到 iq(θ) 曲线。
 *
 * 采样密度：1200rpm 时电频率 140Hz，每 6° 停留约 119µs ≈ 3 个 PWM 周期。
 * 攒 100 个电周期（约 0.7 秒）就有每桶约 300 个样本，噪声降 17 倍。
 *
 * 得到 iq(θ) 之后，前馈补偿量 = -(iq(θ) - mean(iq))，
 * 叠加到 iq_ref 上就能抵消转矩脉动。
 *
 * 内存：60 × (4 + 2) = 360 字节。 */

static int32_t  s_tq_sum[TQ_BUCKETS];
static int32_t  s_tq_sum_id[TQ_BUCKETS];   /* 同时统计 id：用来判断脉动是'转矩需求'还是'角度误差投影' */
static uint16_t s_tq_cnt[TQ_BUCKETS];
static volatile uint32_t s_tq_total;
static volatile bool     s_tq_rec;

void bldc_tq_stat_start(void)
{
    uint8_t i;

    for (i = 0U; i < TQ_BUCKETS; i++)
    {
        s_tq_sum[i]    = 0;
        s_tq_sum_id[i] = 0;
        s_tq_cnt[i]    = 0U;
    }

    s_tq_total = 0U;
    s_tq_rec   = true;
}

void bldc_tq_stat_stop(void)
{
    s_tq_rec = false;
}

bool bldc_tq_stat_busy(void)     { return s_tq_rec; }
uint32_t bldc_tq_stat_total(void){ return s_tq_total; }

/* 读一个桶的平均 iq 和样本数。返回 false 表示索引越界或该桶无样本。 */
bool bldc_tq_stat_get(uint8_t idx, int32_t *avg, uint16_t *cnt)
{
    if (idx >= TQ_BUCKETS)
    {
        return false;
    }

    *cnt = s_tq_cnt[idx];
    *avg = (s_tq_cnt[idx] > 0U) ? (s_tq_sum[idx] / (int32_t)s_tq_cnt[idx]) : 0;

    return (s_tq_cnt[idx] > 0U);
}

/* 同上，返回 id 均值 */
bool bldc_tq_stat_get_id(uint8_t idx, int32_t *avg, uint16_t *cnt)
{
    if (idx >= TQ_BUCKETS)
    {
        return false;
    }

    *cnt = s_tq_cnt[idx];
    *avg = (s_tq_cnt[idx] > 0U) ? (s_tq_sum_id[idx] / (int32_t)s_tq_cnt[idx]) : 0;

    return (s_tq_cnt[idx] > 0U);
}

/* 在 25kHz 中断里调用：按当前电角度把 iq 累加到 6° 的桶里 */
void bldc_tq_stat_sample(float theta_deg, float iq_ma, float id_ma)
{
    uint8_t b;
    int32_t v;

    if (!s_tq_rec)
    {
        return;
    }

    /* θ 归一化到 0~360，映射到桶号 */
    while (theta_deg >= 360.0f) { theta_deg -= 360.0f; }
    while (theta_deg < 0.0f)    { theta_deg += 360.0f; }

    b = (uint8_t)(theta_deg * (float)TQ_BUCKETS / 360.0f);
    if (b >= TQ_BUCKETS)
    {
        b = TQ_BUCKETS - 1U;
    }

    v = (int32_t)iq_ma;
    if (v >  200000) { v =  200000; }
    if (v < -200000) { v = -200000; }

    s_tq_sum[b] += v;

    v = (int32_t)id_ma;
    if (v >  200000) { v =  200000; }
    if (v < -200000) { v = -200000; }
    s_tq_sum_id[b] += v;

    if (s_tq_cnt[b] < 65535U)
    {
        ++s_tq_cnt[b];
    }

    ++s_tq_total;

    /* 样本够了自动停，避免一直占用中断时间 */
    if (s_tq_total >= 400000UL)
    {
        s_tq_rec = false;
    }
}
/* ---- 转矩脉动前馈补偿 ----
 *
 * 思路：!TQP 标定出的 iq(θ) 曲线说明"某些角度需要更多电流才能维持转速"。
 * 转速环的带宽只有几赫兹，追不上 1050Hz 的 6 倍频脉动，所以那些角度
 * 转速会掉一点点 —— 听起来就是舌声。
 *
 * 前馈：按 θ 查表，提前把电流加进去，转速就不用掉了。
 *
 * 补偿量 = gain × comp[θ]，comp 由标定数据填入：
 *   comp[i] = iq[θ] - mean(iq)
 * 即"该角度比平均多需要多少电流"。
 *
 * gain 从 1.0 开始试。如果过补偿（脉动反向变大），把 gain 减小；
 * 如果补偿不足，加大。这和"角度自校正"不同 —— 补偿表是固定的前馈，
 * 不构成闭环，不会像上次那样正反馈发散。
 *
 * 查表用线性插值（60 点，每 6° 一个），避免台阶。 */
static float s_tq_comp[TQ_COMP_LEN];
static float s_tq_comp_gain = 1.0f;
static volatile bool s_tq_comp_on;

void bldc_tq_comp_set(uint8_t idx, float ma)
{
    if (idx < TQ_COMP_LEN)
    {
        s_tq_comp[idx] = ma;
    }
}

void bldc_tq_comp_gain(float g)
{
    if (g < 0.0f)  { g = 0.0f; }
    if (g > 3.0f)  { g = 3.0f; }

    s_tq_comp_gain = g;
}

void bldc_tq_comp_enable(bool on)
{
    s_tq_comp_on = on;
}

void bldc_tq_comp_clear(void)
{
    uint8_t i;

    for (i = 0U; i < TQ_COMP_LEN; i++)
    {
        s_tq_comp[i] = 0.0f;
    }
}

bool  bldc_tq_comp_is_on(void)     { return s_tq_comp_on; }
float bldc_tq_comp_gain_get(void)  { return s_tq_comp_gain; }

/* 按角度查补偿量（线性插值）。返回 mA。 */
float bldc_tq_comp_ma(float theta_deg)
{
    float pos;
    float frac;
    int   i0;
    int   i1;

    if (!s_tq_comp_on)
    {
        return 0.0f;
    }

    while (theta_deg >= 360.0f) { theta_deg -= 360.0f; }
    while (theta_deg < 0.0f)    { theta_deg += 360.0f; }

    pos = theta_deg * (float)TQ_COMP_LEN / 360.0f;

    i0 = (int)pos;
    if (i0 >= (int)TQ_COMP_LEN) { i0 = (int)TQ_COMP_LEN - 1; }

    frac = pos - (float)i0;

    i1 = i0 + 1;
    if (i1 >= (int)TQ_COMP_LEN) { i1 = 0; }

    return ((s_tq_comp[i0] * (1.0f - frac)) + (s_tq_comp[i1] * frac))
           * s_tq_comp_gain;
}

/* ---- 按扇区统计转矩电流（诊断 1 倍频脉动）----
 *
 * 1 倍频脉动的典型来源是"某个扇区的角度中心偏得比别人多"：
 * 在那个扇区里，iq 被错分一部分到 id 上，产生转矩缺口 → 每转一圈跌一次。
 *
 * 做法：在 1ms 节拍里记录 (当前扇区, iq 实测值)，攒够样本后按扇区求平均。
 * 如果 6 个扇区的平均值差异明显（>2%），说明存在扇区级的转矩不均，
 * 可以通过修正该扇区的中心角/宽度来补偿。
 *
 * 为什么用 iq 而不是转速：转速被机械惯性滤过，看不出扇区级细节；
 * iq 是电流环的实际输出，直接反映转矩需求。
 *
 * 采样率 1ms，720 个样本 = 720ms，每个扇区约 120 个样本，
 * 平均后噪声从 ±500mA 降到 ±46mA，足够分辨 2% 的差异。 */
#define TBQ_LEN        720U

static int16_t  s_tbq_iq[TBQ_LEN];
static int16_t  s_tbq_id[TBQ_LEN];   /* 同时记 id，用来判断角度偏差方向 */
static uint8_t  s_tbq_step[TBQ_LEN];
static volatile uint16_t s_tbq_idx;
static volatile bool     s_tbq_rec;

bool bldc_tbq_start(void)
{
    if (s_tbq_rec)
    {
        return false;
    }

    s_tbq_idx = 0U;
    s_tbq_rec = true;

    return true;
}

bool bldc_tbq_busy(void)  { return s_tbq_rec; }
uint16_t bldc_tbq_len(void) { return s_tbq_idx; }

/* 按扇区汇总：返回每个扇区的 iq 平均值（mA），0 表示该扇区无样本 */
void bldc_tbq_avg(int32_t out[7], uint16_t cnt[7])
{
    int32_t  sum[7] = {0};
    uint16_t n[7]   = {0};
    uint8_t  i;

    for (i = 0U; i < 7U; i++)
    {
        out[i] = 0;
        cnt[i] = 0U;
    }

    for (i = 1U; i <= 6U; i++)
    {
        uint16_t k;

        for (k = 0U; k < s_tbq_idx; k++)
        {
            if (s_tbq_step[k] == i)
            {
                sum[i] += s_tbq_iq[k];
                ++n[i];
            }
        }

        cnt[i] = n[i];

        if (n[i] > 0U)
        {
            out[i] = sum[i] / (int32_t)n[i];
        }
    }
}

/* 同上，但返回 id 均值。id 的符号/大小直接反映该扇区的角度偏差：
 *   id > 0 → 角度偏"超前"（d 轴分量被错分进来）
 *   id < 0 → 角度偏"滞后"
 * 用 atan2(id, iq) 就能算出偏差角度，作为补偿量。 */
void bldc_tbq_avg_id(int32_t out[7], uint16_t cnt[7])
{
    int32_t  sum[7] = {0};
    uint16_t n[7]   = {0};
    uint8_t  i;

    for (i = 0U; i < 7U; i++)
    {
        out[i] = 0;
        cnt[i] = 0U;
    }

    for (i = 1U; i <= 6U; i++)
    {
        uint16_t k;

        for (k = 0U; k < s_tbq_idx; k++)
        {
            if (s_tbq_step[k] == i)
            {
                sum[i] += s_tbq_id[k];
                ++n[i];
            }
        }

        cnt[i] = n[i];

        if (n[i] > 0U)
        {
            out[i] = sum[i] / (int32_t)n[i];
        }
    }
}

bool bldc_hall_dt_start(void)
{
    if (s_hall_dt_rec)
    {
        return false;
    }

    s_hall_dt_idx      = 0U;
    s_hall_dt_start_ms = bsp_time_ms();
    s_hall_dt_rec      = true;

    return true;
}

bool bldc_hall_dt_busy(void)
{
    return s_hall_dt_rec;
}

uint8_t bldc_hall_dt_len(void)
{
    return s_hall_dt_idx;
}

/* 读第 idx 个间隔（µs）。超范围返回 0。 */
uint16_t bldc_hall_dt_get(uint8_t idx)
{
    if (idx >= s_hall_dt_idx)
    {
        return 0U;
    }

    return s_hall_dt[idx];
}

/* 该间隔对应的扇区号（1~6）*/
uint8_t bldc_hall_dt_step_get(uint8_t idx)
{
    if (idx >= s_hall_dt_idx)
    {
        return 0U;
    }

    return s_hall_dt_step[idx];
}

/* 开始记录。返回 false 表示上一次还没读完（避免覆盖）。 */
bool bldc_wave_start(void)
{
    /* 上一次的 busy 可能已经超时，先清掉 */
    if (s_wave_rec && ((bsp_time_ms() - s_wave_start_ms) >= FOC_WAVE_TIMEOUT_MS))
    {
        s_wave_rec = false;
    }

    if (s_wave_rec)
    {
        return false;
    }

    s_wave_idx      = 0U;
    s_wave_start_ms = bsp_time_ms();
    s_wave_rec      = true;

    return true;
}

/* 是否还在记录中（带超时判断） */
bool bldc_wave_busy(void)
{
    if (s_wave_rec && ((bsp_time_ms() - s_wave_start_ms) >= FOC_WAVE_TIMEOUT_MS))
    {
        s_wave_rec = false;
    }

    return s_wave_rec;
}

/* 已经记录的点数 */
uint16_t bldc_wave_len(void)
{
    return s_wave_idx;
}

/* 读一个点。idx 超范围时返回 false。
 * 电流单位 mA，正好是 int16 的范围（±32A）。 */
bool bldc_wave_get(uint16_t idx, int16_t *a, int16_t *b, int16_t *c)
{
    if (idx >= s_wave_idx)
    {
        return false;
    }

    *a = s_wave_a[idx];
    *b = s_wave_b[idx];
    *c = s_wave_c[idx];

    return true;
}
/* ========================================================================== */
/* 霍尔间隔记录（给 bldc_svc.c 的边沿处理调用）                                  */
/* ========================================================================== */
/* 原来这段代码内联在 bldc_hall_tick_10k 里，直接写 s_hall_dt[]。
 * 搬到本文件后改成调用这个接口，行为完全一样。 */
void bldc_diag_hall_dt_record(uint32_t dt_us, uint8_t prev_step)
{
    if (s_hall_dt_rec && (s_hall_dt_idx < HALL_DT_LEN))
    {
        s_hall_dt[s_hall_dt_idx]      = (uint16_t)((dt_us > 65535U) ? 65535U : dt_us);
        s_hall_dt_step[s_hall_dt_idx] = prev_step;      /* 刚刚结束的那个扇区 */
        ++s_hall_dt_idx;

        if (s_hall_dt_idx >= HALL_DT_LEN)
        {
            s_hall_dt_rec = false;
        }
    }
}

/* ========================================================================== */
/* 波形采样（给 bldc_svc.c 的 10kHz 节拍调用）                                   */
/* ========================================================================== */

void bldc_diag_wave_sample(void)
{
    uint16_t raw[ADC_IDX_MAX];
    float ia;
    float ib;
    float ic;
    int32_t v;

    /* 自己判断要不要记 —— 原来这段判断在 bldc_svc.c 的 10kHz 节拍里，
     * 搬过来后调用方只需无条件调用一次即可。 */
    if (!s_wave_rec || (s_wave_idx >= FOC_WAVE_LEN))
    {
        return;
    }

    if (!hal_adc_read(raw))
    {
        return;
    }

    ib = (float)meas_current_ma(raw[ADC_IDX_IB], ADC_IDX_IB);
    ic = (float)meas_current_ma(raw[ADC_IDX_IC], ADC_IDX_IC);
    ia = -(ib + ic);        /* IA 通道硬件漏电，用基尔霍夫推算（同 bldc_foc_step）*/

    /* 钳位到 int16 —— 三相和恒为 0 的约束下，某一相可能算到 ±40A 以上，
     * 超出 int16 范围会溢出成反号的大数（实测出现过 -65536 的和值）。 */
    v = (int32_t)ia;
    if (v >  32767) { v =  32767; }
    if (v < -32768) { v = -32768; }
    s_wave_acc_a += v;

    v = (int32_t)ib;
    if (v >  32767) { v =  32767; }
    if (v < -32768) { v = -32768; }
    s_wave_acc_b += v;

    v = (int32_t)ic;
    if (v >  32767) { v =  32767; }
    if (v < -32768) { v = -32768; }
    s_wave_acc_c += v;

    /* 攒够 4 个取平均，才写入一个记录点 */
    if (++s_wave_acc_n >= FOC_WAVE_AVG)
    {
        s_wave_a[s_wave_idx] = (int16_t)(s_wave_acc_a / (int32_t)FOC_WAVE_AVG);
        s_wave_b[s_wave_idx] = (int16_t)(s_wave_acc_b / (int32_t)FOC_WAVE_AVG);
        s_wave_c[s_wave_idx] = (int16_t)(s_wave_acc_c / (int32_t)FOC_WAVE_AVG);

        s_wave_acc_a = 0;
        s_wave_acc_b = 0;
        s_wave_acc_c = 0;
        s_wave_acc_n = 0U;

        ++s_wave_idx;

        /* 记满自动停（原来这段判断也在 bldc_svc.c 里）*/
        if (s_wave_idx >= FOC_WAVE_LEN)
        {
            s_wave_rec = false;
        }
    }
}

/* ========================================================================== */
/* 按扇区统计（!TBQ）：给 1ms 节拍调用                                      */
/* ========================================================================== */
/* 原来这段内联在 bldc_svc.c 的 1ms 节拍里，直接写 s_tbq_* 数组。
 * 搬到本文件后改成接口调用，行为完全一样。 */
void bldc_diag_tbq_sample(float iq_ma, float id_ma, uint8_t hall_step)
{
    int32_t v;

    if (!s_tbq_rec || (s_tbq_idx >= TBQ_LEN))
    {
        return;
    }

    if ((hall_step < 1U) || (hall_step > 6U))
    {
        return;
    }

    v = (int32_t)iq_ma;
    if (v >  32767) { v =  32767; }
    if (v < -32768) { v = -32768; }

    s_tbq_step[s_tbq_idx] = hall_step;
    s_tbq_iq[s_tbq_idx]   = (int16_t)v;

    v = (int32_t)id_ma;
    if (v >  32767) { v =  32767; }
    if (v < -32768) { v = -32768; }

    s_tbq_id[s_tbq_idx]   = (int16_t)v;

    ++s_tbq_idx;

    if (s_tbq_idx >= TBQ_LEN)
    {
        s_tbq_rec = false;
    }
}
