/**
  ******************************************************************************
  * @file    bldc_svc.c
  * @brief   无刷电机六步换相状态机
  ******************************************************************************
  */
#include "bldc_svc.h"
#include "hal_motor_pwm.h"
#include "hal_hall.h"
#include "hal_adc.h"
#include "meas.h"
#include "bsp_board.h"
#include "foc.h"
#include "main.h"
#include "param.h"
#include <string.h>

/* -------------------------------------------------------------------------- */
/* 六步换相表                                                                  */
/* -------------------------------------------------------------------------- */
/* 每一步给三相各指定一种状态：PWM（上管斩波）/ LOW（下管常通接地）/ OFF（悬空）。
 *
 * 三相的组合规律：每一步都是"一相接正、一相接地、一相悬空"，
 * 悬空那一相用来测反电动势过零（六步换相能工作就靠它）。
 *
 * 这张表来自旧工程实测验证过的配置，**不要凭教科书重排相序** ——
 * 本板的相线接法和霍尔装法都和常见开发板不同（霍尔表是"反序"的那套），
 * 表配错了表现为电机原地抖动、电流三相严重不平衡。 */
typedef struct
{
    mpwm_mode_t u;
    mpwm_mode_t v;
    mpwm_mode_t w;
} bldc_step_pattern_t;

static const bldc_step_pattern_t s_pattern[7] =
{
    { MPWM_OFF, MPWM_OFF, MPWM_OFF },   /* [0] 占位，step 从 1 开始 */
    { MPWM_PWM, MPWM_LOW, MPWM_OFF },   /* [1] U+ V- W悬空 */
    { MPWM_PWM, MPWM_OFF, MPWM_LOW },   /* [2] U+ W- V悬空 */
    { MPWM_OFF, MPWM_PWM, MPWM_LOW },   /* [3] V+ W- U悬空 */
    { MPWM_LOW, MPWM_PWM, MPWM_OFF },   /* [4] V+ U- W悬空 */
    { MPWM_LOW, MPWM_OFF, MPWM_PWM },   /* [5] W+ U- V悬空 */
    { MPWM_OFF, MPWM_LOW, MPWM_PWM },   /* [6] W+ V- U悬空 */
};

/* 对齐时间：把转子拉到固定位置。
 * 400ms 够转子停稳；太短转换不到位，太长只是白等。 */
#define BLDC_ALIGN_MS       400U

/* 对齐用的占空比上限（万份比）。
 * 2000 = 20%，但 bldc_start() 会取传入 duty 和这个值里较小的一个 ——
 * 对齐电流不能太大，否则低阻电机（本板 R≈0.04Ω）一下就过流。 */
/* 对齐占空比上限。
 *
 * ⚠️ 从 1500（15%）压到 150（1.5%）。
 *
 * 原值 15% 对本电机（0.013Ω）是 3.6V 线电压 ≈ 277A —— 一次对齐就能烧板。
 * 1.5% 约 18A，足够把转子拉到位，又不会过流。 */
#define BLDC_ALIGN_DUTY_MAX 150U

/* ---- 开环启动参数 ----
 *
 * 为什么必须有这一阶段：
 *   对齐把转子拉到死点后，霍尔不再变化。而闭环换相是"霍尔变了才换"，
 *   于是永远等不到换相、矢量一直顶着转子 —— 电机静止不动（实测 comm 恒为 0）。
 *
 *   六步换相的标准启动流程是先用固定频率强制推进换相步（I/f 开环），
 *   让转子先转起来、霍尔开始产生边沿，再切到闭环。
 *
 * 频率换算（每步 60° 电角度，6 步一个电周期）：
 *   20ms/步 → 120ms/电周期 → 8.3 Hz 电频率
 *    8ms/步 →  48ms/电周期 → 20.8 Hz 电频率
 *
 * ⚠️ 加速不能太快：最初用 10ms→4ms、300ms 内加完，实测转子直接失步，
 *    切闭环后立刻停住（comm 不再增长）。现在放宽到 20ms→8ms、
 *    用 1 秒慢慢加，给转子足够的跟随时间。 */
#define OL_START_MS         50U

/* 开环最短间隔：**不能小于转子实际能跟上的速度**。
 *
 * 曾经设成 2ms（500 次/秒换相），结果实测 comm 增量 260、真实霍尔边沿
 * 只有 37，比值 0.14 —— 程序在空转打滑、转子原地震动、电流很大。
 * 判断依据必须是 edges/comm 的比值（接近 1 才是真跟随），
 * 不能只看 comm 自己涨得多快。
 *
 * 50ms/步 = 20 次/秒换相 = 约 200 erpm 起步，再慢慢加上去。 */
#define OL_MIN_MS           20U

/* 是否允许切闭环。
 *
 * 目前设为 false（纯开环运行）：实测开环在 20ms~2ms 的所有间隔下都能
 * 稳定跟随（2ms/步 = 552 次/秒换相，跟随良好），但一旦切到闭环，
 * 转子就停住不动了（霍尔不再变化、comm 停止增长）。
 *
 * 闭环切换的问题还没定位清楚，先让电机能开环转起来，
 * 闭环留到后面单独调（需要先用捕获方式测准霍尔边沿时刻、
 * 或者检查 s_hall_step_to_out 的相位关系）。 */
#define OL_CLOSE_LOOP_EN    0

/* 开环最多持续这么久，超时还没等到霍尔边沿就判启动失败 */
#define OL_TIMEOUT_MS       20000U

/* 开环至少持续这么久才允许切闭环。
 *
 * 为什么不能"一看到霍尔变化就切"：对齐刚结束时转子刚好动了一下，
 * 霍尔就变了一次，此时转子速度还接近零，切到闭环后
 * 霍尔不再变化 → 立刻卡死（实测 comm 停在 1）。
 * 必须让开环把转子真正带起来一段时间。 */
#define OL_MIN_RUN_MS       2500U

/* 开环/运行的最低占空比（万份比）。
 *
 * 本板电机 R≈0.04Ω，1% 占空比理论上约 3A，但驱动死区（总 200ns）
 * 和静摩擦会吃掉大部分有效电压 —— 实测 2%~3% 起不来。
 * 这里给 5%（约 15A 峰值），配合开环的短时推进，能把转子带起来。 */
#define OL_MIN_DUTY         500U

/* ---- 霍尔步 → 实际输出步 的映射 ----
 *
 * ⚠️ 这个表和 hal_hall.c 里的表**不是一回事**，别搞混：
 *   hal_hall.c 的表：霍尔原始码 → 霍尔步（描述转子在哪个扇区）
 *   这张表        ：霍尔步 → 该输出的换相步（决定给哪套电压矢量）
 *
 * 推导过程（实测得出，不是推算）：
 *
 *   用 !SCAN 慢速转电机（每 500ms 输出递增的步 1→2→3→4→5→6），
 *   同时读霍尔，记录转子最终稳定在哪个霍尔步：
 *
 *       输出步  1    2    3    4    5    6
 *       霍尔步  5    4    3    2    1    6         →  输出步 = 6 - 霍尔步
 *
 *   由这个关系可以反推两种做法：
 *
 *     a) 输出 6-H  → 转子**停在**霍尔步 H（电压矢量对准转子自身位置，
 *                    转矩为零）。原来代码直接 bldc_apply_step(霍尔步) 就是
 *                    这一类，结果是转子被顶在原地、大电流持续灌入 ——
 *                    现象就是"原地高频震动、根本不转"。
 *
 *     b) 输出 7-H  → 转子被推着往霍尔步 H-1 走（矢量超前一步）。
 *                    这才是六步换相接力的正确做法。
 *
 *   所以表里填的是 7-H（环回）：
 *       霍尔步 1 → 输出 6
 *       霍尔步 2 → 输出 5
 *       霍尔步 3 → 输出 4
 *       霍尔步 4 → 输出 3
 *       霍尔步 5 → 输出 2
 *       霍尔步 6 → 输出 1
 *
 *   注意 H 的"下一步"是递减方向（H-1），因为本板霍尔装法和常见接法相反，
 *   正转时霍尔步是 6→5→4→3→2→1 变化的。 */
static const uint8_t s_hall_step_to_out[7] =
{
    0U,     /* [0] 无效 */
    6U,     /* 霍尔步 1 → 输出步 6 */
    5U,     /* 霍尔步 2 → 输出步 5 */
    4U,     /* 霍尔步 3 → 输出步 4 */
    3U,     /* 霍尔步 4 → 输出步 3 */
    2U,     /* 霍尔步 5 → 输出步 2 */
    1U,     /* 霍尔步 6 → 输出步 1 */
};

/* -------------------------------------------------------------------------- */
/* 内部状态                                                                    */
/* -------------------------------------------------------------------------- */

static bldc_state_t s_state = BLDC_STATE_IDLE;
static uint8_t      s_step;             /* 当前换相步 1~6 */
static uint16_t     s_duty;             /* 运行占空比（万份比） */
static uint32_t     s_align_ms;         /* 对齐剩余时间 */
static uint32_t     s_commutations;     /* 累计换相次数 */
static uint8_t      s_last_hall_step;   /* 上次的霍尔步，用于判断是否该换相 */

/* ---- 调试扫描状态 ---- */
static bool         s_scan_on;          /* 是否在慢速扫描 */
static uint32_t     s_scan_ms;          /* 扫描计时 */
static uint8_t      s_scan_step;        /* 扫描当前步 */
static uint16_t     s_scan_interval_ms = 500U;   /* 每步停留时间 */

/* ---- 手工模式标志 ----
 *
 * ⚠️ 这个标志是必须的，而且踩过坑：
 *
 *   最初 bldc_debug_step() 只是设了个固定步、把状态置成 RUN 就返回。
 *   结果 1ms 中断里的 RUN 分支**照样按霍尔不断换相**，
 *   把刚设的固定步立刻改掉 —— 两边每毫秒打架一次，
 *   现象就是"电机卡在原地高频震动"，看起来像换相表错，
 *   实际是调试命令根本没生效。
 *
 * 手工模式下 tick 完全不管霍尔，只按命令指定的步输出。 */
static bool         s_manual_mode;

/* ---- 霍尔相位偏移 ----
 * 霍尔装法和相线接法如果有一格（60°电角度）的错位，电机就会
 * "有电流但转矩方向反复" —— 表现为原地高频震动、根本不转。
 *
 * 这个偏移就是用来试出正确相位的：0~5 逐个试，
 * 哪个能让电机顺畅转起来就用哪个，找到后直接写死到代码里。 */
static uint8_t      s_hall_offset;

/* ---- 开环启动状态 ---- */
static uint16_t     s_ol_interval_ms;   /* 当前每步停留时间（逐步减小 = 加速） */
static uint16_t     s_ol_timer_ms;      /* 计时 */
static uint32_t     s_ol_total_ms;      /* 开环已持续时间（超时判断） */
static uint8_t      s_ol_step;          /* 开环当前输出步 */

/* ---- 自适应加速的统计量 ----
 *
 * 每 100ms 比较一次"程序推进了多少次换相"和"真实霍尔边沿来了多少次"：
 *   比值接近 1  → 转子跟得上，可以把间隔减小（提速）
 *   比值明显偏小 → 转子在打滑，必须把间隔加大（减速），否则就是空转打滑、
 *                  电流大、震动（实测比值 0.14 时就是这样）
 *
 * 这是开环能不能稳的关键 —— 没有这个反馈，一路加速到 2ms 就会失步。 */
static uint32_t     s_ol_comm_prev;
static uint32_t     s_ol_edge_prev;
static uint16_t     s_ol_check_ms;

/* ---- 霍尔边沿测量（10kHz 采样）----
 *
 * 这两个量是判断"开环有没有失步"的唯一可靠依据：
 *   s_hall_edges  ：真实边沿次数。开环推进 N 次，如果边沿只增加 N/10，
 *                   说明转子在打滑/震动，程序自己数出来的"换相次数"是假的。
 *   s_erpm        ：由边沿间隔反算的电转速。 */
static volatile uint32_t s_hall_edges;
static volatile uint32_t s_hall_edge_us;    /* 上一次边沿的时间戳 */

/* ---- 霍尔 EXTI 中断记录的边沿时刻 ----
 *
 * 轮询只能知道"这一拍发现了跳变"，真实边沿可能发生在最多 100µs 之前。
 * 5000rpm 时一个扇区只有 190~476µs，这个量化误差就是 21~53%，
 * 足以让插值角度偏几十度（实测 id 冲到 ±40000mA）。
 *
 * EXTI 中断在边沿发生的那一刻记下 DWT 计数（分辨率 1µs）。
 *
 * 只读不清零：10kHz 的 tick 和 25kHz 的 FOC 都会读它，谁先清零
 * 谁就拿到，另一个只能拿到 fallback。改成只读不写 ——
 * "是不是新边沿"由 hall 状态变化判断，这里只提供精确时刻。 */
volatile uint32_t s_hall_exti_us;

/* HAL 的 EXTI 回调（由 HAL_GPIO_EXTI_IRQHandler 调用）*/
void HAL_GPIO_EXTI_Callback(uint16_t GPIO_Pin)
{
    if ((GPIO_Pin == GPIO_PIN_0) ||
        (GPIO_Pin == GPIO_PIN_1) ||
        (GPIO_Pin == GPIO_PIN_2))
    {
        s_hall_exti_us = bsp_now_us();
    }
}
static volatile uint8_t  s_hall_last_sample;/* 上一次采到的霍尔步 */
static volatile int32_t  s_erpm;
static volatile uint32_t s_erpm_valid_ms;   /* 上次算出有效 erpm 的时刻 */

/* ---- 霍尔去抖 ----
 *
 * 20kHz 采样时，PWM 开关噪声会耦合到霍尔线上造成误触发：
 * 实测设定 2Hz（理论 12 边沿/秒）却数出 52 个边沿，是真实值的 4.3 倍。
 * erpm 也跟着算错（基于被噪声缩短的间隔）。
 *
 * 做法：连续 2 次采样（相隔 100µs）读到同一个新值才认为是真变化。
 * 这只引入 100µs 延迟，对 10Hz 电频率（16.7ms/边沿）完全无影响，
 * 但能滤掉绝大多数单次毛刺。 */
static uint8_t           s_hall_cand;       /* 候选新值 */
static uint8_t           s_hall_cand_cnt;   /* 连续命中次数 */

/* ---- 电周期累计（用于算转速）----
 *
 * 单个边沿间隔受噪声和霍尔安装误差影响，直接换算转速会抖得没法用
 * （实测 3Hz 时 erpm 在 102~723 之间乱跳，真值应该是 180）。
 * 累计 6 个边沿 = 一个完整电周期，再算转速，波动小得多。
 * 旧工程也是这么做的（s_hall_acc_us 累计 6 次后刷新 s_hall_period_us）。 */
static uint32_t          s_ep_acc_us;       /* 6 个边沿的累计时长 */
/* 转速估计的滑动窗口：最近 6 个扇区时间，每次边沿都重算 —— 见 bldc_hall_tick_10k */
static uint32_t          s_dt_hist[6];
static uint8_t           s_dt_idx;
static uint8_t           s_dt_cnt;
static uint8_t           s_ep_cnt;          /* 已累计的边沿数 */

/* 霍尔边沿间隔的合理范围（µs）
 *
 * 上限（150µs）：真实最高转速 7680rpm × 7 对极 = 53760 erpm 电，
 *   每扇区约 186µs。任何比 150µs 更短的间隔都只能是噪声毛刺。
 *   原来写 60µs 太宽松，静止时的毛刺能凑出假周期 → 上位机看到周期尖峰。
 *
 * 下限（500ms）：比这更长的间隔说明已经停了，不该参与转速计算。
 *   0.5s 对应约 2rpm 机械，没有实际意义。 */
#define HALL_EDGE_MIN_US      150U
#define HALL_EDGE_MAX_US      500000U

/* 一个完整电周期的合理范围（6 个边沿累计）
 *
 * 1120µs：对应 53760 erpm（7680rpm × 7），电机空载极限
 * 3000000µs（3s）：对应 20 erpm（约 2.9rpm 机械），已经算"停转" */
#define HALL_PERIOD_MIN_US    1120U
#define HALL_PERIOD_MAX_US    3000000UL
static volatile uint32_t s_ep_period_us;    /* 一个电周期的时长 */

/* ---- 10kHz 中断计数（诊断）----
 *
 * 用来确认 TIM1 更新中断到底进了多少次/秒。正常应该是 20000 次
 * （中心对齐 + RCR=0，上溢和下溢各一次）。
 * 如果远小于这个数，说明中断里的浮点运算（3 次 cosf + 反 Park）
 * 耗时超过 50µs —— 那样角度更新就赶不上 PWM 周期，输出波形会畸变，
 * 表现就是电流跳变、电机抖动。 */
static volatile uint32_t s_sine_tick_cnt;

/* ========================================================================== */
/* FOC 电流闭环                                                                */
/* ========================================================================== */
/* 为什么必须做电流闭环（而不是电压开环）：
 *
 *   本电机相电阻只有约 0.013 Ω（实测反推，不是标称的 0.04）。这意味着
 *   占空比每变 1%，线电压变 0.24V，电流就跳约 12A —— 电压开环对这个
 *   负载没有任何控制能力：给 2% 就有 37A，给 5% 直接过流保护。
 *
 *   只有电流环能把电流压住在目标值：它测量实际电流、和参考值比较、
 *   用 PI 算出需要的电压。占空比由控制器自己找，不再依赖"我猜多少伏"。
 *
 * 控制频率 25kHz（与 PWM 同频，每个 PWM 周期更新一次）。
 *
 * PI 参数按电机参数设计（Kp = L·ωc, Ki = R·ωc）：
 *   R = 0.013 Ω，L ≈ 5µH（低感电机）
 *   Kp = 5e-6 × ωc
 *   Ki = 0.013 × ωc
 * 再归一化到母线电压（输出 0~1 = 0~Vbus），电流用 mA：
 *   Kp_n = Kp/24/1000
 *   Ki_n = Ki/24/1000
 *
 * ---- 带宽演进 ----
 *
 *   ωc = 500Hz（初版，求稳）
 *     Kp_n = 6.545e-7   Ki_n = 1.7017e-3
 *     够用，但 id 残差拉不干净（±200mA），因为 PI 跟不上角度误差的变化
 *
 * ---- 带宽实测扫描（2026-12-31，1200rpm 下的扇区 iq 起伏）----
 *
 *   ωc      扇区iq起伏      id峰峰（600/1200/1800/2400/3000 rpm）
 *   500Hz   4.5~5.8%        815 / 1004 / 1982 / 1707 / 3320
 *   1000Hz  3.6~4.9%        230 /  717 / 1325 / 1744 / 2732
 *   1500Hz  3.0~3.6%        273 /  515 /  959 / 1789 / 1649
 *   2000Hz  1.2~1.7%  ★     253 /  422 /  654 /  551 / 1640
 *   2500Hz  完全失效（转速 0，启动不了）
 *
 *   结论：**2000Hz 是最优**，比 500Hz 的扇区起伏好 3 倍多。
 *
 *   2500Hz 失效的原因：它正好是 PWM 频率的 1/10（经验上限）。
 *   采样延迟（ADC 转换 + 计算 + 下一个周期才生效）贡献的相位滞后，
 *   在 2500Hz 时已经吃掉全部相位裕度，环路自激振荡。
 *   按"PWM/10 上限"卡着调是不安全的，**留一倍余量更稳妥**。
 *
 *   为什么提高带宽能减小 id 残差：
 *   角度误差让 id 出现偏差，PI 越快就能越快把它拉回 0，
 *   所以稳态残差 ∝ 1/带宽。
 *
 *   为什么没有放大采样噪声（担心的风险没发生）：
 *   电流采样是 25kHz 同步采样，噪声是宽带的但 PI 的输出经过
 *   占空比限幅 + 电机电感（5µH）天然低通，实际 iq 峰峰反而变小了
 *   （2000Hz: 165~425mA，500Hz: 230~966mA）。 */

#define FOC_KP          2.618e-6f   /* 归一化电压 / mA      （ωc = 2000Hz，实测最优）*/
#define FOC_KI          6.808e-3f   /* 归一化电压 / (mA·s)  （ωc = 2000Hz，实测最优）*/
/* ---- 输出电压限幅 ----
 *
 * 归一化单位：vq = 1.0 表示相电压峰值 = Vbus。
 *
 * 调制方式从 SPWM 换成 SVPWM（零序注入，见 foc_inv_clarke_duty），
 * 最大可用幅值从 0.5 提升到 1/√3 = 0.5774。
 *
 * 为什么取 0.5775 而不是保守的 0.5：
 *   5000rpm 需要 0.565，只有 SVPWM 的极限才够。取 0.5775 让电压环
 *   一直可以用到调制边界，再由下面的"电压饱和处理"接管。
 *
 * ⚠️ 到极限时占空比会有一相贴到 0% 或 100%，那一相的低侧采样窗口
 *    变窄甚至消失。实测 3000rpm 以内占空比还比较居中，问题不大；
 *    接近 5000rpm 时要注意 id 是否因为采样失效而异常。 */
#define FOC_V_MAX       0.5775f
#define FOC_DT          4.0e-5f     /* 控制周期 = 1/25kHz */
#define FOC_IQ_RAMP     20.0f       /* 参考电流斜坡 mA/ms，防止阶跃冲击 */

/* ---- q 轴电流上限 ----
 *   6000mA  —— 阶跃跟随（无插值）时代的上限，那时 9000 就开始失控
 *   15000mA —— 插值做好了之后放开
 *
 * 为什么可以放开：插值让 θ 连续跟随真实转子位置，角度误差从 ±30° 降到 ±几度，
 * Park 变换正确，id 才能压在 0 附近。阶跃时代的高电流失控根本不是"电流太大"，
 * 而是"角度错了" —— 用错的角度做大电流当然失控。
 *
 * 发热实测（15000mA 目标，合成约 15A）：
 *   铜损 = 1.5 × R × I² = 1.5 × 0.013 × 15² ≈ 4.4W
 *   MOS  = 3 × I² × Rds(on) = 3 × 225 × 0.0028 ≈ 1.9W
 *   分流 = 3 × I² × 0.0005 ≈ 0.34W
 * 加起来不到 7W，对这块板（BSC014N08NS + 0.5mΩ 分流）完全不是负担。
 *
 * 真正的限制不是发热，而是：
 *   1. vq 顶到 FOC_V_MAX（45%）就电压饱和，转速到顶
 *   2. 高速时每个霍尔扇区的时间变短，对角度精度要求更高
 *   3. 电机机械极限（320KV × 24V = 7680 rpm 空载） */
#define FOC_IQ_MAX_MA   15000.0f

/* ---- 极对数 ----
 * 电机 14 块磁铁 = 14 极 = 7 对极。
 * 电转速 erpm 与机械转速 rpm 的关系：rpm = erpm / 7。 */
#define BLDC_POLE_PAIRS 7.0f

/* ========================================================================== */
/* 转速环（外环）                                                               */
/* ========================================================================== */
/* 结构：双闭环
 *
 *   目标 rpm ──►[转速 PI]──► iq_ref ──►[电流 PI]──► vd/vq ──► 三相 PWM
 *                   ▲                      ▲
 *               实测 rpm               实测 iq/id
 *          （霍尔 → erpm ÷ 7）
 *
 * 为什么需要外环：
 *   电流环控制的是**转矩**，转速由"转矩 vs 负载"的平衡决定。
 *   空载时给 5000mA 会冲到 3456rpm，一旦加负载就掉下来 ——
 *   给定电流并不等于给定转速。要做"给 3000rpm 就跑 3000rpm"必须闭环。
 *
 * 反馈更新率是硬约束：
 *   转速由霍尔边沿间隔算出，**每转一圈（一个电周期）才更新一次**。
 *   3456rpm 时是 5.7ms → 采样率约 175Hz。
 *   所以转速环带宽必须远低于这个值，取 10Hz 左右（留 17 倍余量）。
 *
 * 参数整定（2026-12-31 实测后重调）
 *
 * ⚠️ 第一版 Kp=8 / Ki=40 会导致低速极限环振荡，实测现象：
 *     0→500rpm 启动 → 猛冲过 500 → 跌回 → 快到 500 时暴跌到 200 多
 *     → 重新提速 → 循环。
 *
 * 原因：
 *   维持 500rpm 只需要约 725mA（系统稳态增益 ≈1.45 mA/rpm），
 *   但 Kp=8 在误差 500rpm 时直接给出 4000mA —— 5.5 倍于稳态需求。
 *   大增益配上大延迟（500rpm 时转速反馈要 17ms 才更新一次）必然振荡。
 *
 * 重调依据：
 *   最差情况是低速 500rpm（电周期 17.2ms 就是反馈延迟）。
 *   要让相位裕度够，控制带宽必须 < 1/(2π×5×17.2ms) ≈ 1.8Hz。
 *   取 Kp ≈ 稳态增益 × 2 = 3 mA/rpm，Ki 相应降到 8。 */
#define SPEED_KP         4.0f
#define SPEED_KI         40.0f

/* 目标转速的爬升速率（rpm/s）。
 *
 * 转速给定做斜坡是工业驱动的标准做法：直接把目标从 0 跳到 500，
 * PI 会瞬间算出巨大电流；让目标自己慢慢涨，误差始终很小，
 * 输出平滑得多，也不会激发振荡。
 *
 * 2000 rpm/s 意味着 0→3000 用 1.5 秒；实际加速快慢仍由电机决定，
 * 这个只限制"目标"的爬升速度，不限制电机的真实加速能力。 */
/* 转速环输出的电流范围
 *
 * ⚠️ 下限不能是 0 —— 这是"一起一停"的根因。
 *
 * 第一版把输出限幅在 [0, FOC_IQ_MAX_MA]，意思是"转速高了就断电让它自己滑行"。
 * 但本电机空载惯性很大：断电后要好几秒才降下来，这期间转速一直超目标，
 * 转速环一直给 0；等摩擦把它拖到目标以下，又猛加电流冲上去。
 * 实测就是"一起一停"：erpm 在 0~4300 之间来回跳，iq 在 500~6000 之间同步跳。
 *
 * 允许一点负电流 = 主动制动，超速时能快速拉回目标，不用等自由滑行。
 * 1000mA 的制动转矩对这个电机足够，也不会产生太大的再生能量。 */
#define SPEED_IQ_MIN     (-1000.0f)

/* 启动阶段（转速还没到 SPEED_RPM_MIN）给的固定电流。
 *
 * 原来给 6000mA，太猛：电流一上去转子立刻被推过目标转速，
 * 然后转速环又砍到 0，接着掉下来再推一次 —— 也是"一起一停"的帮凶。
 * 4500mA 仍然远高于静摩擦门槛（实测 2500mA 推不动），
 * 但不会一下冲太远。 */
/* ---- 启动电流（2026-12-31 重新整定：从"猛冲"改为"软启动"）----
 *
 * 原来启动一律给 6000mA（FOC_IQ_MAX_MA × 0.4）。对这台电机：
 *   Kt = 8.27/320KV = 0.0258 N·m/A
 *   6000mA → 0.155 N·m
 * 而 5000rpm 空载稳态只要 2.5A（0.065 N·m）—— 启动转矩是稳态的 2.4 倍，
 * 所以一按启动就"冲一下"，然后转速环接管又掉回 2.5A，体感很突兀。
 *
 * 改成：从 SPEED_IQ_START_MIN 起步，按 SPEED_IQ_RAMP_MA_MS 逐步加到
 * SPEED_IQ_STARTUP。150ms 内平滑加力，转子被"推"起来而不是被"甩"起来。
 *
 * 实测这台 14 极电机：静摩擦 + 齿槽峰值约 0.05 N·m，对应 2A 左右；
 * 留一倍余量取 3000mA 上限，足够可靠启动（之前 6000mA 是浪费）。 */
/* ---- 启动电流：两段式 ----
 *
 * 实测这台 14 极电机的静摩擦 + 齿槽峰值 > 0.116 N·m：
 *   4500mA（0.116 N·m）拖不动转子 —— 开环转 1 秒 ed 一个都不增加；
 *   6000mA（0.155 N·m）能立刻起步。
 *
 * 所以起步必须用大电流（SPEED_IQ_STARTUP），但只要转子动起来，
 * 维持转动就不需要那么大 —— 立刻降到 SPEED_IQ_RUN（见 start_tick）。
 * 这就是"起步有力、加速平顺"的来源，而不是一直用 6000mA 猛推。 */
#define SPEED_IQ_STARTUP     5200.0f    /* 起步电流（实测临界 4500~6000，取中偏上）*/
/* ---- 转起来之后的保持电流 ----
 *
 * ⚠️ 不能写死一个值。原来固定 2600mA，对 5000rpm 刚好，
 *    但 500rpm 只要 1450mA —— 给 2600 就是 1.8 倍，
 *    转子被推过头 → 转速环刹车 → 掉下去 → 再冲，低速启动明显发顿。
 *
 *    改成按目标转速算：稳态需求 ≈ 前馈公式 FF_OFFSET + FF_SLOPE × rpm，
 *    再夹在下面的上下限之间。 */
/* ---- 两段式启动 ----
 * 先在 SPEED_BOOT_RPM 站稳，再冲目标 —— 见 bldc_start_speed 的说明。 */
/* ---- 转速环 PI 的执行周期 ----
 *
 * 必须固定，不能跟着 erpm 的更新频率走（理由见 bldc_speed_tick 里的说明）。
 * 2ms 与原来的 1.7ms（5000rpm 一圈）接近，所以高速行为不变；
 * 低速时比反馈间隔（28ms）密，也不会欠采样。 */
#define SPEED_PI_PERIOD_MS   2U

#define SPEED_BOOT_RPM       500.0f     /* 启动阶段的目标转速 */
#define SPEED_BOOT_SETTLE_MS 250U       /* 在这个转速稳定多久后切最终目标 */

#define SPEED_IQ_RUN_MIN     1900.0f    /* 保持电流下限（500rpm 实测要 ~1900）*/
#define SPEED_IQ_RUN_MAX     4200.0f    /* 保持电流上限（大目标时别太猛）*/
#define SPEED_IQ_ACCEL       4200.0f    /* 加速期的电流下限（保证有加速余量）*/
#define SPEED_IQ_START_MIN   2400.0f    /* 预励磁：先把转子吸到磁场方向上 */
#define SPEED_IQ_RAMP_MA_MS  18.0f      /* 上升速率：200ms 走完 2400→6000 */

/* 转速 → 稳态电流的前馈系数（mA / rpm）
 *
 * ⚠️ 这是"接管瞬间电流掉到 0"的解药。
 *
 * 实测稳态关系：iq 5000mA ↔ 3456rpm，即 1.447 mA/rpm。
 *
 * 问题：转速环接管时，我把斜坡起点设成当前转速（为了让误差为 0、
 * 平滑过渡）。但误差为 0 意味着 PI 输出也是 0 —— 而电机维持转动
 * 明明需要 725mA（500rpm）。这 725mA 只能靠积分慢慢积累，
 * 积分还没攒够，转速就已经掉下来了，然后掉到 0、又走低速分支猛推、
 * 再失步……就是"一起一停"。
 *
 * 修法：接管时用这个系数把"维持当前转速所需的电流"直接预置进积分。
 * 这样误差为 0 时输出正好等于前馈值，转速能维持住，
 * 剩下的偏差再由 PI 慢慢修正。这是标准的"前馈 + PI"结构。 */
/* 插值上限：角速度超过这个值（度/秒）就退回阶跃跟随
 *
 * ⚠️ 高速时插值反而有害，这是实测出来的。
 *
 *   插值的 ω 来自"整圈法"：ω = 360° / 一圈时间。而一圈要转完才更新，
 *   所以 ω 永远是"上一圈的平均"。
 *
 *   26785 erpm 时：一圈只有 2.24ms，每个霍尔扇区仅 187µs。
 *   而 25kHz 中断的采样粒度是 40µs —— 单个边沿的时刻误差就占 21%。
 *   用这种精度的 ω 去插值，θ 会偏几十度。
 *
 *   实测后果：θ 错 → Park 变换错 → 读出来的 id 达到 -81A（物理不可能），
 *   转速环基于这种假反馈判断，输出在 ±27000mA 之间乱跳，彻底失控。
 *
 *   改回阶跃跟随（霍尔直接给 6 个离散角度）虽然粗糙（±15° 误差），
 *   但至少不会错到 90° 那么离谱，电机能稳定转。
 *
 * 150000°/s ≈ 25000 erpm ≈ 3570rpm 机械。
 *
 * ⚠️ 试过把阈值降到 130000（≈3095rpm），想让 3200 以上改用阶跃跟随，
 *    结果**3000rpm 就立刻跳闸** —— 阶跃跟随的量化误差是 ±30°（每 60° 一档），
 *    本来就比插值大，高速时根本顶不住。
 *
 *    所以"高速用阶跃更稳"是错的：阶跃只是**没有累积漂移**，
 *    但瞬时误差更大。插值虽然在高速时 ω 估计偏慢，误差仍在 ±几度内，
 *    比阶跃的 ±30° 好得多。
 *
 *    结论：阈值保持 150000 不动。3200rpm 以上角度精度确实不够
 *    （id 峰峰涨到 ±8000 甚至更多），这是霍尔插值方案的物理上限，
 *    要突破只能换编码器或改无感算法。 */
#define SPEED_OMEGA_INTERP_MAX  230000.0f

/* 转速 → 稳态电流的前馈
 *
 * ⚠️ 这个系数必须比"实测稳态关系"**明显偏小**，让 P + 积分 去补差额。
 *
 *   为什么：霍尔标定更新后（2026-12-31 第二版，用边沿间隔反推扇区宽度），
 *   角度精度大幅提升、同样电流产生的转矩变大了。之前按旧标定拟合出的
 *   系数（0.927 mA/rpm）现在偏大，导致高速段转速持续超目标 10% 左右：
 *     目标 2400 → 实测 2645，目标 2800 → 实测 3151。
 *
 *   迭代过程：先把前馈压到 0.5 mA/rpm / 1200mA 偏移，转速环靠 P 项
 *   （Kp=5，误差 100rpm 给 500mA）和积分（限幅 ±1200mA）自己找平衡。
 *   只要总补偿能力够（±5200mA），前馈偏小只会让稳态误差略大一点，
 *   绝不会像偏大那样把转速顶过头。
 *
 *   宁可前馈偏小 + 靠反馈补，也不要偏大 —— 偏大是开环失控，偏小只是慢。
 *
 *   待标定：用转速环跑到稳态后读 ref 值反推真实关系，再修正这两个数。 */
#define SPEED_FF_OFFSET_MA   1200.0f
#define SPEED_FF_MA_PER_RPM  0.500f

/* 低速 → 闭环的交接转速
 *
 * 低于这个值用固定启动电流（6000mA，克服静摩擦必须这么大），
 * 高于它切到前馈 + P（稳态只需约 1.6A）。
 *
 * 为什么是 300rpm：这是"前馈算出的电流刚好够维持转速"的最低点。
 *   300rpm → 1323 + 319 = 1642mA，实测足以维持。
 * 再低的话前馈算出的电流不够，切过去就掉速、又退回启动分支，来回切。 */
/* ---- 低速"固定电流"与转速环的交接点 ----
 *
 * ⚠️ 这个值必须远离"启动时的转速抖动区"，否则会振荡：
 *
 *   转速环在 200rpm 附近时，转速反馈本身就有 ±100rpm 的抖动
 *   （每个霍尔扇区才更新一次，低速时一圈很久）。
 *   如果交接点就在 200，会出现：
 *     < 200 → 给启动电流 4500mA（大力推）
 *     > 200 → 转速环接管，电流骤降
 *     转速掉回 200 以下 → 又给 4500mA ← 循环振荡
 *
 *   实测这样启动，转速在 124~422 之间来回摆，永远上不去。
 *
 *   把交接点提到 600（启动加速很快，0.4 秒就到了），
 *   让"固定电流"段直接跨过整个抖动区。 */
#define SPEED_RPM_HANDOVER   200.0f

/* 目标转速的爬升速率（rpm/s）。
 *
 * 转速给定做斜坡是工业驱动的标准做法：直接把目标从 0 跳到 500，
 * PI 会瞬间算出巨大电流；让目标自己慢慢涨，误差始终很小，
 * 输出平滑得多，也不会激发振荡。
 *
 * 2000 rpm/s 意味着 0→3000 用 1.5 秒；实际加速快慢仍由电机决定，
 * 这个只限制"目标"的爬升速度，不限制电机的真实加速能力。 */
/* 20000 rpm/s：0→3000rpm 只要 150ms。
 *
 * 这个值不能超过电流环的爬升能力，否则斜坡形同虚设、还会引起冲击。
 * 电流环的 FOC_IQ_RAMP 是 20mA/ms = 20000mA/s，
 * 而前馈斜率是 0.927mA/rpm，所以 20000rpm/s 对应
 * 20000 × 0.927 = 18540 mA/s —— 刚好在电流环能力之内。
 *
 * 原来 2000rpm/s 太慢（0→3000 要 1.5 秒），是启动慢的另一个来源。 */
#define SPEED_RAMP_RPM_S 3000.0f

/* 转速环能工作的最低转速。
 *
 * 低于这个值时霍尔边沿间隔太长（200rpm 时约 100ms/圈），
 * 反馈延迟比控制周期还大，闭环会振荡。此时应该用开环拖动先拉起来。 */
#define SPEED_RPM_MIN    150.0f

/* 机械转速上限。320KV × 24V 空载 = 7680rpm，留点余量。 */
#define SPEED_RPM_MAX    7000.0f

static bool  s_speed_mode;              /* true = 转速闭环 */
static float s_speed_rpm_tgt;           /* 当前目标机械转速（两段式启动时先等低速）*/
static float s_speed_rpm_final;         /* 用户要的最终目标（两段式启动用）*/
static bool  s_boot_phase;              /* true = 还停在低速启动阶段 */
static uint16_t s_boot_settle_ms;       /* 在低速稳住多久了 */
static float s_speed_rpm_ramp;          /* 经过斜坡限制后的目标（PI 实际跟随的对象）*/
static float s_speed_integ;             /* 转速环积分（单位 mA）*/
static uint32_t s_speed_integ_ms;       /* 上次积分时刻（算真实 dt 用）*/
static volatile float s_speed_rpm_now;  /* 实测机械转速（给上位机看）*/

/* ---- 启动自恢复 ----
 *
 * 闭环自启动偶尔会失败：切过去的瞬间转子恰好卡在某个死点上，
 * 或者电流还没完全建立，结果转速一直起不来。
 * 实测一次成功率约 89%，手动重来一次就好。
 *
 * 与其让用户看到"电机没转"然后去按停止再启动，不如自己重试 ——
 * 切过去 1.2 秒还完全没转就重新走一遍开环流程，最多 3 次。
 *
 * 3 次都失败才认为是真故障（卡死/接线错），停在那里不动，
 * 由堵转保护或用户处理。 */
static uint32_t s_speed_zero_ms;
static uint8_t  s_start_retry;

#define SPEED_ZERO_RETRY_MS   900U
#define SPEED_RETRY_MAX       3U

/* 上一次参与运算的电转速。 */
static int32_t s_speed_last_erpm;

/* 上一次真正执行 PI 的时刻（ms）。
 *
 * 配合上面的"反馈没变就跳过"用：万一电机停转了，erpm 会一直是 0 不变，
 * 那样就永远不会再执行 PI，也就永远不会给电流把它重新拖起来 —— 死锁。
 * 所以超过 SPEED_STALE_MS 没更新过反馈时，强制算一次兜底。 */
static uint32_t s_speed_last_ms;

#define SPEED_STALE_MS   20U


static volatile bool  s_foc_on;             /* 电流环是否在跑 */
static volatile float s_foc_theta;          /* 电流环使用的电角度（度） */
static volatile float s_foc_omega;          /* 当前角速度（度/秒，实际值） */
static volatile float s_foc_omega_tgt;      /* 目标角速度（度/秒） */
static bool           s_foc_theta_fixed;    /* true = 角度固定不转（标定用） */

static float s_foc_id_ref;                  /* d 轴参考电流（mA，恒为 0） */
static float s_foc_iq_ref;                  /* q 轴参考电流（mA） */
static float s_foc_iq_ref_tgt;              /* q 轴目标（斜坡趋近它） */
static volatile float s_foc_id;             /* 实测 d 轴电流（mA，瞬时）*/
static volatile float s_foc_iq;             /* 实测 q 轴电流（mA，瞬时）*/

/* 滤波后的 id/iq（诊断用）
 *
 * 为什么要滤波：当前 θ 是"阶跃跟随"（霍尔 6 个离散角度）。
 * 每次霍尔跳变，Park 变换用的 θ 会瞬间跳 30~120°，id/iq 的分解随之跳变 ——
 * 这是**数学上的瞬态**，不是真实电流在跳。
 *
 * 之前只看瞬时值时，读到的 id 在 -10255 ~ +5647 之间乱跳，
 * 看起来像"控制失控"，但 erpm 一直是稳的（2362~2901），
 * 说明电机实际运行正常，跳的只是测量值。
 *
 * 一阶低通（时间常数 64 拍 = 2.56ms）后，反映的就是真实的平均转矩电流。 */
static volatile float s_foc_id_filt;
static volatile float s_foc_iq_filt;

/* ---- 一键启动的状态机（定义在此，供 bldc_stop / bldc_tick_1ms 使用）---- */
static foc_start_state_t s_start_state;
static uint16_t          s_start_ms;         /* 开环已持续的时间 */
static uint32_t          s_start_edge_ref;   /* 开环期间霍尔边沿基准 */
static float             s_start_iq_cur;     /* 启动阶段当前电流（软启动斜坡）*/
static float             s_start_iq_tgt;     /* 本次启动的目标电流 */

static void bldc_start_tick(void);

/* 转速环（定义在后面，前向声明供 1ms 节拍调用） */
static void bldc_speed_tick(void);
static void bldc_autocal_sample(uint8_t prev_step, uint32_t dt_us);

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
static volatile float s_foc_vd;             /* d 轴输出电压（归一化） */
static volatile float s_foc_vq;             /* q 轴输出电压（归一化） */
static float s_foc_integ_vd;                /* d 轴积分累计 */
static float s_foc_integ_vq;                /* q 轴积分累计 */

/* 电流环单拍计算（定义在下面，这里前向声明供 25kHz 中断调用） */
static void bldc_foc_step(void);

/* ========================================================================== */
/* 霍尔 → 电角度（FOC 的位置反馈）                                              */
/* ========================================================================== */
/* FOC 的 Park 变换需要转子的**真实**电角度 θ：
 *     id =  iα·cosθ + iβ·sinθ
 *     iq = -iα·sinθ + iβ·cosθ
 * θ 错了，id/iq 的分解就是错的 —— iq 里混进 id 的成分，转矩方向乱跳。
 *
 * ⚠️ 2026-12-31 第二次标定（这次数据可靠）
 *
 *   方法：**用霍尔边沿间隔反推扇区宽度**，而不是用 Id 励磁扫描。
 *
 *   为什么换方法：
 *     Id 励磁"吸住"转子时，转子受静摩擦和齿槽转矩影响，不会精确停在
 *     目标角度。5° 一档扫描出来的宽度误差很大（试过，改完 iq 均值翻倍）。
 *     而边沿间隔测的是转子**真实走过**的时间，不依赖转子对齐精度。
 *
 *   数据（三个转速各 30 个样本，取平均）：
 *     step1 102.7°  step2 36.9°  step3 44.6°
 *     step4  96.1°  step5 40.8°  step6 38.9°   合计 360.0°
 *
 *   三个转速（790 / 1509 / 2521 rpm）下结果差异 < 5°，说明测量稳定。
 *
 *   对比旧标定（step4/step1 各 120°、其余各 30°）：
 *     step1 -17°   step2 +7°   step3 +15°
 *     step4 -24°   step5 +11°  step6 +9°
 *
 *   宽窄比从标定的 4:1 修正为实测的 2.6:1 —— 这正是 2 倍频转矩脉动
 *   （每半圈跌落一次，表现为随转速变化的嗡声）的来源。
 *
 *   起始角：以 step6 起始 = 332.5°（5° 扫描测到的 step1→step6 跳变点）
 *   为锚点，按实测宽度顺次累加，保证首尾相接。
 *
 * step 递减（6→5→4→3→2→1）对应正转，和六步换相的方向一致。 */

/* 各霍尔状态的代表角度 = 该扇区起始 + 宽度/2 */
static float s_hall_step_deg[7] =
{
    0.0f,       /* 0：无效 */
    281.2f,     /* step 1：229.8 → 332.5 */
    211.4f,     /* step 2：192.9 → 229.8 */
    170.6f,     /* step 3：148.3 → 192.9 */
    100.3f,     /* step 4： 52.2 → 148.3 */
    31.8f,      /* step 5： 11.4 →  52.2 */
    352.0f,     /* step 6：332.5 →  11.4（跨 0°）*/
};

/* 各扇区起始角（按实测宽度顺次累加，再加逐扇区角度补偿）
 *
 * ⚠️ 逐扇区补偿是本轮消除"1 倍频低频嗡嗡"的关键。
 *
 *   用 !TBQ 统计各扇区的 iq/id 均值，用 δ = atan2(id, iq) 算出该扇区的
 *   角度偏差（实测 1200rpm，样本 720 个）：
 *
 *     step1  δ=+0.5°    step4  δ=-1.1°
 *     step2  δ=+5.6°    step5  δ=-0.8°
 *     step3  δ=-5.1°    step6  δ=+3.1°
 *     整体 δ=+0.3°（接近 0，说明不是全局偏移，而是逐扇区的标定残差）
 *
 *   偏差会让 iq 被错分一部分到 id 上，各扇区转矩不均 → 每转一圈跌一次。
 *   这正是用户听到的"低频嗡嗡、随转速提高"（1 倍频 = 电频率）。
 *
 * ⚠️ 试过按 -δ 直接补偿，结果**过补偿 3 倍**（减 5.6° 让 δ 变化 15°），
 *    iq 起伏从 9.0% 涨到 19.4%，已回退。
 *
 *    原因：id 不是直接的角度误差 —— 电流环有 id 的 PI，会主动把 id 往 0 拉。
 *    所以 atan(id/iq) 反映的是"PI 没拉干净的残差"，和真实角度偏差不是 1:1。
 *
 *    正确做法应该用闭环自校正：每次只补偿 δ/3，以 id_avg→0 为收敛目标，
 *    迭代 3~5 轮。这比开环算角度可靠得多，但需要多轮实测。
 *
 *    当前保留未补偿的标定（用户实测"低频嗡嗡只剩一点点"，iq 起伏 9%）。 */
static float s_sector_start_deg[7] =
{
    0.0f,       /* 0：无效 */
    229.8f,     /* step 1 起始 */
    192.9f,     /* step 2 起始 */
    148.3f,     /* step 3 起始 */
    52.2f,      /* step 4 起始 */
    11.4f,      /* step 5 起始 */
    332.5f,     /* step 6 起始（锚点）*/
};

/* 各扇区宽度（实测，总和 = 360.0°）
 *
 * 为什么必须用各自的宽度而不是统一按 60°：
 *   宽度差异最大有 66°（102.7° vs 36.9°）。如果统一按 60° 插值，
 *   宽扇区里角度会跑得比转子慢、窄扇区里跑得快，Park 变换就错了，
 *   转矩会明显脉动 —— 听起来就是与电频率相关的嗡声/抖动。 */
static float s_sector_width_deg[7] =
{
    0.0f,       /* 0：无效 */
    102.7f,     /* step 1 */
    36.9f,      /* step 2 */
    44.6f,      /* step 3 */
    96.1f,      /* step 4 */
    40.8f,      /* step 5 */
    38.9f,      /* step 6 */
};

/* ---- 逐扇区角度微调（运行时可变，用于闭环自校正）----
 *
 * 为什么需要它：
 *   上面三张表是用"边沿间隔"标定的，测的是**扇区宽度**（时间比），
 *   非常可靠。但每个扇区**内部**的绝对角度位置还差一点 ——
 *   表现为各扇区的 id 均值不同（±4.5°），转矩每转一圈跌一次（1 倍频嗡嗡）。
 *
 * 为什么不在表里直接写死：
 *   因为这个残差和 id 的关系**不是 1:1** —— 电流环有 id 的 PI，
 *   会主动把 id 往 0 拉，所以 atan(id/iq) 只是"PI 没拉干净的残差"。
 *   按 δ 直接补偿会过补偿 3 倍（实测过，iq 起伏从 3.9% 涨到 19.4%）。
 *
 *   正确做法是闭环迭代：每次只补偿一小步（增益 0.3），
 *   以 6 个扇区的 id 均值都趋近 0 为收敛目标，迭代 5~10 轮。
 *   用 !AOF 在线改这个数组，收敛后把最终值抄进上面的表里固化。
 *
 * 单位：度，范围限 ±30（再大说明标定本身错了，不是残差）。 */
static float s_angle_off[7];

/* 霍尔闭环状态 */
static volatile bool  s_foc_hall_mode;      /* true = 角度由霍尔给出 */

/* ========================================================================== */
/* FOC 路径的霍尔去抖（25kHz，必须做）                                          */
/* ========================================================================== */
/* ⚠️ hal_hall_step() 直接返回原始霍尔码，没有任何去抖。
 *
 *   1ms 节拍那条路径自己做了去抖（连续 3 次 300µs），所以它的 erpm 是准的。
 *   但 FOC 的 25kHz 中断路径是直接调 hal_hall_step() —— 每 40µs 采一次，
 *   PWM 开关耦合到霍尔线上的窄毛刺全部被当成"真实跳变"。
 *
 *   后果（实测）：
 *     · 边沿计数虚高 —— 5 秒内 ed 累到 35180，正常应该只有约 1400
 *     · 整圈法算出的周期被噪声切碎 → ω 虚高 10 倍（160000 而不是 16482）
 *     · 插值按虚高的 ω 推进 θ → 角度严重超前 → 电流失控 → 转子真抖 → 恶性循环
 *
 *   这就是"插值一打开 erpm 就从 2747 跳到 26315"的原因 ——
 *   不是转子真转那么快，是霍尔毛刺把计数器刷爆了。
 *
 * 去抖窗口：⚠️ 现在是 **1**，即不加去抖。
 *
 *   本来想用 6 次（240µs）对标 1ms 路径的 300µs。但实测发现：
 *   打开插值后转速会升到 26000 erpm 以上（电频率 438Hz，一个霍尔扇区只有 380µs），
 *   240µs 的延迟等于扇区的 63% —— 角度严重滞后，转矩反而掉下来，
 *   把插值带来的加速效果全吃掉了。
 *
 *   而实测霍尔信号本身是干净的（用户观察运转平稳，没有抖动迹象），
 *   边沿计数和整圈周期也自洽（ω × 6 ≈ erpm）。
 *   所以这里不做去抖，直接跟随。
 *
 *   如果以后在高速下发现霍尔毛刺（表现为 ω 突然跳变、erpm 与 ω 不自洽），
 *   再把这个值调大 —— 但要记住它是个"延迟"，高速时尤其要小心。 */
#define HAL_FOC_DEBOUNCE_CNT    1U

static uint8_t s_foc_hall_cand;             /* 候选值 */
static uint8_t s_foc_hall_stable;           /* 已确认的稳定值 */
static uint8_t s_foc_hall_cnt;              /* 连续相同次数 */

static uint8_t hal_hall_step_foc(void)
{
    uint8_t raw = hal_hall_step();

    if (raw == s_foc_hall_cand)
    {
        if (s_foc_hall_cnt < HAL_FOC_DEBOUNCE_CNT)
        {
            s_foc_hall_cnt++;
        }
    }
    else
    {
        s_foc_hall_cand = raw;
        s_foc_hall_cnt  = 0U;
    }

    if (s_foc_hall_cnt >= HAL_FOC_DEBOUNCE_CNT)
    {
        s_foc_hall_stable = s_foc_hall_cand;
    }

    return s_foc_hall_stable;
}

/* ---- 插值用的边沿信息 ----
 *
 * 注意：这些和测速用的 s_hall_edge_us 是**两套独立的状态**。
 * 测速那套只关心"边沿间隔"用来算 erpm；这里关心的是
 * "本扇区走了多久 / 上个扇区用多久"，用于扇区内插值。
 * 混用会让两边的时序互相干扰（一个在跳变时清零，另一个就乱了）。 */
static uint8_t  s_hall_last_step;           /* 上一次的 step（用于检测跳变）*/
static uint32_t s_foc_edge_us;              /* 上一次跳变的时刻 */

/* ---- 实测角速度（度/秒）----
 *
 * ⚠️ 这里存的是**角速度**，不是"上一个扇区的时长"。
 *
 * 之前插值失败就是因为存了时长：各扇区宽度 30°~120° 差 4 倍，
 * 时长自然也跟着差 4 倍，用 30° 扇区的时长去预测 120° 扇区，
 * 角度会走到 1/4 就被算满 → θ 偏几十度 → Park 变换算错 → 电流失控
 * （实测出现 id=-122A 这种物理不可能的值 + 26A 堵转）。
 *
 * 角速度是转速，跨扇区连续：ω = 扇区宽度 / 该扇区持续时间。
 * 不管 30° 还是 120° 扇区，算出来的 ω 都是同一个数（宽扇区花的时间也长）。
 * 然后用 θ = 起始角 + ω × 已经过的时间 才是正确的插值。 */
static float    s_omega_meas;               /* 实测角速度（度/秒），低通后 */
static bool     s_omega_valid;              /* s_omega_meas 是否可信 */
static bool     s_omega_sector_valid;       /* 扇区法是否已建立（高速用） */

/* ---- 电周期计（用整圈算 ω）----
 *
 * ⚠️ 上面用 width/dt 算 ω 是错的：它依赖标定的扇区宽度表，
 *    而标定时转子没完全对准，实际宽度和表里不符（实测差 13~24%），
 *    导致 ω 系统性偏小，插值算出来的角度比真实转子慢一截。
 *
 * 改用"整圈法"：一个电周期永远是 360°，和扇区怎么分布无关。
 *   从 step 6 开始计时，到下一次 step 6 正好是一个电周期：
 *       ω = 360° / 周期时间
 *
 * 代价是每圈才更新一次（2630 erpm 时约 22.8ms），
 * 但转速不会突变，这个更新率对插值够用。 */
static uint32_t s_cycle_start_us;           /* 上一次 step 6 的时刻 */
static uint8_t  s_cycle_step_cnt;           /* 中间经过多少次边沿 */
static bool     s_cycle_valid;              /* s_cycle_start_us 是否可信 */

/* 扇区内插值开关。
 *
 * 默认 **开启** —— 实测效果差异巨大：
 *   阶跃跟随：erpm 2712
 *   连续插值：erpm 24193（8.9 倍）
 *
 * 原理：阶跃模式下 θ 只有 6 个离散值，每次跳 30~120°，转子跟不上这个跳跃
 * 产生滑差，平均转矩只有理论值的一部分；插值让 θ 连续跟随转子真实位置，
 * q 轴矢量始终垂直于转子磁场，转矩时刻保持最大。
 *
 * 安全性：ω < 100°/s 时自动退回扇区中心角（不插值），
 * 所以低速/启动阶段不会因为插值不准而失控。
 * 另有"扇区超时保护"：本扇区待的时间超过应有值 3 倍就退回中心角，
 * 防止转子停转时 el 一直累加（实测会涨到 uint32 µs 溢出边界）。
 *
 * 要对照测试或怀疑插值有问题时，用 !INTERP,0 手动关闭。 */
static bool     s_foc_interp_on = true;

/* ---- 正弦驱动状态 ----
 *
 * 角度推进和 PWM 输出都在 10kHz 中断里做（bsp 的 TIM1 更新中断），
 * 只有这样才能保证角度平滑：
 *   1ms 节拍对 10000 erpm（167 Hz 电周期 = 6ms/周期）来说是 1/6 周期，
 *   每步跳 60° 电角度 —— 那样出来的波形是阶梯状的，还是有震动。 */
static volatile float    s_sine_theta;      /* 当前电角度（度） */
static volatile float    s_sine_freq_hz;    /* 电频率（Hz） */
static volatile float    s_sine_amp;        /* 当前幅值（0~0.95） */
static float             s_sine_amp_tgt;    /* 目标幅值 */
static bool              s_sine_on;         /* 是否在正弦输出（中断里判断） */

/* ---- 正弦启动：对齐 + 频率渐变 ----
 *
 * 为什么必须对齐：
 *   直接以某个频率开始旋转时，转子在哪是随机的。如果初始角度和转子
 *   差了 90° 以上，产生的转矩是反的，电机会先被拽一下、甚至原地抖。
 *   标准做法是先把角度固定住、幅值慢慢加满，让转子被拉到 theta=0 的位置，
 *   对齐完成后再开始旋转 —— 这样每一步的转矩方向都是确定的。
 *
 * 为什么频率要渐变：
 *   开环 I/f 没有位置反馈，磁场频率超过转子能跟上的速度就滑差失步
 *   （实测 15Hz 以上比值掉到 0.47，明显开始打滑）。
 *   必须从低频慢慢加，边加边确认霍尔边沿还能跟上。 */
static float             s_sine_freq_tgt;   /* 目标电频率 */
static uint32_t          s_sine_align_ms;   /* 对齐倒计时（0=已开始旋转） */

#define SINE_ALIGN_MS       600U    /* 对齐时长：让转子充分停到 theta=0 */
#define SINE_AMP_RAMP       2.0e-5f /* 幅值每拍增加量（10kHz → 0.2/s） */

/* -------------------------------------------------------------------------- */
/* 内部函数                                                                    */
/* -------------------------------------------------------------------------- */

/* 按当前 step 和 duty 输出 */
static void bldc_apply_step(uint8_t step, uint16_t duty)
{
    if ((step < 1U) || (step > 6U))
    {
        return;
    }

    /* ⚠️ 必须先打开主输出（MOE）。
     *
     * hal_mpwm_all_off() 会清 MOE，而六路门极信号在 MOE=0 时全部无效 ——
     * 如果这里不重新打开，功率管永远不开关，表现为"三相测不到 PWM"。
     *
     * 旧工程在 apply_step 里每次都调一次 enable(true)，就是防这个。 */
    hal_mpwm_output_enable(true);

    /* 三相原子写入（内部会关中断，避免中断插入造成两相直通） */
    (void)hal_mpwm_set_three(s_pattern[step].u,
                             s_pattern[step].v,
                             s_pattern[step].w,
                             duty);
}

/* 进入故障态：关输出、关驱动 */
static uint16_t s_ocp_cnt;           /* 过流连续计数（ms）*/

/* ---- 故障诊断：记录哪条保护动作、当时的电流和转速 ----
 *
 * 高速测试时"跑到 5000rpm 就跳闸"，光看 flt=0 判断不了是
 * DRV 硬件故障、软件过流还是堵转误判。这个记录就是用来看清那个的。 */
#define FLT_DRV_HW      1
#define FLT_OCP_50A     2
#define FLT_STALL       3
#define FLT_OVERTEMP    4
#define FLT_UVLO        5
#define FLT_OPENLOOP    6
#define FLT_OCP_FAST    7

volatile int32_t s_fault_code;
volatile int32_t s_fault_ipeak;
volatile int32_t s_fault_rpm;

static void bldc_areset_on_fault(int32_t code);

static void bldc_enter_fault(void)
{
    /* 告诉自动恢复模块"刚刚跳闸了、原因是什么" */
    bldc_areset_on_fault(s_fault_code);

    /* ⚠️ 必须先清掉各模式的运行标志，再关硬件。
     *
     * 否则 25kHz 中断里的 bldc_foc_step / 正弦输出还会继续跑、
     * 继续往已关闭的输出写 CCR —— 虽然 MOE=0 时不会真的驱动，
     * 但状态是乱的：下一次启动时可能带着旧的 PI 积分和角度。 */
    s_foc_on  = false;
    s_sine_on = false;

    s_foc_iq_ref_tgt = 0.0f;
    s_foc_iq_ref     = 0.0f;
    s_foc_integ_vd   = 0.0f;
    s_foc_integ_vq   = 0.0f;
    s_foc_omega      = 0.0f;
    s_foc_omega_tgt  = 0.0f;

    hal_mpwm_all_off();
    hal_drv8323_enable(false);

    s_state = BLDC_STATE_FAULT;
    s_step  = 0U;
    s_ocp_cnt = 0U;
}

/* -------------------------------------------------------------------------- */
/* 对外接口                                                                    */
/* -------------------------------------------------------------------------- */

bool bldc_init(void)
{
    if (!hal_mpwm_init())
    {
        return false;
    }

    /* 上电默认：驱动关闭、输出全关 */
    hal_drv8323_enable(false);
    hal_mpwm_all_off();

    s_state          = BLDC_STATE_IDLE;
    s_step           = 0U;
    s_duty           = 0U;
    s_commutations   = 0U;
    s_last_hall_step = 0U;

    return true;
}

bool bldc_start(uint16_t duty)
{
    uint16_t align_duty;

    /* 已经在运行就不重复启动（否则对齐会把正在转的电机拽停） */
    if ((s_state == BLDC_STATE_ALIGN) || (s_state == BLDC_STATE_RUN))
    {
        /* 如果是从调试模式切过来的，先清掉手工标志 */
        s_manual_mode = false;
        s_scan_on     = false;
        return true;
    }

    /* 正常启动前也要清手工模式（可能上一次调试后没清干净） */
    s_manual_mode = false;
    s_scan_on     = false;

    /* 每次启动清零统计，否则 comm 会累积上一次的数字，
     * 看不出来这次到底换相了多少次（调试时被这个坑过一次）。 */
    s_commutations = 0U;

    /* 1) 打开 DRV8323H 并使能输出
     *
     * 顺序很重要：先使能 DRV（让它的电流运放工作、栅极驱动上电），
     * 再开 MOE。反过来会出现"MOS 已经开关了但 DRV 的电荷泵还没建立"，
     * 上管驱动不足，可能半导通发热。 */
    hal_drv8323_enable(true);
    HAL_Delay(2U);              /* 等 DRV 内部电荷泵稳定 */

    /* 2) 校准电流运放（此时还没有电流，正好校零点）
     * 失败不阻止启动 —— 只是电流读数会偏，电机照样能转。 */
    (void)hal_drv8323_calibrate();

    /* 3) 检查 DRV 有没有报故障 */
    if (hal_drv8323_fault())
    {
        bldc_enter_fault();
        return false;
    }

    /* 4) 进入对齐态：给 step 1 的固定矢量，把转子拉到确定位置
     *
     * 对齐占空比取 "传入值" 和 "上限" 里较小的那个 —— 低阻电机
     * （R≈0.04Ω）在 20% 占空比下电流就能到 100A 以上。 */
    align_duty = (duty > BLDC_ALIGN_DUTY_MAX) ? BLDC_ALIGN_DUTY_MAX : duty;

    if (align_duty < 100U)
    {
        align_duty = 100U;      /* 太小拉不动转子 */
    }

    bldc_apply_step(1U, align_duty);
    hal_mpwm_output_enable(true);

    s_step     = 1U;
    s_duty     = align_duty;
    s_align_ms = BLDC_ALIGN_MS;
    s_state    = BLDC_STATE_ALIGN;

    return true;
}

void bldc_stop(void)
{
    s_manual_mode = false;      /* 退出手工模式，否则下次 !EN 不生效 */
    s_scan_on     = false;

    /* 关正弦输出 —— 必须在关 MOE 之前清标志，
     * 否则中断里还会继续往已关闭的输出写 CCR。 */
    s_sine_on = false;
    s_foc_on  = false;

    /* 电流环的积分和参考也一起清，避免下次启动带着残留 */
    s_foc_iq_ref_tgt = 0.0f;
    s_foc_iq_ref     = 0.0f;
    s_foc_integ_vd   = 0.0f;
    s_foc_integ_vq   = 0.0f;
    s_foc_omega      = 0.0f;
    s_foc_omega_tgt  = 0.0f;

    /* 启动状态机也复位，否则下次 !START 会接着上次的阶段跑 */
    s_start_state    = FOC_START_IDLE;
    s_start_ms       = 0U;

    /* 转速环退出 */
    s_speed_mode     = false;
    s_speed_integ    = 0.0f;
    s_speed_rpm_ramp = 0.0f;
    s_speed_rpm_now  = 0.0f;
    s_speed_zero_ms  = 0U;
    s_start_retry    = 0U;

    /* 测速状态清零。
     * 不清的话停机瞬间还会残留上一次的 s_erpm，
     * 上位机会看到一个不该有的转速，然后过 200ms 才归零。 */
    s_erpm         = 0;
    s_ep_acc_us    = 0U;
    s_dt_idx       = 0U;
    s_dt_cnt       = 0U;
    (void)memset(s_dt_hist, 0, sizeof(s_dt_hist));
    s_ep_cnt       = 0U;
    s_ep_period_us = 0UL;

    hal_mpwm_all_off();
    hal_drv8323_enable(false);

    s_state = BLDC_STATE_IDLE;
    s_step  = 0U;
    s_duty  = 0U;
    s_align_ms = 0U;
}

void bldc_set_duty(uint16_t duty)
{
    /* ⚠️ 全局硬上限：3%（300/10000）。
     *
     * 六步换相和正弦模式都是**电压开环** —— 占空比直接决定加在绕组上的
     * 电压，没有任何电流反馈。本电机相电阻只有约 0.013Ω：
     *   1% 占空比 ≈ 12A      2% ≈ 25A      3% ≈ 37A      5% ≈ 62A
     * 之前允许到 100%，`!DUTY,2000` 就能直接几百安烧板。
     *
     * 需要更大电流时必须走 !FOC 电流闭环（那里有真实反馈和 15A 上限）。 */
    if (duty > 300U)
    {
        duty = 300U;
    }

    if (duty > MPWM_DUTY_MAX)
    {
        duty = MPWM_DUTY_MAX;
    }

    s_duty = duty;

    /* RUN / OPENLOOP / SINE 状态都实时响应油门。
     * ALIGN 阶段改占空比会破坏对齐（转子被重新拽动），所以忽略。 */
    if (s_state == BLDC_STATE_SINE)
    {
        /* 正弦模式下 duty 直接映射成调制幅值。
         * ⚠️ 上限同样是 3%：这是电压开环，对 0.013Ω 电机 3% 已是极限。 */
        float amp = (float)duty / (float)MPWM_DUTY_MAX;

        if (amp < 0.005f) { amp = 0.005f; }
        if (amp > 0.030f) { amp = 0.030f; }

        s_sine_amp_tgt = amp;
    }
    else if ((s_state == BLDC_STATE_RUN) || (s_state == BLDC_STATE_OPENLOOP))
    {
        hal_mpwm_set_duty(duty);
    }
}

/* ========================================================================== */
/* 运行时保护                                                                  */
/* ========================================================================== */
/* ⚠️ 之前完全没有运行时保护，只有启动那一刻查一次 nFAULT —— 这是严重缺陷：
 *
 *   1. 运行时 DRV 报故障（过流/过温/欠压）不会停机，继续顶着输出；
 *   2. 没有软件过流判断，电流环失控或角度错时电流能冲到几十安；
 *   3. 没有过温判断，MOS 烫了也不知道；
 *   4. s_manual_mode 分支和 switch 里的 FOC 状态都绕过所有检查。
 *
 * 现在把保护放在 bldc_tick_1ms 的**最前面**，任何非 IDLE/FAULT 状态都先过一遍。
 *
 * 阈值取的都是偏保守的值（这个电机额定 83A，但现在还在调试，
 * 一旦超限就停机比烧板子好）。 */
#define PROT_OCP_MA         50000    /* 过流：任一相超过 50A（运转时允许到这个值）*/
#define PROT_OCP_HOLD_MS    5U       /* 连续超限 5ms 才动作（躲开换相尖峰） */

/* ---- 堵转保护 ----
 *
 * 需求是"运转时 50A 以内都可以，但不能大电流长时间堵转"。
 * 所以光看电流不够 —— 50A 运转是正常的，50A 堵转几秒就烧。
 * 真正的判据是"大电流 + 转子不转"：
 *
 *   电流 > 15A 且 霍尔连续 250ms 没有变化  →  判定堵转，立即跳闸
 *
 * 250ms 是按最慢转速留的余量：低速时霍尔边沿间隔会变长，
 * 但只要转子真的在转，250ms 内一定会有边沿。
 * 250ms 都没有边沿，那一定是卡住了。 */
#define PROT_STALL_MA       15000    /* 判定堵转的电流门槛 */
#define PROT_STALL_MS       250U     /* 霍尔多久不动算堵转 */

#define PROT_OTP_DC         750      /* 过温：75.0℃ */
#define PROT_UVLO_MV        18000    /* 欠压：18V */

static uint16_t s_stall_ms;          /* 大电流下霍尔不动的时长（ms）*/
static uint32_t s_stall_edge_ref;    /* 堵转判定用的边沿计数基准 */

/* 25kHz 快速过流的连续计数（见 bldc_foc_step 里的用法） */
static uint16_t s_foc_ocp_cnt;

/* ========================================================================== */
/* 一键启动：开环拖起来 → 霍尔接管                                              */
/* ========================================================================== */
/* ⚠️ 为什么不能直接上霍尔闭环：
 *
 *   实测直接 !FOC → !HALLON → !IQ,6000，6 次里只有 1 次能转起来。
 *   原因：阶跃角度只有 6 个离散值（霍尔扇区中心），静止时误差可达 ±30°。
 *   q 轴矢量偏了这个角度后，转矩只剩 cos(30°)=0.87 甚至更少，
 *   而且转子停在齿槽最低点，静摩擦也最大 —— 推不动，卡死。
 *
 * 实测可靠的做法（3/3 成功）：
 *   1. 先用**开环推进**（I/f，磁场按固定频率转）把转子慢慢拖起来。
 *      实测开环到 erpm≈35 时，霍尔已经在 4 个状态间变化 —— 转子确实在转，
 *      此时"转子位置"和"磁场位置"已经同步了。
 *   2. 再切霍尔闭环。切换瞬间 erpm 从 35 跳到 3345，
 *      因为闭环下 θ 跟随真实转子位置，q 轴矢量始终垂直于转子磁场，
 *      产生最大转矩，转子自然加速到"转矩 = 负载"的平衡转速。
 *
 * 下面用状态机实现，跑在 1ms 节拍里（不能阻塞 25kHz 中断）。 */
/* ---- 开环阶段的时间窗口 ----
 *
 * ⚠️ 开环拖动这个阶段现在基本被砍掉了 —— 实测它根本拖不动转子。
 *
 * 演进过程：
 *
 *   第一版：固定等 2500ms 再切闭环。启动要 8 秒，其中 2.5 秒纯等待。
 *
 *   第二版：改成"边沿数 >= 3 就提前切，最多等 1100ms"。快了些，
 *          但跟踪轨迹发现前 800ms 转速一直是 0 —— 1100ms 内霍尔边沿
 *          连 3 个都没攒够，说明转子压根没转。
 *
 *          原因：1800°/s 的电频率只有 5Hz，对 7 对极电机才 43rpm 机械转速，
 *          这个速度下的电磁转矩远小于静摩擦 + 齿槽转矩。
 *
 *   第三版（当前）：开环只留 60~300ms，作用只剩下"让电流建立起来"。
 *
 *          依据：切到霍尔闭环后 570ms 就能加速到 720rpm —— 闭环自启动
 *          本来就很有效。静止时给 q 轴电流就有转矩把转子推走，转子一动
 *          霍尔角度就更新，接着推，这就是自启动，根本不需要开环拖。
 *
 *          万一真的拖不动（卡死、接线错），闭环阶段有堵转保护会跳闸
 *          （>15A 且霍尔 250ms 不动），安全性不依赖开环这一段。 */
#define FOC_START_OPENLOOP_MS_MIN   500U    /* 最早切换：等开环加速走完（约 0.4 秒）*/
#define FOC_START_EDGES_READY       2U     /* 1 个边沿就够确认转子在动 */
#define FOC_START_OPENLOOP_MS       900U    /* 最晚放手 */


/* 开环推进速度（度/秒，电角度）
 *
 * ⚠️ 这个值要**慢**，不是快 —— 它的唯一作用是打破转子死点。
 *
 * 试过快转（1800°/s = 5Hz = 43rpm 机械）：转子完全跟不上，
 * 1100ms 内霍尔边沿一个都攒不到，那段等待全是浪费。
 * 因为 43rpm 太慢、电磁转矩不足以克服静摩擦和齿槽；而磁场又转得
 * 比转子能力快，转子"跳一步停一步"，平均转矩接近 0。
 *
 * 改成 400°/s（1.1Hz = 9.6rpm 机械）：
 *   磁场慢慢转，转子有充分时间跟上去，转矩方向始终正确。
 *   200~400ms 内就能确认转子在动，然后切闭环。
 *
 * 为什么必须有这一步、不能直接闭环：
 *   转子静止时如果是"恰好停在 d 轴"的死点（转矩 = Kt·iq·sin(θ误差)，
 *   误差为 0 时转矩也是 0），直接给 q 轴电流也推不动。
 *   开环推进让磁场自己扫过一圈，必能扫出死点。
 *   （实测：把开环砍到 60ms 时，1500rpm 那次就卡死了 —— 电流还没建立
 *    到 3A，扫不动死点，转速掉到 0 再没起来。） */
/* ---- 开环拖动：从慢到快，真正把转子"带"起来 ----
 *
 * ⚠️ 这里踩过两次坑，值得记下来：
 *
 *   第一次：FOC_START_OMEGA = 1800°/s 固定
 *     → 磁场转得比转子快，转子"跳一步停一步"，一个霍尔边沿都攒不到，
 *       启动要 8~11 秒。结论：开环不能一上来就快。
 *
 *   第二次：改成 400°/s（很慢）
 *     → 转子能跟上，但 400°/s 只相当于 9.5rpm！磁场爬得极慢，
 *       开环阶段结束时转子还没建立稳定的旋转方向。
 *       切闭环后转速在 135~442rpm 之间乱跳（实测），永远上不去。
 *
 *   正确做法（现在）：**斜坡加速**。
 *     起始 400°/s（够慢，转子能跟上），按 FOC_START_ACCEL 逐步升到
 *     FOC_START_OMEGA_END（25200°/s ≈ 600rpm）。
 *     这样磁场是"平稳地变快"，转子一路跟着加速，出开环时已经有
 *     600rpm 的稳定转速，切闭环自然平滑 —— 这就是"无感启动"的体感。 */
#define FOC_START_OMEGA_START   400.0f        /* 起始角速度（°/s）*/
#define FOC_START_OMEGA_END     25200.0f      /* 开环目标（°/s，约 600rpm 机械）*/
#define FOC_START_ACCEL         60000.0f      /* 角加速度（°/s²），约 0.4 秒走完 */
#define FOC_START_OMEGA         400.0f         /* 兼容旧代码：初始值 */




/* 保护检查。返回 true 表示已进入 FAULT，调用方应立即 return。 */
static bool bldc_protect_check(void)
{
    meas_t m;
    int32_t ipeak;

    /* 1. DRV8323 硬件故障（过流、过温、欠压、MOS 短路都会拉低 nFAULT） */
    if (hal_drv8323_fault())
    {
        bldc_enter_fault();
        return true;
    }

    if (!meas_update(&m) || !m.ok)
    {
        return false;       /* 这一帧不可信，跳过软件判断，但不能因此放过硬件故障 */
    }

    /* 2. 软件过流：取三相绝对值最大的那一相 */
    ipeak = m.ia_ma;

    if (m.ib_ma > ipeak) { ipeak = m.ib_ma; }
    if (m.ic_ma > ipeak) { ipeak = m.ic_ma; }

    if (ipeak < 0) { ipeak = -ipeak; }

    if (m.ib_ma < 0 && (-m.ib_ma) > ipeak) { ipeak = -m.ib_ma; }
    if (m.ic_ma < 0 && (-m.ic_ma) > ipeak) { ipeak = -m.ic_ma; }

    if (ipeak > PROT_OCP_MA)
    {
        /* 要求连续超限若干毫秒，避免换相/采样瞬间的尖峰误触发 */
        if (++s_ocp_cnt >= PROT_OCP_HOLD_MS)
        {
            s_ocp_cnt     = 0U;
            s_fault_code  = FLT_OCP_50A;
            s_fault_ipeak = ipeak;
            s_fault_rpm   = (int32_t)s_speed_rpm_now;
            bldc_enter_fault();
            return true;
        }
    }
    else
    {
        s_ocp_cnt = 0U;
    }

    /* 3. 堵转保护：大电流 + 霍尔不变化
     *
     * 这是本板最重要的一条保护。50A 运转是允许的，
     * 但 50A 堵转几秒就能把 MOS 和分流电阻烧掉
     * （实测堵转时电流只受 0.013Ω 限制，能冲到几十安而且不衰减）。
     *
     * 判据：电流超过 15A，同时霍尔边沿计数在 250ms 内没有增长。 */
    if (ipeak > PROT_STALL_MA)
    {
        uint32_t edges = s_hall_edges;

        if (edges == s_stall_edge_ref)
        {
            /* 转子没动：计时 */
            if (++s_stall_ms >= PROT_STALL_MS)
            {
                s_stall_ms    = 0U;
                s_fault_code  = FLT_STALL;
                s_fault_ipeak = ipeak;
                s_fault_rpm   = (int32_t)s_speed_rpm_now;
                bldc_enter_fault();
                return true;
            }
        }
        else
        {
            /* 转子在转（有边沿）：清零重来 */
            s_stall_edge_ref = edges;
            s_stall_ms       = 0U;
        }
    }
    else
    {
        s_stall_ms       = 0U;
        s_stall_edge_ref = s_hall_edges;
    }

    /* 4. 过温 */
    if (m.temp_dc > PROT_OTP_DC)
    {
        bldc_enter_fault();
        return true;
    }

    /* 5. 欠压（母线跌太多时继续输出会让电流失控） */
    if (m.vbus_mv < PROT_UVLO_MV)
    {
        bldc_enter_fault();
        return true;
    }

    return false;
}

void bldc_tick_1ms(void)
{
    uint8_t hall_step;

    /* ---- 保护检查最先执行 ----
     *
     * 必须放在 manual_mode / switch 之前：那些分支里有大量 return，
     * 放后面等于给调试模式和 FOC 模式开了后门，出事时不停机。 */
    if ((s_state != BLDC_STATE_IDLE) && (s_state != BLDC_STATE_FAULT))
    {
        if (bldc_protect_check())
        {
            return;
        }
    }
    else
    {
        s_ocp_cnt        = 0U;
        s_stall_ms       = 0U;
        s_stall_edge_ref = s_hall_edges;
    }

    /* 一键启动的状态机（开环拖 → 切霍尔闭环） */
    bldc_start_tick();

    /* 转速环（外环）。只在转速模式且电流环运行时才真的动。 */
    bldc_speed_tick();

    /* 一键自动标定的状态机 */
    bldc_autocal_tick();

    /* 故障自动恢复 */
    bldc_areset_tick();

    /* 按扇区统计 iq（诊断 1 倍频脉动）*/
    if (s_tbq_rec && (s_tbq_idx < TBQ_LEN))
    {
        uint8_t hs = hal_hall_step();

        if ((hs >= 1U) && (hs <= 6U))
        {
            int32_t v = (int32_t)s_foc_iq_filt;

            if (v >  32767) { v =  32767; }
            if (v < -32768) { v = -32768; }

            s_tbq_step[s_tbq_idx] = hs;
            s_tbq_iq[s_tbq_idx]   = (int16_t)v;

            v = (int32_t)s_foc_id_filt;
            if (v >  32767) { v =  32767; }
            if (v < -32768) { v = -32768; }
            s_tbq_id[s_tbq_idx]   = (int16_t)v;

            ++s_tbq_idx;

            if (s_tbq_idx >= TBQ_LEN)
            {
                s_tbq_rec = false;
            }
        }
    }

    /* ---- 手工模式：完全接管输出，不读霍尔 ----
     *
     * 手工模式有两种：
     *   1. s_scan_on  ：每 500ms 自动下一步，慢速旋转
     *   2. 单步保持   ：一直输出命令指定的那一步
     *
     * 两种都必须让 tick **完全不碰霍尔**，否则会和调试命令打架
     * （详见 s_manual_mode 的说明）。 */
    if (s_manual_mode)
    {
        if (s_scan_on)
        {
            if (++s_scan_ms >= s_scan_interval_ms)
            {
                s_scan_ms = 0U;

                s_scan_step = (s_scan_step >= 6U) ? 1U : (uint8_t)(s_scan_step + 1U);

                bldc_apply_step(s_scan_step, s_duty);
                s_step = s_scan_step;
                s_commutations++;
            }
        }

        /* 单步保持模式：什么都不做，输出保持不变 */

        return;
    }

    switch (s_state)
    {
    case BLDC_STATE_ALIGN:
        /* 对齐倒计时。到时间后转入 RUN，并把当前霍尔位置作为起始步。 */
        if (s_align_ms > 0U)
        {
            s_align_ms--;
        }
        else
        {
            /* 对齐结束 → 进入开环启动
             *
             * 不能直接切闭环：对齐把转子拉到了死点，霍尔不再变化，
             * 而闭环是"霍尔变了才换"，于是永远等不到换相（实测 comm 恒为 0）。
             * 先用固定频率强制推进，等转起来、霍尔出边沿再切闭环。 */
            /* 开环启动的占空比要够大才能克服静摩擦和死区。
             * 本板电机 R≈0.04Ω，1% 占空比只有约 3A，
             * 而静摩擦 + 驱动死区在低占空比下会吃掉大部分有效电压。 */
            uint16_t run_duty = (s_duty < OL_MIN_DUTY) ? OL_MIN_DUTY : s_duty;
            uint8_t  out_step;

            hall_step = hal_hall_step();

            out_step = (hall_step >= 1U) ? s_hall_step_to_out[hall_step] : 1U;

            s_duty           = run_duty;
            s_step           = out_step;
            s_last_hall_step = (hall_step >= 1U) ? hall_step : 0U;

            /* 开环从 **固定的 step 1** 开始，和 !SCAN 完全一样。
             *
             * 不要从"对齐后霍尔对应的步"开始 —— 实测那样会失步：
             *   !SCAN 固定从 step 1 起步时，电机在所有间隔（500ms~10ms）
             *   都能稳定跟随；而开环从霍尔步起步时，一进 RUN 就停住。
             *
             * 原因：从 1 开始相当于先把转子"拉"到确定位置再逐步推，
             * 每次推进的相位关系都一致；而从霍尔当前位置起步时，
             * 第一个矢量和转子的相对相位是随机的，可能正好在死点附近，
             * 推不动就直接失步了。 */
            s_ol_step        = 1U;
            s_ol_interval_ms = OL_START_MS;
            s_ol_timer_ms    = 0U;
            s_ol_total_ms    = 0U;

            /* 自适应调速的基准点清零 */
            s_ol_comm_prev   = s_commutations;
            s_ol_edge_prev   = s_hall_edges;
            s_ol_check_ms    = 0U;

            bldc_apply_step(s_ol_step, run_duty);

            s_state = BLDC_STATE_OPENLOOP;
        }
        break;

    case BLDC_STATE_OPENLOOP:
        /* ---- 开环强制推进：不依赖霍尔，按固定节拍一步步换 ----
         *
         * 递减方向推进（7→6→5→...）和本板的霍尔正序一致。 */
        if (hal_drv8323_fault())
        {
            bldc_enter_fault();
            break;
        }

        s_ol_total_ms++;

        /* 超时保护：这么久还没等到霍尔边沿，说明起不来（负载太重、
         * 加速太快、或者相序不对），停机而不是一直灌电流。 */
        if (s_ol_total_ms > OL_TIMEOUT_MS)
        {
            bldc_enter_fault();
            break;
        }

        /* 霍尔出现变化，且开环已经跑够时间 → 切闭环
         * （OL_CLOSE_LOOP_EN 目前是 0，纯开环运行，原因见宏定义处） */
        hall_step = hal_hall_step();

#if OL_CLOSE_LOOP_EN
        if ((s_ol_total_ms >= OL_MIN_RUN_MS) &&
            (hall_step >= 1U) && (hall_step <= 6U) &&
            (hall_step != s_last_hall_step))
        {
            /* 切闭环时不要立刻换相，输出保持开环的最后一步，
             * 避免突然换相产生冲击导致失速。 */
            s_last_hall_step = hall_step;
            s_step           = s_ol_step;

            s_state = BLDC_STATE_RUN;
            break;
        }
#else
        (void)hall_step;
#endif

        /* 按当前间隔推进换相步 */
        if (++s_ol_timer_ms >= s_ol_interval_ms)
        {
            s_ol_timer_ms = 0U;

            /* 递增推进：1 → 2 → 3 → ... → 6 → 1
             *
             * 方向依据 !SCAN 实测：输出步**递增**时电机朝正方向转，
             * 同时霍尔步递减（5→4→3→2→1→6）。 */
            s_ol_step = (s_ol_step >= 6U) ? 1U : (uint8_t)(s_ol_step + 1U);

            bldc_apply_step(s_ol_step, s_duty);
            s_step = s_ol_step;

            /* 开环推进也计入换相数，方便从 comm 增长率看开环是否在跑 */
            s_commutations++;
        }

        /* ---- 每 100ms 做一次自适应调速 ----
         *
         * 比较"这 100ms 推进了多少次换相"和"真实霍尔边沿来了多少次"。
         * 正常跟随应该 1:1（推进一次 = 转子转 60° = 霍尔变一次）。 */
        if (++s_ol_check_ms >= 100U)
        {
            uint32_t dc = s_commutations - s_ol_comm_prev;
            uint32_t de = s_hall_edges     - s_ol_edge_prev;

            s_ol_check_ms  = 0U;
            s_ol_comm_prev = s_commutations;
            s_ol_edge_prev = s_hall_edges;

            if (dc > 0U)
            {
                /* de/dc >= 0.8 认为跟得上（留 20% 容差给霍尔抖动/漏采样） */
                if ((de * 10U) >= (dc * 8U))
                {
                    /* 跟得上 → 提速（间隔减小），下限 OL_MIN_MS */
                    if (s_ol_interval_ms > OL_MIN_MS)
                    {
                        s_ol_interval_ms--;
                    }
                }
                else
                {
                    /* 跟不上 → 减速（间隔加大），防止空转打滑 */
                    if (s_ol_interval_ms < 300U)
                    {
                        s_ol_interval_ms++;
                    }
                }
            }
        }
        break;

    case BLDC_STATE_RUN:
        /* 1) 故障检测：DRV 报错立刻停机 */
        if (hal_drv8323_fault())
        {
            bldc_enter_fault();
            break;
        }

        /* 2) 按霍尔换相
         *
         * 只在"霍尔步发生变化"时换一次 —— 不能每个节拍都无条件换，
         * 那样会把已经建立的电流路径反复打断，转矩反而变小。 */
        hall_step = hal_hall_step();

        /* 加相位偏移（调试用，正常应该是 0） */
        if ((hall_step >= 1U) && (hall_step <= 6U) && (s_hall_offset != 0U))
        {
            int32_t h = ((int32_t)hall_step - 1) + (int32_t)s_hall_offset;

            while (h < 0)
            {
                h += 6;
            }

            hall_step = (uint8_t)((h % 6) + 1);
        }

        if ((hall_step >= 1U) && (hall_step <= 6U) && (hall_step != s_last_hall_step))
        {
            /* 霍尔步 → 输出步（见 s_hall_step_to_out 的说明：
             * 直接输出霍尔步会让矢量对准转子自身、转矩为零，
             * 必须超前一步才会产生转矩） */
            uint8_t out_step = s_hall_step_to_out[hall_step];

            s_last_hall_step = hall_step;
            s_step           = out_step;
            s_commutations++;

            bldc_apply_step(out_step, s_duty);
        }
        break;

    case BLDC_STATE_IDLE:
    case BLDC_STATE_FAULT:
    default:
        /* 什么都不做，输出已经关掉了 */
        break;
    }
}
bldc_state_t bldc_state(void)
{
    return s_state;
}

uint8_t bldc_step(void)
{
    return s_step;
}

uint16_t bldc_duty(void)
{
    return s_duty;
}

uint32_t bldc_commutations(void)
{
    return s_commutations;
}

const char *bldc_state_name(void)
{
    switch (s_state)
    {
    case BLDC_STATE_IDLE:  return "IDLE";
    case BLDC_STATE_ALIGN: return "ALIGN";
    case BLDC_STATE_OPENLOOP: return "OPENLOOP";
    case BLDC_STATE_RUN:   return "RUN";
    case BLDC_STATE_SINE:  return "SINE";
    case BLDC_STATE_FOC:   return "FOC";
    case BLDC_STATE_FAULT: return "FAULT";
    default:               return "?";
    }
}

/* -------------------------------------------------------------------------- */
/* 调试：手工换相                                                              */
/* -------------------------------------------------------------------------- */

bool bldc_debug_step(uint8_t step, uint16_t duty)
{
    if ((step < 1U) || (step > 6U))
    {
        return false;
    }

    /* ⚠️ 六步换相是电压开环，占空比必须卡在 3%（300/10000）。
     *
     * 之前这里对 duty 完全不限制，`!STEP,1,5000` 就是 50% 占空比、
     * 12V 线电压加在 0.013Ω 电机上 —— 直接几百安烧板。
     * 本函数是 !STEP 的唯一入口，就在这里兜住。
     *
     * 需要更大电流请用 !FOC（电流闭环，有自己的 15A 上限）。 */
    if (duty > 300U)
    {
        duty = 300U;
    }

    /* 第一次进来时打开 DRV（和对齐流程一样） */
    if (s_state != BLDC_STATE_RUN)
    {
        hal_drv8323_enable(true);
        HAL_Delay(2U);
    }

    /* ⚠️ 先进入手工模式，让 1ms 中断停止按霍尔换相。
     * 否则中断每毫秒会把这里刚设的步改掉，表现为高频震动。 */
    s_manual_mode = true;
    s_scan_on     = false;

    bldc_apply_step(step, duty);

    s_step  = step;
    s_duty  = duty;
    s_state = BLDC_STATE_RUN;

    return true;
}

void bldc_debug_scan(bool enable, uint16_t interval_ms)
{
    if (enable)
    {
        s_manual_mode = true;
        s_scan_on     = true;
        s_scan_ms     = 0U;
        s_scan_step   = 1U;
        s_commutations = 0U;

        /* 间隔太小时 1ms 节拍根本来不及，强制最小 2ms */
        s_scan_interval_ms = (interval_ms < 2U) ? 2U : interval_ms;

        if (s_duty == 0U)
        {
            s_duty = 200U;      /* 2%（约 25A）；上限由 bldc_set_duty 卡在 3% */
        }

        /* 电压开环，硬上限 3% */
        if (s_duty > 300U)
        {
            s_duty = 300U;
        }

        hal_drv8323_enable(true);
        HAL_Delay(2U);
        bldc_apply_step(s_scan_step, s_duty);

        s_state = BLDC_STATE_RUN;
    }
    else
    {
        s_scan_on     = false;
        s_manual_mode = false;
        bldc_stop();
    }
}

void bldc_debug_offset(uint8_t offset)
{
    s_hall_offset = (offset > 5U) ? 5U : offset;

    /* 强制下一次 tick 重新换相（清掉"上次步"让比较失效） */
    s_last_hall_step = 0U;
}

uint8_t bldc_debug_offset_get(void)
{
    return s_hall_offset;
}

/* -------------------------------------------------------------------------- */
/* 10kHz 霍尔采样：测边沿和电转速                                              */
/* -------------------------------------------------------------------------- */

/* 采一个波形点。
 *
 * 放在 25kHz 中断入口（而不是 bldc_foc_step 里）的原因：
 *   bldc_foc_step 只在 FOC 闭环时跑。而调波形时经常是
 *   "静止状态用 !VEC 给固定矢量"看直流是否干净 —— 那时 FOC 没开，
 *   记录代码根本不会执行，!WAVE 永远返回 0 点。
 *   实测踩到：!VEC 之后发 !WAVE，len=0。
 *
 * 开销：只有 s_wave_rec 为真时才读 ADC，平时零开销。
 * 读 ADC 有竞态校验（读两次比对），和 bldc_foc_step 里的读互不影响。 */
static void bldc_wave_sample(void)
{
    uint16_t raw[ADC_IDX_MAX];
    float ia;
    float ib;
    float ic;
    int32_t v;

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
    }
}

void bldc_hall_tick_10k(void)
{
    uint8_t  hall = hal_hall_step();
    uint32_t now  = bsp_now_us();
    uint32_t dt;

    s_sine_tick_cnt++;

    /* ---- 波形记录（示波器模式）----
     *
     * 放在最前面、且在任何模式判断之前：不管当前是 FOC 闭环、
     * 正弦开环、!VEC 固定矢量还是静止，只要有人在抓就记录。
     *
     * 记满 256 点自动停。 */
    if (s_wave_rec && (s_wave_idx < FOC_WAVE_LEN))
    {
        bldc_wave_sample();

        if (s_wave_idx >= FOC_WAVE_LEN)
        {
            s_wave_rec = false;
        }
    }

    /* ---- FOC 电流环优先 ----
     * 电流环开着时由它独占三相输出（它自己算占空比），
     * 正弦开环那一套不能同时跑，否则两者会互相覆盖 CCR。 */
    if (s_foc_on)
    {
        bldc_foc_step();
    }

    /* ---- 正弦输出（10kHz）----
     *
     * 放在这里而不是 1ms 节拍，是因为角度必须平滑推进：
     * 10kHz 下每拍推进 100µs 对应的角度，10000 erpm（167Hz）时每拍只走 6°，
     * 而 1ms 节拍每拍要走 60° —— 那样出来的是阶梯波，震动依旧。
     *
     * 电流环开着时跳过：由 bldc_foc_step 独占输出。 */
    if (s_sine_on && !s_foc_on)
    {
        /* ---- 阶段 1：对齐（角度不动，幅值爬升）----
         *
         * 角度固定在 0，幅值从 0 慢慢加上去，转子被这个静止磁场
         * 拉到确定位置。对齐完成后才允许旋转。 */
        if (s_sine_align_ms > 0U)
        {
            s_sine_align_ms--;

            s_sine_theta = 0.0f;

            /* 对齐阶段幅值也要爬升，否则一开始转矩太小拉不动 */
            if (s_sine_amp < s_sine_amp_tgt)
            {
                s_sine_amp += SINE_AMP_RAMP;

                if (s_sine_amp > s_sine_amp_tgt)
                {
                    s_sine_amp = s_sine_amp_tgt;
                }
            }

            foc_sine_output(s_sine_theta, s_sine_amp);

            return;     /* 对齐期间不测速、不推进 */
        }

        /* ---- 阶段 2：频率渐变加速 ----
         *
         * 从当前频率慢慢往目标频率靠（每 10ms 加 0.5Hz），
         * 给转子跟随的时间。转速上限由用户设的 !SINE,<hz> 决定。 */
        if (s_sine_freq_hz < s_sine_freq_tgt)
        {
            s_sine_freq_hz += 0.05f;     /* 每 100µs 加 0.05Hz → 500Hz/s */

            if (s_sine_freq_hz > s_sine_freq_tgt)
            {
                s_sine_freq_hz = s_sine_freq_tgt;
            }
        }
        else if (s_sine_freq_hz > s_sine_freq_tgt)
        {
            s_sine_freq_hz -= 0.05f;

            if (s_sine_freq_hz < s_sine_freq_tgt)
            {
                s_sine_freq_hz = s_sine_freq_tgt;
            }
        }

        /* 角度推进：Δθ = f × 360° × Δt
         *
         * ⚠️ Δt 必须用**实测的中断周期**，这里踩过两次坑：
         *
         *   坑 1：写成 1.0e-4f（100µs），对应 10kHz 的老配置。
         *   坑 2：以为 25kHz PWM 就是 25kHz 中断，写成 4.0e-5f。
         *
         *   实际是：中心对齐 + RCR=0 时，**上溢和下溢各产生一次更新中断**，
         *   所以中断频率 = 2 × PWM 频率。实测 25kHz PWM 下中断 60545 次/秒
         *   （理论 50000，测量窗口偏差导致偏大），即 Δt ≈ 20µs。
         *
         *   写错 Δt 的后果非常直接：角度按 2.2 倍速度转（!SINE,2 实际输出
         *   4.5Hz），转子跟不上磁场就失步 —— 表现为电流大幅跳变、
         *   电机发出很响的电磁噪声、机身抖动。
         *
         *   当前配置（PWM 25kHz，且 hal_mpwm_init 里把 RCR 设成 1，
         *   所以每两个更新才产生一次事件 → 中断频率 = PWM 频率 = 25kHz）：
         *   Δt = 1/25000 = 4.0e-5
         *
         *   改 PWM 频率时必须同步改这个常量。 */
#define SINE_TICK_DT    4.0e-5f

        s_sine_theta += s_sine_freq_hz * 360.0f * SINE_TICK_DT;

        while (s_sine_theta >= 360.0f)
        {
            s_sine_theta -= 360.0f;
        }

        while (s_sine_theta < 0.0f)
        {
            s_sine_theta += 360.0f;
        }

        /* 幅值继续往目标爬 */
        if (s_sine_amp < s_sine_amp_tgt)
        {
            s_sine_amp += SINE_AMP_RAMP;

            if (s_sine_amp > s_sine_amp_tgt)
            {
                s_sine_amp = s_sine_amp_tgt;
            }
        }
        else if (s_sine_amp > s_sine_amp_tgt)
        {
            s_sine_amp -= SINE_AMP_RAMP;

            if (s_sine_amp < s_sine_amp_tgt)
            {
                s_sine_amp = s_sine_amp_tgt;
            }
        }

        foc_sine_output(s_sine_theta, s_sine_amp);
    }

    /* ---- 霍尔边沿测量（带去抖）---- */
    if (hall != s_hall_last_sample)
    {
        /* 和候选值不同 → 重新计数 */
        if (hall != s_hall_cand)
        {
            s_hall_cand     = hall;
            s_hall_cand_cnt = 1U;
            return;
        }

        s_hall_cand_cnt++;

        /* 连续 3 次（300µs）都读到同一个新值，才确认是真的变化。
         *
         * 从 2 次加到 3 次：2 次（200µs）仍然滤不掉 PWM 耦合的窄脉冲，
         * 实测边沿数仍比理论值大一倍（3Hz 理论 18 边沿/秒，数出 35）。
         * 300µs 对 10000 erpm（每扇区 1ms）来说还有 3 倍余量，够用。 */
        if (s_hall_cand_cnt < 3U)
        {
            return;
        }

        s_hall_last_sample = hall;
        s_hall_cand_cnt    = 0U;
        s_hall_edges++;
    }
    else
    {
        s_hall_cand_cnt = 0U;
        return;         /* 没变化，不处理 */
    }

    /* 无效码（0 或 7）不参与测速，但仍算一次边沿（用于统计） */
    if ((hall < 1U) || (hall > 6U))
    {
        return;
    }

    /* 用 EXTI 记录的精确边沿时刻（如果它是新鲜的）。
     * 时效判断：超过 500µs 说明是旧值（比如霍尔没跳变，中断没触发），
     * 此时用当前时刻作为近似。 */
    {
        uint32_t exti_us = s_hall_exti_us;

        if ((exti_us != 0U) && ((now - exti_us) < 500U))
        {
            now = exti_us;
        }
    }

    dt = now - s_hall_edge_us;
    s_hall_edge_us = now;

    /* ---- 累计 6 个边沿（一个完整电周期）再算转速 ----
     *
     * 单个边沿间隔受噪声和霍尔安装误差影响太大，直接换算会让
     * erpm 乱跳（实测 3Hz 时 102~723，真值 180）。
     * 累计一个电周期后波动小得多，这也是旧工程的做法。
     *
     * ⚠️ 间隔下限必须收紧到 150µs。
     *
     *   原来写 60µs，结果静止时（电机不转、PWM 关闭）霍尔线上的
     *   电源噪声会被当成边沿：几个毛刺间隔都很短（几十 µs），
     *   凑够 6 个就当成"一个电周期"，算出十万级的 erpm，
     *   200ms 后超时归零 —— 上位机曲线上就是周期性的尖峰脉冲。
     *
     *   真实上限：7680rpm × 7 对极 = 53760 erpm 电，
     *   电周期 1.12ms，每扇区约 186µs。所以任何 < 150µs 的间隔
     *   都不可能是真实换相，一定是毛刺。
     *
     * 另外：只要有一个间隔不合理，就把整个周期作废重新累计 ——
     * 不能只跳过它继续累，那样拼出来的"周期"没有物理意义。 */
    if ((dt < HALL_EDGE_MIN_US) || (dt > HALL_EDGE_MAX_US))
    {
        s_ep_acc_us = 0U;       /* 作废本次累计 */
        s_ep_cnt    = 0U;
        return;
    }

    /* ---- 边沿间隔记录（诊断转矩脉动 + 反推扇区宽度）----
     *
     * 记录每个霍尔边沿的**间隔**和**进入的扇区号**。
     *
     * 为什么必须带 step：间隔序列是一串数字，光看数值无法知道
     * "哪一段对应哪个霍尔状态"——序列起点是任意的。带上 step 就能
     * 按扇区归类统计，直接算出每个扇区的真实宽度。
     *
     * 注意：这里记的是"进入 hall 这个扇区用了多久"，
     * 也就是**上一个扇区持续的时间**。所以归类时要算到前一个 step 上。 */
    if (s_hall_dt_rec && (s_hall_dt_idx < HALL_DT_LEN))
    {
        s_hall_dt[s_hall_dt_idx]      = (uint16_t)((dt > 65535U) ? 65535U : dt);
        s_hall_dt_step[s_hall_dt_idx] = s_prev_hall_step;   /* 刚刚结束的那个扇区 */
        ++s_hall_dt_idx;

        if (s_hall_dt_idx >= HALL_DT_LEN)
        {
            s_hall_dt_rec = false;
        }
    }

    /* ---- 扇区法更新 ω（高速用，响应快 6~10 倍）----
     *
     * ⚠️ 历史：早期就是用 width/dt 算 ω，但那时扇区宽度是 6 点粗标定，
     *    误差 13~24%，导致 ω 系统性偏小、插值角度落后于转子，
     *    所以才改成了整圈法（一个电周期永远是 360°，不依赖宽度表）。
     *
     *    现在宽度已经用"霍尔边沿间隔"重新标定过（三个转速一致，误差 <3°），
     *    扇区法可以重新启用 —— 这是达到 5000rpm 的关键。
     *
     * 为什么高速必须用扇区法：
     *    整圈法每圈才更新一次 ω。5000rpm 时电周期 1.714ms，
     *    也就是用的 ω 是 1.714ms 之前测的。转速一旦有 6 倍频脉动，
     *    这个滞后就变成几十度的角度误差 → id 冲到 ±20000mA（实测过）。
     *    扇区法只滞后一个扇区（190~476µs），快 4~9 倍。
     *
     * 精度：时间戳分辨率 1µs，高速时最短扇区约 190µs，
     *    时间误差 0.5% → 角速度误差 0.5% → 扇区内角度误差 <0.5°。
     *
     * 低速仍用整圈法：扇区时间长达几十 ms，噪声和抖动都进来，
     *    而且低速时插值精度本来就不是瓶颈。
     *
     * 分界 50000°/s ≈ 1190rpm。 */
    if ((s_prev_hall_step >= 1U) && (s_prev_hall_step <= 6U) && (dt > 0U))
    {
        float w_inst = (s_sector_width_deg[s_prev_hall_step] * 1.0e6f) / (float)dt;

        /* ⚠️ 触发门槛必须够高，否则低速会被"单次间隔误差"骗进去。
         *
         * 实测踩到的 bug：
         *   500rpm 时正常 ω = 21000°/s，但门槛原来设 50000，
         *   只要有一个霍尔间隔测错（噪声、或者轮询漏拍），
         *   w_inst 就会冲过 50000 触发扇区法。
         *   而扇区法一旦建立，整圈法就被 sector_active 挡住不再更新 ——
         *   于是 ω 卡在错误的大值（实测 54109°/s，是正常值的 2.6 倍），
         *   插值角度超前 2.6 倍，id 冲到 ±2684mA，转矩全废，
         *   转速卡在 426rpm 上不去。
         *
         * 修法两条：
         *   1. 门槛提到 100000°/s（≈2380rpm）—— 5000rpm 的 210000 仍然覆盖
         *   2. 新值必须和当前 ω 相差不超过 ±50%，否则当成噪声丢弃
         *      （真正的转速变化不会在一两个扇区内翻倍） */
        if ((w_inst > 100000.0f) && (w_inst < 400000.0f))
        {
            bool plaus = true;

            if (s_omega_valid && (s_omega_meas > 1.0f))
            {
                float diff = (w_inst > s_omega_meas)
                           ? (w_inst - s_omega_meas)
                           : (s_omega_meas - w_inst);

                if (diff > (s_omega_meas * 0.5f))
                {
                    plaus = false;      /* 跳变太大：噪声，丢弃 */
                }
            }

            if (plaus)
            {
                if (s_omega_sector_valid)
                {
                    /* 轻度低通：单扇区时间有 ±0.5% 抖动，滤一下但不引入明显滞后 */
                    s_omega_meas = (s_omega_meas * 0.6f) + (w_inst * 0.4f);
                }
                else
                {
                    s_omega_meas         = w_inst;
                    s_omega_sector_valid = true;
                }

                s_omega_valid = true;
            }
            /* plaus == false：这一拍的 w_inst 是噪声，直接丢弃，ω 保持不变 */
        }
    }

    /* 自动标定：采集期间按扇区累加持续时间 */
    if ((s_prev_hall_step >= 1U) && (s_prev_hall_step <= 6U))
    {
        bldc_autocal_sample(s_prev_hall_step, dt);
    }

    s_prev_hall_step = hall;

    /* ---- 转速估计：整圈累加（每 6 个边沿更新一次）----
     *
     * ⚠️ 试过改成"滑动窗口，每个边沿都更新"，低速效果非常好
     *    （500rpm 波动 29.7%→1.3%，800~2000rpm 偏差 -7%→0%），
     *    但在 5000rpm 长时间运行时会失控：
     *      第一次：erpm 变 0、霍尔边沿停止增长（转子停转）
     *      第二次：erpm 卡死、iq 顶到 3849mA 但不转（堵转）
     *
     *    理论上滑动窗口和整圈累加完全等价（都是 6 个 dt 之和），
     *    数值上不该有差别。但实测高速下不可靠，原因未查明。
     *    高速是核心功能，不能冒这个险，所以退回整圈累加。
     *
     *    低速的那些改善，后来靠 SPEED_PI_PERIOD_MS（PI 固定 2ms 节拍）
     *    和 SPEED_KI 提高（40→90）拿到了，且没有这个副作用。 */
    s_ep_acc_us += dt;

    if (++s_ep_cnt >= 6U)
    {
        s_ep_period_us = s_ep_acc_us;

        s_ep_acc_us = 0U;
        s_ep_cnt    = 0U;

        /* 一个电周期 = s_ep_period_us，电频率 f = 1e6/period（Hz）
         * erpm = 60 × f = 60e6 / period
         *
         * 周期下限 1.12ms 对应 53760 erpm（7680rpm × 7 对极），
         * 比它更短说明不是真实的机械旋转。 */
        if ((s_ep_period_us >= HALL_PERIOD_MIN_US) &&
            (s_ep_period_us <= HALL_PERIOD_MAX_US))
        {
            s_erpm = (int32_t)(60000000UL / s_ep_period_us);
            s_erpm_valid_ms = bsp_time_ms();
        }
        else
        {
            /* ⚠️ 不要立刻清零 —— 保持上一个有效值，超过 30ms 才真清零。
             *
             *   实测问题：高速时如果有毛刺，或者 6 个间隔都接近下限
             *   150µs（凑起来还不到 1120µs），这里就会算出"周期不合理"。
             *   原来直接 s_erpm = 0，转速环看到转速 0 → 猛给电流 →
             *   下一拍又恢复正常 → 电流来回跳，听感就是"一顿一顿"。
             *
             *   真实情况是"这一拍测不准"，不是"电机停了"。
             *   保持旧值直到 30ms 都测不到（那时才是真的停了，
             *   30ms 对应约 330rpm 以下的一圈时间）。 */
            if ((bsp_time_ms() - s_erpm_valid_ms) > 30U)
            {
                s_erpm = 0;
            }
        }
    }
}

/* ========================================================================== */
/* 霍尔 EXTI 中断：提供微秒级边沿时间戳                                          */
/* ========================================================================== */
/* 为什么必须上中断：
 *
 *   原来霍尔是 10kHz 轮询（100µs 分辨率）。低速时 100µs 相对扇区时间
 *   （几十 ms）可以忽略；但 5000rpm 时一个扇区只有 190~476µs，
 *   100µs 的量化误差就是 21~53% —— 扇区级的角速度完全算不准，
 *   用它做插值会让 id 冲到 ±40000mA（实测过）。
 *
 *   换成 EXTI 双边沿中断后，时间戳来自 DWT 周期计数器（1µs），
 *   误差降到 0.5% 以下。
 *
 * 设计：中断里只记录时间戳，解码仍在 10kHz 的 tick 里做 ——
 * 中断只有几条指令，不会干扰 25kHz 电流环。 */

int32_t bldc_fault_code(void)  { return s_fault_code; }
int32_t bldc_fault_ipeak(void) { return s_fault_ipeak; }
int32_t bldc_fault_rpm(void)   { return s_fault_rpm; }

/* ========================================================================== */
/* 参数持久化                                                                  */
/* ========================================================================== */
/* 把标定表、角度偏移、PI 参数打包存进 Flash，上电自动加载。
 *
 * 为什么重要：以前换电机要改代码重编译（标定表是 const），
 * 角度偏移每次上电清零。有了这个，标定一次就固化了。
 *
 * ⚠️ 保存前必须停机：擦 Flash 时控制器忙，从 Flash 取指会停顿，
 *    25kHz 电流环跟着停几十毫秒 → 转子失控。 */

/* 当前的参数镜像（运行期就是这一份，保存时写出去）*/
static bldc_param_t s_param;

/* 把 s_param 生效到运行变量 */
static void bldc_param_apply(void)
{
    uint8_t i;

    for (i = 0U; i < 7U; i++)
    {
        s_sector_start_deg[i] = s_param.sector_start[i];
        s_sector_width_deg[i] = s_param.sector_width[i];
        s_hall_step_deg[i]    = s_param.hall_step[i];
        s_angle_off[i]        = s_param.angle_off[i];
    }
}

/* 从当前运行变量收集到 s_param（保存前调用）*/
static void bldc_param_collect(void)
{
    uint8_t i;

    for (i = 0U; i < 7U; i++)
    {
        s_param.sector_start[i] = s_sector_start_deg[i];
        s_param.sector_width[i] = s_sector_width_deg[i];
        s_param.hall_step[i]    = s_hall_step_deg[i];
        s_param.angle_off[i]    = s_angle_off[i];
    }
}

/* 启动时调用：有 Flash 参数就加载，否则用代码里的出厂默认 */
void bldc_param_init(void)
{
    if (param_load(&s_param))
    {
        bldc_param_apply();
    }
    else
    {
        /* 没有有效参数：保持代码里的出厂标定，同时把 s_param 也填成同样值，
         * 这样第一次 !SAVE 存下去的就是出厂标定。 */
        s_param.magic   = PARAM_MAGIC;
        s_param.version = PARAM_VERSION;
        s_param.size    = (uint16_t)sizeof(s_param);

        bldc_param_collect();

        s_param.speed_kp  = SPEED_KP;
        s_param.speed_ki  = SPEED_KI;
        s_param.ff_offset = SPEED_FF_OFFSET_MA;
        s_param.ff_slope  = SPEED_FF_MA_PER_RPM;
        s_param.foc_kp    = FOC_KP;
        s_param.foc_ki    = FOC_KI;
    }
}

/* 保存：收集 → 写 Flash。返回 true 表示校验通过 */
bool bldc_param_save(void)
{
    bldc_param_collect();

    s_param.speed_kp  = SPEED_KP;
    s_param.speed_ki  = SPEED_KI;
    s_param.ff_offset = SPEED_FF_OFFSET_MA;
    s_param.ff_slope  = SPEED_FF_MA_PER_RPM;
    s_param.foc_kp    = FOC_KP;
    s_param.foc_ki    = FOC_KI;

    return param_save(&s_param);
}

/* 恢复出厂默认（内存里生效，不写 Flash，要持久化再 !SAVE）*/
void bldc_param_reset_default(void)
{
    param_defaults(&s_param);
    bldc_param_apply();
}

/* 当前是否有 Flash 里存的有效参数 */
bool bldc_param_stored(void)
{
    return param_exists();
}

/* ---- 一键自动标定（霍尔扇区宽度）----
 *
 * 以前标定要：上位机发 !HDT → 采 36 个边沿 → 按 step 归类 → 手算宽度
 * → 改代码里的三张表 → 重新编译烧录。换一次电机折腾半小时。
 *
 * 现在：!AUTOCAL 一条命令跑完，再用 !SAVE 固化。
 *
 * 原理和脚本版完全一样（README 第七章那套）：
 *   转子匀速转时，各扇区**持续时间之比等于宽度之比**。
 *   一个电周期永远是 360°，所以 宽度[i] = 360 × (该扇区时间) / (一个电周期总时间)。
 *
 * 为什么不能静态标定（Id 励磁吸住转子再读霍尔）：
 *   静摩擦和齿槽转矩让转子不会精确停在目标角度，测出来的边界有系统误差
 *   （实测这样标完 iq 均值翻倍，效率减半）。
 *
 * 状态机跑在 1ms 节拍里，不阻塞中断。 */
typedef enum
{
    AUTOCAL_IDLE = 0,
    AUTOCAL_STARTING,       /* 已发启动，等转速上来 */
    AUTOCAL_SETTLING,       /* 转速到了，等波动稳定 */
    AUTOCAL_SAMPLING,       /* 采集边沿间隔 */
    AUTOCAL_APPLY,          /* 算宽度并写入表 */
    AUTOCAL_DONE,
    AUTOCAL_FAIL
} autocal_state_t;

static autocal_state_t s_ac_state;
static uint32_t        s_ac_timer_ms;
static uint32_t        s_ac_sum_us[7];      /* 各扇区累计时间（µs）*/
static uint32_t        s_ac_cnt[7];         /* 各扇区样本数 */
static float           s_ac_rpm_target;
static uint16_t        s_ac_progress;       /* 已采边沿数，给上位机显示 */

#define AUTOCAL_START_WAIT_MS   2000U       /* 启动后等多久再算稳定 */
#define AUTOCAL_SETTLE_MS       1500U       /* 稳定观察时间 */
#define AUTOCAL_SAMPLE_MS       6000U       /* 采集时长（1200rpm 约 14 圈）*/
#define AUTOCAL_MIN_TOTAL       200U        /* 至少采这么多个边沿 */

/* 启动自动标定。rpm 是标定转速，建议 800~1500（太高时间戳太短）。*/
bool bldc_autocal_start(float rpm)
{
    if (s_ac_state != AUTOCAL_IDLE)
    {
        return false;
    }

    if (rpm < 300.0f)  { rpm = 300.0f; }
    if (rpm > 3000.0f) { rpm = 3000.0f; }

    s_ac_rpm_target = rpm;
    s_ac_progress   = 0U;
    s_ac_state      = AUTOCAL_STARTING;
    s_ac_timer_ms   = bsp_time_ms();

    /* 发起启动：这里传的是**电流**不是转速（历史 bug：
     * 原来写 bldc_start_foc(rpm)，800rpm 就变成 800mA，根本拖不动转子）。
     * 转速目标由后面的 !START 流程 / 转速环负责。 */
    (void)bldc_start_foc(SPEED_IQ_STARTUP);

    return true;
}

void bldc_autocal_abort(void)
{
    s_ac_state = AUTOCAL_IDLE;
}

const char *bldc_autocal_state_str(void)
{
    switch (s_ac_state)
    {
        case AUTOCAL_IDLE:     return "IDLE";
        case AUTOCAL_STARTING: return "STARTING";
        case AUTOCAL_SETTLING: return "SETTLING";
        case AUTOCAL_SAMPLING: return "SAMPLING";
        case AUTOCAL_APPLY:    return "APPLY";
        case AUTOCAL_DONE:     return "DONE";
        case AUTOCAL_FAIL:     return "FAIL";
        default:               return "?";
    }
}

uint16_t bldc_autocal_progress(void) { return s_ac_progress; }

/* 1ms 节拍里推进状态机 */
void bldc_autocal_tick(void)
{
    uint32_t now = bsp_time_ms();
    uint32_t elapsed;

    if ((s_ac_state == AUTOCAL_IDLE) || (s_ac_state == AUTOCAL_DONE) ||
        (s_ac_state == AUTOCAL_FAIL))
    {
        return;
    }

    elapsed = now - s_ac_timer_ms;

    switch (s_ac_state)
    {
        case AUTOCAL_STARTING:
        {
            /* 等转速环把转速拉到目标附近 */
            if ((elapsed >= AUTOCAL_START_WAIT_MS) ||
                ((s_speed_rpm_now > (s_ac_rpm_target * 0.85f)) && (elapsed > 800U)))
            {
                s_ac_state    = AUTOCAL_SETTLING;
                s_ac_timer_ms = now;
            }
            break;
        }

        case AUTOCAL_SETTLING:
        {
            if (elapsed >= AUTOCAL_SETTLE_MS)
            {
                uint8_t i;

                /* 开始采集前清零累加器 */
                for (i = 0U; i < 7U; i++)
                {
                    s_ac_sum_us[i] = 0U;
                    s_ac_cnt[i]    = 0U;
                }

                s_ac_progress = 0U;
                s_ac_state    = AUTOCAL_SAMPLING;
                s_ac_timer_ms = now;
            }
            break;
        }

        case AUTOCAL_SAMPLING:
        {
            if ((elapsed >= AUTOCAL_SAMPLE_MS) || (s_ac_progress >= 3000U))
            {
                s_ac_state = AUTOCAL_APPLY;
            }
            break;
        }

        case AUTOCAL_APPLY:
        {
            uint8_t  i;
            uint32_t total = 0U;
            bool     ok    = true;

            for (i = 1U; i <= 6U; i++)
            {
                total += s_ac_sum_us[i];

                if ((s_ac_cnt[i] < 10U) || (s_ac_sum_us[i] == 0U))
                {
                    ok = false;      /* 某个扇区样本太少，不可信 */
                }
            }

            if (!ok || (total < AUTOCAL_MIN_TOTAL))
            {
                s_ac_state = AUTOCAL_FAIL;
                break;
            }

            /* 宽度 = 360 × 该扇区总时间 / 电周期总时间
             *
             * 用"总时间之比"而不是"平均时间之比"是等价的（样本数加权后相同），
             * 但直接累加能避免逐样本的浮点除法。 */
            for (i = 1U; i <= 6U; i++)
            {
                s_sector_width_deg[i] =
                    (float)s_ac_sum_us[i] * 360.0f / (float)total;
            }

            /* 起始角按宽度顺次累加，锚点保持为原 step6 起始（332.5°）
             * —— 宽度定下来后，整体旋转量无法从时间信息里得到，
             * 那是绝对角度问题，得靠反电动势或外部参考。 */
            {
                float base = s_sector_start_deg[6];     /* 锚点 */
                float cur  = base;

                /* 正转顺序：step6 → step5 → step4 → step3 → step2 → step1 → step6 */
                uint8_t order[6] = {6U, 5U, 4U, 3U, 2U, 1U};
                uint8_t k;

                for (k = 0U; k < 6U; k++)
                {
                    uint8_t s = order[k];

                    s_sector_start_deg[s] = foc_wrap_deg(cur);
                    s_hall_step_deg[s]    = foc_wrap_deg(
                        cur + (s_sector_width_deg[s] * 0.5f));

                    cur += s_sector_width_deg[s];
                }
            }

            s_ac_state = AUTOCAL_DONE;
            break;
        }

        default:
            break;
    }
}

/* 在边沿处理里调用：采集期间累加各扇区时间 */
static void bldc_autocal_sample(uint8_t prev_step, uint32_t dt_us)
{
    if (s_ac_state != AUTOCAL_SAMPLING)
    {
        return;
    }

    if ((prev_step < 1U) || (prev_step > 6U))
    {
        return;
    }

    /* 合理性：7680rpm 时最短扇区约 186µs，留余量到 100µs */
    if ((dt_us < 100U) || (dt_us > 400000U))
    {
        return;
    }

    s_ac_sum_us[prev_step] += dt_us;

    if (s_ac_cnt[prev_step] < 1000000UL)
    {
        ++s_ac_cnt[prev_step];
    }

    if (s_ac_progress < 65000U)
    {
        ++s_ac_progress;
    }
}

/* ---- 故障自动恢复 ----
 *
 * 以前跳闸后必须人工发 !DIS 再 !START —— 无人值守或者远程运行时
 * 一次瞬时过流就让系统停在那里，很麻烦。
 *
 * 设计要点：**只对"可恢复"的故障重试**。
 *   可恢复：瞬时过流(2/7)、堵转(3) —— 通常是负载突变或采样毛刺引起，
 *           停一下再启动往往就好了。
 *   不可恢复：过温(4)、欠压(5)、DRV 硬件故障(1) —— 说明环境或硬件有问题，
 *           反复重试只会让情况更糟。
 *
 * 默认**关闭**（安全优先：自动重启对有人值守的调试不利），
 * 用 !ARESET,1 开启。 */
#define ARESET_DELAY_MS     1500U       /* 跳闸后等多久重试 */
#define ARESET_MAX_TRIES    3U          /* 连续失败几次后放弃 */
#define ARESET_WINDOW_MS    10000U      /* 成功运行超过这么久，重试计数清零 */

static bool     s_areset_on;
static bool     s_areset_pending;
static uint32_t s_areset_t_ms;
static uint8_t  s_areset_tries;
static float    s_areset_rpm;
static uint32_t s_areset_run_ms;

void bldc_areset_enable(bool on)
{
    s_areset_on      = on;
    s_areset_pending = false;
    s_areset_tries   = 0U;
}

bool bldc_areset_enabled(void) { return s_areset_on; }
uint8_t bldc_areset_tries(void) { return s_areset_tries; }

/* 跳闸时由 bldc_enter_fault 调用，判断这个故障要不要自动恢复 */
static void bldc_areset_on_fault(int32_t code)
{
    if (!s_areset_on)
    {
        return;
    }

    /* 过温 / 欠压 / DRV 硬件故障：不重试 */
    if ((code == FLT_OVERTEMP) || (code == FLT_UVLO) || (code == FLT_DRV_HW))
    {
        return;
    }

    if (s_areset_tries >= ARESET_MAX_TRIES)
    {
        return;
    }

    s_areset_pending = true;
    s_areset_t_ms    = bsp_time_ms();
    s_areset_rpm     = s_speed_rpm_tgt;     /* 记住原来的目标转速 */
}

/* 1ms 节拍里推进 */
void bldc_areset_tick(void)
{
    uint32_t now = bsp_time_ms();

    /* 正常运行足够久：说明这次启动是成功的，清零重试计数 */
    if ((s_state == BLDC_STATE_FOC) || (s_state == BLDC_STATE_RUN))
    {
        s_areset_run_ms += 1U;

        if (s_areset_run_ms >= ARESET_WINDOW_MS)
        {
            s_areset_tries = 0U;
        }

        return;
    }

    s_areset_run_ms = 0U;

    if (!s_areset_pending)
    {
        return;
    }

    if ((now - s_areset_t_ms) < ARESET_DELAY_MS)
    {
        return;
    }

    s_areset_pending = false;
    ++s_areset_tries;

    /* 重新启动到原来的目标转速。
     * 先确保状态机回到 IDLE —— 跳闸后它是 FAULT，!START 会被拒绝。 */
    if (s_state == BLDC_STATE_FAULT)
    {
        s_state = BLDC_STATE_IDLE;
    }

    /* 同样注意：bldc_start_foc 的参数是**电流**，不是转速。
     * 转速目标由转速环恢复（s_speed_rpm_tgt 在跳闸时没被清）。 */
    (void)bldc_start_foc(SPEED_IQ_STARTUP);
}

int32_t bldc_erpm(void)
{
    /* 电机没在驱动时，直接报 0。
     *
     * 静止时 PWM 是关的，绕组上没有开关动作，但霍尔线依然会拾取到
     * 电源纹波和外部干扰。这些毛刺凑出来的"转速"没有任何意义，
     * 还会污染上位机曲线和转速环 —— 上位机曲线上那些周期性尖峰
     * 就是这么来的（假边沿 → 假高转速 → 200ms 后超时归零）。
     *
     * 所以只要不是运行态，就不报转速。 */
    if ((s_state != BLDC_STATE_RUN) &&
        (s_state != BLDC_STATE_SINE) &&
        (s_state != BLDC_STATE_FOC))
    {
        return 0;
    }

    /* 超过 200ms 没有新边沿，认为停了 */
    if ((bsp_now_us() - s_hall_edge_us) > 200000UL)
    {
        return 0;
    }

    return s_erpm;
}

uint32_t bldc_hall_edges(void)
{
    return s_hall_edges;
}

/* -------------------------------------------------------------------------- */
/* 正弦驱动                                                                    */
/* -------------------------------------------------------------------------- */

bool bldc_sine_start(float freq_hz)
{
    if (freq_hz < 0.2f)
    {
        freq_hz = 0.2f;
    }

    if (freq_hz > 400.0f)
    {
        freq_hz = 400.0f;
    }

    /* 打开 DRV 并使能输出 */
    hal_drv8323_enable(true);
    HAL_Delay(2U);

    if (hal_drv8323_fault())
    {
        bldc_enter_fault();
        return false;
    }

    /* 角度从 0 开始，幅值从 0 开始 —— 先对齐再旋转（见上面的说明） */
    s_sine_theta     = 0.0f;
    s_sine_freq_hz   = 0.0f;        /* 频率从 0 开始，渐变到目标 */
    s_sine_freq_tgt  = freq_hz;
    s_sine_amp       = 0.0f;
    s_sine_align_ms  = SINE_ALIGN_MS;

    /* 目标幅值由 duty 换算：duty=500（5%）→ amp=0.05。
     *
     * ⚠️ duty 为 0 时必须给一个默认值。
     *    之前没处理，直接 !SINE,3 时 s_duty=0 → amp_tgt 被钳到 0.01（1%），
     *    三相占空比只在 49.5%~50.5% 摆动，电压几乎为零，
     *    转矩带不动转子 —— 现象就是"一抖一抖地转"。
     *
     * 5%（amp=0.05）对应占空比 45%~55%，对 24V 母线是峰峰 2.4V，
     * 本电机（R≈0.04Ω）相电流峰值约 15A，足够拖动。 */
    if (s_duty == 0U)
    {
        s_duty = 200U;      /* 2%：对 0.013Ω 电机约 30A，不要更大 */
    }

    s_sine_amp_tgt = (float)s_duty / (float)MPWM_DUTY_MAX;

    /* ⚠️ 正弦模式也是电压开环，幅值上限同样卡到 3%。
     * 之前允许 50%，对低阻电机就是几百安。 */
    if (s_sine_amp_tgt < 0.005f)
    {
        s_sine_amp_tgt = 0.005f;
    }

    if (s_sine_amp_tgt > 0.030f)
    {
        s_sine_amp_tgt = 0.030f;
    }

    hal_mpwm_output_enable(true);

    s_sine_on = true;
    s_state   = BLDC_STATE_SINE;
    s_step    = 0U;

    return true;
}

void bldc_sine_freq(float freq_hz)
{
    if (freq_hz < 0.2f) { freq_hz = 0.2f; }
    if (freq_hz > 400.0f) { freq_hz = 400.0f; }

    /* 只改目标，实际频率在中断里渐变过去 —— 直接跳变会让转子失步 */
    s_sine_freq_tgt = freq_hz;
}

/* -------------------------------------------------------------------------- */
/* 固定电压矢量（电流标定专用）                                                 */
/* -------------------------------------------------------------------------- */

/* 输出一个**静止**的正弦调制矢量：角度固定、幅值固定。
 *
 * 为什么标定电流必须用它，不能用 !STEP（六步）：
 *   六步换相时总有一相是 MPWM_OFF（上下管全关、悬空），
 *   那一相的电流检测放大器输入是浮空的，读数是噪声；
 *   而 ia 又是用 -(ib+ic) 推算的，只要碰上悬空相就全错
 *   （实测 !STEP 时读出 274A，真值只有几安）。
 *
 *   固定矢量模式下三相全部是 MPWM_PWM（都带下管导通），
 *   三相的 CSA 都在正常工作，读数才是真实的。
 *
 * 给固定角度后，转子会被这个静止磁场拉到对齐位置并停住，
 * 电流变成稳定的直流 —— 正好适合和万用表/电源读数对比标定增益。 */
void bldc_fixed_vector(float theta_deg, uint16_t amp_permille)
{
    float amp = (float)amp_permille / 1000.0f;

    /* ⚠️ 硬上限 3%（30‰）。
     *
     * 这是**电压开环**，没有任何电流反馈。本电机 0.013Ω，
     * 3% 幅值已经是约 90A 的极限情况，再大就是烧板子。
     * 之前标定时用了 20%，差点烧板。
     * 需要大电流请用 bldc_foc_start（电流闭环）。 */
    if (amp < 0.001f) { amp = 0.001f; }
    if (amp > 0.030f) { amp = 0.030f; }

    if (s_state != BLDC_STATE_SINE)
    {
        hal_drv8323_enable(true);
        HAL_Delay(2U);
    }

    /* 关掉正弦扫描/六步，避免中断里覆盖输出 */
    s_manual_mode     = true;
    s_scan_on         = false;

    s_sine_theta      = foc_wrap_deg(theta_deg);
    s_sine_freq_hz    = 0.0f;
    s_sine_freq_tgt   = 0.0f;
    s_sine_align_ms   = 0U;         /* 不走进对齐流程 */
    s_sine_amp        = amp;
    s_sine_amp_tgt    = amp;

    hal_mpwm_output_enable(true);

    /* 直接输出一次，不依赖中断 */
    foc_sine_output(s_sine_theta, amp);

    s_state = BLDC_STATE_SINE;
    s_step  = 0U;
}

/* -------------------------------------------------------------------------- */
/* FOC 电流闭环控制                                                            */
/* -------------------------------------------------------------------------- */

bool bldc_foc_start(float iq_ref_ma, float theta_deg, bool theta_fixed)
{
    /* ⚠️ 目标电流上限压到 15A。
     *
     * 之前允许 30A，调试时一旦角度不对或 PI 出错，30A 持续几秒
     * 就能让 MOS 和分流电阻严重发热。15A 对现在的调试足够，
     * 而且和 20A 的过流保护留了余量，不会一启动就撞保护。 */
    if (iq_ref_ma < -FOC_IQ_MAX_MA) { iq_ref_ma = -FOC_IQ_MAX_MA; }
    if (iq_ref_ma >  FOC_IQ_MAX_MA) { iq_ref_ma =  FOC_IQ_MAX_MA; }

    /* DRV 使能（CSA 才能工作） */
    hal_drv8323_enable(true);
    HAL_Delay(20U);

    if (hal_drv8323_fault())
    {
        bldc_enter_fault();
        return false;
    }

    /* 诊断变量用的旧状态先清掉 */
    s_manual_mode = false;
    s_scan_on     = false;
    s_sine_on     = false;

    s_foc_id_ref     = 0.0f;            /* Id = 0：不产生无效电流 */
    s_foc_iq_ref     = 0.0f;            /* 从 0 开始斜坡上去 */
    s_foc_iq_ref_tgt = iq_ref_ma;       /* 目标（bldc_align_id 会把它改成 0）*/
    s_foc_integ_vd   = 0.0f;
    s_foc_integ_vq   = 0.0f;
    s_foc_vd         = 0.0f;
    s_foc_vq         = 0.0f;
    s_foc_id         = 0.0f;
    s_foc_iq         = 0.0f;

    s_foc_theta      = foc_wrap_deg(theta_deg);
    s_foc_omega      = 0.0f;            /* 实际速度从 0 开始（软启动） */
    s_foc_omega_tgt  = 0.0f;
    s_foc_theta_fixed = theta_fixed;
    s_foc_hall_mode  = false;           /* 默认开环；!HALLON 打开霍尔闭环 */

    /* 先输出零矢量（三相 50%），再打开电流环 */
    (void)hal_mpwm_set_duty_abc((uint16_t)(MPWM_DUTY_MAX / 2U),
                                (uint16_t)(MPWM_DUTY_MAX / 2U),
                                (uint16_t)(MPWM_DUTY_MAX / 2U));
    hal_mpwm_output_enable(true);

    s_foc_on = true;
    s_state  = BLDC_STATE_FOC;
    s_step   = 0U;

    return true;
}

void bldc_foc_set_iq(float iq_ref_ma)
{
    if (iq_ref_ma < -FOC_IQ_MAX_MA) { iq_ref_ma = -FOC_IQ_MAX_MA; }
    if (iq_ref_ma >  FOC_IQ_MAX_MA) { iq_ref_ma =  FOC_IQ_MAX_MA; }

    s_foc_iq_ref_tgt = iq_ref_ma;
}

/* -------------------------------------------------------------------------- */
/* Id 对齐（标定霍尔 ↔ 电角度专用）                                             */
/* -------------------------------------------------------------------------- */
/* ⚠️ 为什么标定必须用 Id 而不是 Iq：
 *
 *   Iq 是**转矩电流**，它产生的是切向力（让转子转）。
 *   角度固定时，转子会被拉到"最大转矩点"（比给定角度超前 90°），
 *   而不是停在给定角度上 —— 所以用 Iq 标定出来的对应关系是错的。
 *   （之前标定时 60° 和 120° 都落到同一个霍尔状态，就是这个原因。）
 *
 *   Id 是**励磁电流**，它产生的磁场方向就是给定角度。给一个正的 Id，
 *   转子会被牢牢"吸"到这个方向上，稳定后霍尔给出的就是该角度对应的
 *   真实位置。这才是正确的对齐方法。
 *
 * current_ma 取 2000~4000mA 即可（0.013Ω 电机不需要大电流就有足够保持转矩）。
 * 符号决定是吸（正）还是推（负），标定时用正的就够。 */
bool bldc_align_id(float theta_deg, float current_ma)
{
    /* 对齐是给 d 轴励磁（Id），不产生转矩、转子被"吸住"，
     * 所以不像转矩电流那样会失控。但电流本身还是过流保护的对象，
     * 上限收到和运行区间一致，避免标定时意外大电流。 */
    if (current_ma < 500.0f)      { current_ma = 500.0f; }
    if (current_ma > FOC_IQ_MAX_MA) { current_ma = FOC_IQ_MAX_MA; }

    if (!bldc_foc_start(0.0f, theta_deg, true))
    {
        return false;
    }

    /* 把参考从 q 轴挪到 d 轴：Iq=0（不转），Id=给定值（对齐） */
    s_foc_id_ref     = current_ma;
    s_foc_iq_ref_tgt = 0.0f;

    return true;
}

/* 打开/关闭霍尔闭环（θ 由霍尔状态给出，而不是开环推进） */
void bldc_foc_set_hall_mode(bool enable)
{
    s_foc_hall_mode = enable;

    if (enable)
    {
        /* 霍尔闭环时角度由霍尔决定，开环推进相关的东西都停掉 */
        s_foc_theta_fixed = false;
        s_foc_omega       = 0.0f;
        s_foc_omega_tgt   = 0.0f;

        /* 插值状态复位：第一次跳变前不知道扇区时长，先用中心角，
         * 避免拿"上次运行留下的旧值"去插值，那样角度会突变。 */
        s_hall_last_step = hal_hall_step();
        s_foc_edge_us    = bsp_now_us();
        s_omega_meas     = 0.0f;
        s_omega_valid        = false;
    s_omega_sector_valid = false;
        s_cycle_valid    = false;
        s_cycle_step_cnt = 0U;
    }
}

bool bldc_foc_hall_mode(void)
{
    return s_foc_hall_mode;
}

/* 扇区内插值开关 */
void bldc_foc_set_interp(bool enable)
{
    s_foc_interp_on = enable;

    if (enable)
    {
        /* 重新开始测角速度，避免用过期的旧值 */
        s_foc_edge_us   = bsp_now_us();
        s_omega_meas    = 0.0f;
        s_omega_valid        = false;
    s_omega_sector_valid = false;
        s_cycle_valid   = false;
        s_cycle_step_cnt = 0U;
    }
}

bool bldc_foc_interp(void)
{
    return s_foc_interp_on;
}

/* -------------------------------------------------------------------------- */
/* 一键启动                                                                     */
/* -------------------------------------------------------------------------- */

/* 启动：先开环把转子拖起来，再自动切霍尔闭环。
 *
 * iq_ma   : 转矩电流目标（内部会钳到 FOC_IQ_MAX_MA）
 * 返回 false 表示 DRV 故障或电流环没能启动。
 *
 * 流程（全在 1ms 节拍里推进，不阻塞中断）：
 *   阶段1 FOC_START_OPENLOOP：θ 由开环按 FOC_START_OMEGA 推进，
 *                             持续 FOC_START_OPENLOOP_MS 毫秒；
 *   阶段2 FOC_START_DONE    ：切霍尔闭环，θ 交给霍尔。
 *   任何阶段检测到 DRV 故障都会中止。 */
bool bldc_start_foc(float iq_ma)
{
    if (iq_ma < 0.1f) { iq_ma = 0.1f; }
    if (iq_ma > FOC_IQ_MAX_MA) { iq_ma = FOC_IQ_MAX_MA; }

    /* ---- 软启动：不要一上来就给满电流 ----
     *
     * 原来直接 bldc_foc_start(iq_ma) 就是 6000mA 全额砸下去，
     * 转子被猛甩一下。现在从 SPEED_IQ_START_MIN 起步，
     * 由 bldc_start_tick 每 ms 加 SPEED_IQ_RAMP_MA_MS，150ms 内到顶。
     *
     * 起步那 1200mA 不是白给的：它先把转子"吸"到磁场方向上（预励磁），
     * 有了确定的初始位置再推，比从零启动可靠得多。 */
    s_start_iq_tgt = iq_ma;
    s_start_iq_cur = SPEED_IQ_START_MIN;

    if (s_start_iq_cur > s_start_iq_tgt)
    {
        s_start_iq_cur = s_start_iq_tgt;
    }

    /* 先以"开环 + 固定速度"启动电流环 */
    if (!bldc_foc_start(s_start_iq_cur, 0.0f, false))
    {
        return false;
    }

    /* 明确设成开环推进模式（角度按 omega 走，不用霍尔） */
    s_foc_hall_mode = false;
    bldc_foc_set_omega(FOC_START_OMEGA_START);

    /* 启动状态机 */
    s_start_state    = FOC_START_OPENLOOP;
    s_start_ms       = 0U;
    s_start_edge_ref = s_hall_edges;

    return true;
}

/* 启动状态机，由 1ms 节拍调用 */
static void bldc_start_tick(void)
{
    uint32_t edges;

    if (s_start_state != FOC_START_OPENLOOP)
    {
        return;
    }

    ++s_start_ms;

    /* ---- 开环加速：让磁场从 400°/s 平稳升到 25200°/s ----
     *
     * 400°/s 只相当于 9.5rpm —— 如果一直这么慢，出开环时转子还没建立
     * 稳定的旋转方向，切闭环后就在 135~442rpm 之间乱跳（实测）。
     *
     * 按 FOC_START_ACCEL 逐步加速，约 1 秒升到 25200°/s（≈600rpm），
     * 出开环时转子已经平稳转起来了，切闭环自然平滑。 */
    if (s_foc_omega_tgt < FOC_START_OMEGA_END)
    {
        s_foc_omega_tgt += FOC_START_ACCEL * 0.001f;    /* 每 ms 加一点 */

        if (s_foc_omega_tgt > FOC_START_OMEGA_END)
        {
            s_foc_omega_tgt = FOC_START_OMEGA_END;
        }

        bldc_foc_set_omega(s_foc_omega_tgt);
    }

    /* ---- 启动电流斜坡（双向）----
     *
     * 上升：突破静摩擦时逐 ms 加力，避免电流阶跃。
     * 下降：检测到转子动了之后，把目标降到 SPEED_IQ_RUN，
     *       此时也让它平滑降下去 —— 直接跳到 2600 会有一个电流阶跃，
     *       转子会顿一下。 */
    if (s_start_iq_cur < s_start_iq_tgt)
    {
        s_start_iq_cur += SPEED_IQ_RAMP_MA_MS;

        if (s_start_iq_cur > s_start_iq_tgt)
        {
            s_start_iq_cur = s_start_iq_tgt;
        }

        bldc_foc_set_iq(s_start_iq_cur);
    }
    else if (s_start_iq_cur > s_start_iq_tgt)
    {
        /* 下降比上升快一倍：早点卸掉多余电流，减少过冲 */
        s_start_iq_cur -= (SPEED_IQ_RAMP_MA_MS * 2.0f);

        if (s_start_iq_cur < s_start_iq_tgt)
        {
            s_start_iq_cur = s_start_iq_tgt;
        }

        bldc_foc_set_iq(s_start_iq_cur);
    }

    edges = s_hall_edges - s_start_edge_ref;

    /* ---- 转子真的转起来了，才把电流目标降下来 ----
     *
     * ⚠️ 判据必须是"转满一个电周期（6 个边沿）"，不能是"有 1 个边沿"。
     *
     *   实测踩到：开环磁场加速太快时，转子只是被"抖"了一下
     *   （ed 从 0 涨到 2 就停住），如果这时候就降电流到 2600mA，
     *   转子立刻停在那里 —— 因为 2600mA 根本突破不了静摩擦。
     *   结果是"抖一下 → 卸力 → 卡死"，永远起不来。
     *
     *   6 个边沿 = 转子完整转过一个电周期，是真的在连续旋转了，
     *   这时候降电流才不会把它推回静止。
     *
     * ⚠️ 光等"6 个边沿"又太晚：
     *   500rpm 时一个电周期要 171ms，这段时间 6000mA 一直在推，
     *   实测冲到 751rpm（目标才 500，超调 50%）。转速环在低速时
     *   反馈慢、刹车来不及，于是形成 304~751 的极限环振荡。
     *
     * ⚠️ 试过改用"转速判据"（erpm 折算 >150rpm 就降），结果更糟：
     *   500rpm 目标时电流一降到 1450mA，转子立刻停住再也起不来 ——
     *   因为从**静止**起步需要 6000mA，而 1450 只够"维持"不够"起步"。
     *   转速判据在"刚起来"的瞬间就触发了，等于把起步电流撤掉了。
     *
     * 也试过降到 2 个边沿（想更早卸力）：
     *   500rpm 时 57ms 就降，结果电流一降到 1900mA 转子立刻停住 ——
     *   1900 突破不了静摩擦（实测要 6000）。所以太早也不行。
     *
     * 最终方案：**按"转速是否已接近目标"来决定降流时机**，不用固定的边沿数。
     *
     *   固定的边沿数（1/2/6）都不行，因为"转起来需要多久"随
     *   电机温度、静摩擦、目标转速变化：
     *     · 冷电机静摩擦大，要推更久；
     *     · 热机 5200mA 一推就冲到 615（超调 23%）；
     *     · 500rpm 目标很快就接近，3000rpm 目标则要推很久。
     *
     *   改成：转速爬到目标的 70% 才降电流。
     *     · 500rpm  → 350rpm 时降，此时已接近目标，降到 1900 刚好够维持
     *     · 3000rpm → 2100rpm 时降，此时需求约 2700，不会卸过头
     *   这样无论冷热、无论目标高低，降流时机都自动合适。
     *
     *   边沿数 >= 6 作为兜底（转速读数还没建立时的保险）。 */
    {
        float rpm_now2  = (float)bldc_erpm() / BLDC_POLE_PAIRS;
        float near_goal = (s_speed_rpm_tgt > 100.0f)
                        ? (s_speed_rpm_tgt * 0.70f)
                        : 350.0f;

        /* ---- 抢救：降流之后转速又掉下去，说明降早了 ---- 
         *
         *   静摩擦是硬门槛：低于某个电流转子根本不动（本机约 4500mA）。
         *   所以"降到维持电流"这件事一旦降早，转子会直接停住，
         *   而维持电流（1900mA）又拖不动它 —— 从此再也起不来。
         *
         *   这在实际使用中表现为"按了启动电机不转"，很难受。
         *
         *   所以只要发现转速掉到目标 40% 以下、且已经降过流，
         *   就把电流重新给回起步值。冷电机、热电机都能自己适配。 */
        if ((s_start_iq_tgt < SPEED_IQ_STARTUP) && (rpm_now2 < (near_goal * 0.57f)))
        {
            s_start_iq_tgt = SPEED_IQ_STARTUP;
        }

        if (((edges >= 6U) || (rpm_now2 >= near_goal)) &&
            (s_start_iq_tgt > SPEED_IQ_RUN_MIN))
        {
            /* 按目标转速估"维持这个转速大概要多少电流"，用前馈公式。
             * 这样 500rpm 目标就给它 1900mA 左右，而不是一刀切 2600。 */
            float rpm_goal = (s_speed_rpm_tgt > 100.0f) ? s_speed_rpm_tgt : 1000.0f;
            float run_iq   = SPEED_FF_OFFSET_MA + (rpm_goal * SPEED_FF_MA_PER_RPM);

            /* 低速时前馈公式偏低（摩擦占比大），给个下限；
             * 高速时前馈可能偏大，给个上限。 */
            if (run_iq < SPEED_IQ_RUN_MIN) { run_iq = SPEED_IQ_RUN_MIN; }
            if (run_iq > SPEED_IQ_RUN_MAX) { run_iq = SPEED_IQ_RUN_MAX; }

            if (s_start_iq_tgt > run_iq)
            {
                s_start_iq_tgt = run_iq;
            }
        }
    }

    /* ---- 提前切换：转子跟上磁场就不用再等了 ----
     *
     * 原来的实现是死等 FOC_START_OPENLOOP_MS（2.5 秒），这是启动慢的主因。
     *
     * 实测证明那段等待绝大部分是浪费：
     *   开环 1800°/s 推进，转子跟上后每转 180° 电角度（3 个边沿）
     *   只要 100ms 左右；而切换闭环后从 0 加速到 3800rpm 几乎是瞬间完成的。
     *   所以 2.5 秒里至少有 2.4 秒是白等。
     *
     * 判据用"霍尔边沿变化数"，因为它直接反映转子有没有真的跟着磁场走：
     *   · 3 个边沿 = 转子转过 180° 电角度，方向已经确认，可以切
     *   · 少于 3 个说明转子还没跟上，继续用开环推
     *
     * 另外给一个最小时间 150ms：避免刚通电、电流还没建立起来时
     * 就匆忙切换（那时转子可能只是被磁场的瞬态"抖"了一下，
     * 边沿变化不代表真的在连续旋转）。 */
    if ((s_start_ms >= FOC_START_OPENLOOP_MS_MIN) && (edges >= FOC_START_EDGES_READY))
    {
        /* 转子已经在跟着转了，立刻切闭环 */
    }
    else if (s_start_ms >= FOC_START_OPENLOOP_MS)
    {
        /* 超时了也照样切闭环。
         *
         * 原来的做法是"边沿为 0 就判启动失败"。现在不这么做 ——
         * 因为闭环自启动本身就能把静止的转子推起来，开环没攒够边沿
         * 只说明"拖不动"，不代表"闭环也起不来"。
         *
         * 如果真的是卡死或接线错，闭环阶段会立刻表现为：
         * 电流顶到限幅、霍尔 250ms 不动 → 堵转保护跳闸（PROT_STALL_MS）。
         * 那条保护路径比这里的判断更可靠，也更快。 */
    }
    else
    {
        return;     /* 还不够快，继续开环拖 */
    }

    bldc_foc_set_hall_mode(true);
    s_start_state = FOC_START_DONE;

    /* ---- 平滑交接：斜坡起点设成当前转速 ----
     *
     * 开环拖动 2.5 秒后，转子可能已经转到 2000rpm 以上（6000mA 很有力）。
     * 如果这时让转速环从 0 开始爬斜坡，误差会是一个巨大的负值
     * → 立刻把电流砍到 0 → 转速暴跌 → 再重新加速 → 振荡。
     *
     * 把斜坡起点设成"此刻的真实转速"，误差就是 0，
     * 转速环从这个转速平滑地慢慢调到目标。 */
    s_speed_rpm_ramp = (float)bldc_erpm() / BLDC_POLE_PAIRS;
    s_speed_integ    = 0.0f;
    s_speed_last_erpm = bldc_erpm();
    s_speed_last_ms   = bsp_time_ms();

    /* ---- 前馈预置 ----
     *
     * 接管瞬间误差是 0，如果积分也为 0，PI 输出就是 0 —— 电机立刻失去
     * 维持转动的转矩，转速掉下来后又要重新加速，形成"一起一停"。
     *
     * 用稳态系数把"维持这个转速需要的电流"直接预置进积分，
     * 接管瞬间就能维持住转速，剩下的偏差交给 PI 修正。
     * 下限给 800mA，保证低速接管时也有基本转矩，不会一接管就失速。 */
    s_speed_integ = s_speed_rpm_ramp * SPEED_FF_MA_PER_RPM;

    if (s_speed_integ < 800.0f)
    {
        s_speed_integ = 800.0f;
    }
}

foc_start_state_t bldc_start_state(void)
{
    return s_start_state;
}

/* -------------------------------------------------------------------------- */
/* 转速环                                                                       */
/* -------------------------------------------------------------------------- */

/* 1ms 调用。把目标转速和实测转速的差，经 PI 换成转矩电流目标。 */
static void bldc_speed_tick(void)
{
    int32_t erpm;
    float   rpm_now;
    float   err;
    float   p_term;
    float   out;

    if (!s_speed_mode || !s_foc_on)
    {
        return;
    }

    /* ⚠️ 启动阶段（开环拖动）不接管。
     *
     * 这是一个实测发现的严重冲突：
     *
     *   开环拖动阶段 θ 是程序按 360°/s 强推的，转子跟不跟得上不知道；
     *   而这个阶段转速环已经在跑，看到 erpm=0 就猛给 6000mA。
     *   等 2.5 秒后切霍尔闭环，θ 从"开环位置"突然跳到"霍尔真实位置"，
     *   角度突变几十度 → 转矩方向突变 → 转子被猛拽一下。
     *
     *   实测现象：电机确实在转，但霍尔序列乱成
     *   5→4→4→3→5→3→1→4（正常应该是 6→5→4→3→2→1 单调递减），
     *   转速在 0~2650rpm 之间乱跳，iq 在 900~6000mA 之间同步乱蹦。
     *
     *   这就是"起不来"的真相 —— 不是起不来，是转起来之后立刻被打乱。
     *
     * 修法：启动期间完全交给开环（iq 由 bldc_foc_start 设的固定值控制），
     * 等 bldc_start_tick 把状态切到 DONE 之后，转速环才接手。 */
    if (s_start_state != FOC_START_DONE)
    {
        return;
    }

    erpm = bldc_erpm();

    /* ---- PI 按**固定时间节拍**执行，与 erpm 的更新频率解耦 ----
     *
     * ⚠️ 这里踩过一个坑，值得记下来：
     *
     *   原来写的是"erpm 变了才做一次 PI"：
     *       if ((erpm == s_speed_last_erpm) && ((now - s_speed_last_ms) < SPEED_STALE_MS))
     *           return;
     *
     *   当时没问题，因为 erpm 每圈才更新一次（5000rpm 时 1.7ms），
     *   PI 频率自然就跟着是 1.7ms 一次。
     *
     *   但把转速估计改成"每个边沿都更新"之后，erpm 的更新间隔变成
     *   0.3ms（5000rpm），PI 也就跟着变成 0.3ms 一次 —— 积分累积速度
     *   快了 5 倍，电流输出剧烈摆动，最后把电机搞停了（实测 erpm→0、
     *   霍尔边沿停止增长）。
     *
     *   所以 PI 的节拍必须**自己定**，不能依赖反馈的更新频率：
     *     低速时反馈慢（28ms），PI 按 2ms 跑，用同一份值算几次 —— 没关系，
     *       因为斜坡限制了目标变化，误差本身也在缓慢变化；
     *     高速时反馈快（0.3ms），PI 仍按 2ms 跑，不会积分过快。
     *
     *   2ms 的依据：比最低速的反馈间隔（28ms）密得多，够用；
     *   又比原来的 0.3ms 稀疏 6 倍，积分速度回到正常范围。 */
    {
        uint32_t now = bsp_time_ms();

        if ((now - s_speed_last_ms) < SPEED_PI_PERIOD_MS)
        {
            return;
        }

        s_speed_last_ms = now;
    }

    s_speed_last_erpm = erpm;

    /* ---- 目标转速做斜坡 ----
     *
     * PI 跟随的不是 s_speed_rpm_tgt（用户给的目标），而是 s_speed_rpm_ramp
     * （按 SPEED_RAMP_RPM_S 平滑逼近目标的中间量）。
     *
     * 这样启动时误差始终只有几十 rpm，PI 输出自然就小，
     * 不会出现"一上来顶 4000mA 然后冲过头"的振荡。 */
    {
        const float step = SPEED_RAMP_RPM_S * 0.001f;    /* 每 1ms 允许涨多少 */

        if (s_speed_rpm_ramp < s_speed_rpm_tgt)
        {
            s_speed_rpm_ramp += step;

            if (s_speed_rpm_ramp > s_speed_rpm_tgt)
            {
                s_speed_rpm_ramp = s_speed_rpm_tgt;
            }
        }
        else if (s_speed_rpm_ramp > s_speed_rpm_tgt)
        {
            s_speed_rpm_ramp -= step;

            if (s_speed_rpm_ramp < s_speed_rpm_tgt)
            {
                s_speed_rpm_ramp = s_speed_rpm_tgt;
            }
        }
    }

    /* 实测机械转速 = 电转速 ÷ 极对数 */
    rpm_now = (float)erpm / BLDC_POLE_PAIRS;
    s_speed_rpm_now = rpm_now;

    /* ---- 两段式启动：低速站稳后切到最终目标 ----
     *
     * 判定"站稳"：转速落在 SPEED_BOOT_RPM 的 ±15% 以内，
     * 并且连续保持 SPEED_BOOT_SETTLE_MS。一旦中途跑出这个范围就重新计时。
     *
     * 切过去之后 s_speed_rpm_tgt 变成用户要的值，斜坡（s_speed_rpm_ramp）
     * 会自动从当前值继续往上爬 —— 所以加速是平滑的，不会二次冲击。 */
    if (s_boot_phase)
    {
        float lo = SPEED_BOOT_RPM * 0.85f;
        float hi = SPEED_BOOT_RPM * 1.15f;

        if ((rpm_now >= lo) && (rpm_now <= hi))
        {
            if (s_boot_settle_ms < 60000U)
            {
                ++s_boot_settle_ms;
            }

            if (s_boot_settle_ms >= SPEED_BOOT_SETTLE_MS)
            {
                s_boot_phase     = false;
                s_speed_rpm_tgt  = s_speed_rpm_final;
                s_boot_settle_ms = 0U;
            }
        }
        else
        {
            s_boot_settle_ms = 0U;
        }
    }

    /* ---- 启动自恢复 ----
     *
     * 切到闭环后如果一直不转（转速恒为 0），说明这次自启动没成功 ——
     * 常见原因是转子恰好停在死点上。自动重走一遍开环流程即可。
     *
     * 只在"转速完全为 0"时才触发：只要转起来一点（哪怕 10rpm），
     * 就说明自启动成功了，剩下的交给正常控制。 */
    if (rpm_now < 10.0f)
    {
        if (s_speed_zero_ms < 0xFFFFFFFFUL)
        {
            ++s_speed_zero_ms;
        }

        if ((s_speed_zero_ms >= SPEED_ZERO_RETRY_MS) && (s_start_retry < SPEED_RETRY_MAX))
        {
            s_speed_zero_ms = 0U;
            ++s_start_retry;

            /* 重走启动流程：开环 → 闭环 */
            (void)bldc_start_foc(SPEED_IQ_STARTUP);
            s_speed_rpm_ramp  = 0.0f;
            s_speed_last_erpm = -1;
            s_speed_last_ms   = 0U;

            return;
        }
    }
    else
    {
        s_speed_zero_ms = 0U;
    }

    /* ---- 还没转起来：给电流把转子拖起来 ----
     *
     * 用 s_start_iq_cur（启动斜坡的当前值）而不是直接给 SPEED_IQ_STARTUP：
     * 这样切到闭环的那一刻，电流是连续的，不会从斜坡中途跳变。
     * 如果启动斜坡已经走到顶，它就是 SPEED_IQ_STARTUP。 */
    if (rpm_now < SPEED_RPM_HANDOVER)
    {
        float iq_hold = (s_start_iq_cur > 1.0f) ? s_start_iq_cur : SPEED_IQ_STARTUP;

        bldc_foc_set_iq(iq_hold);
        return;
    }

    err = s_speed_rpm_ramp - rpm_now;

    /* ---- 前馈 + 比例 + 积分 ----
     *
     * 前馈：给出"维持这个转速大概需要多少电流"（实测拟合，见 SPEED_FF_*）
     * 比例：快速纠正偏差
     * 积分：只用来消除残余稳态误差
     *
     * ⚠️ 积分步长必须用**实际经过的时间**，不能用固定常数。
     *
     *   这里踩过一个很隐蔽的坑：
     *     原来写的是 integ_step = KI * err * 0.001f（注释说 0.001 = 1ms），
     *     而 PI 的执行周期曾经是"每圈一次"—— 500rpm 时 171ms 一次，
     *     5000rpm 时 1.7ms 一次。同一个 0.001 系数，
     *     在 500rpm 下相当于每秒积 5.85 次，在 5000rpm 下积 588 次，
     *     差了 100 倍 —— 同一套 KI 在不同转速下行为完全不同。
     *
     *     后来把 PI 改成固定 2ms 节拍（SPEED_PI_PERIOD_MS），
     *     积分频率统一变成每秒 500 次，比低速时又快了 85 倍，
     *     再叠加 KI 从 40 提到 90 —— 总共快约 192 倍。
     *     结果加速时积分瞬间冲到 ±1200mA 限幅、然后反向，
     *     转速一路哆嗦着往上爬（实测用户能明显感觉到）。
     *
     *   现在用 bsp_time_ms() 的真实间隔算 dt，积分速率就与执行频率无关了：
     *     KI 的物理含义固定为"每秒积 KI × err 毫安"，
     *     不管 PI 是 2ms 还是 20ms 跑一次，每秒的积分量都一样。 */
    {
        uint32_t now_ms = bsp_time_ms();
        float    dt_s   = (float)(now_ms - s_speed_integ_ms) * 0.001f;

        /* 第一次调用、或者间隔异常（超过 100ms）时，按 PI 周期估算 */
        if ((s_speed_integ_ms == 0U) || (dt_s <= 0.0f) || (dt_s > 0.1f))
        {
            dt_s = (float)SPEED_PI_PERIOD_MS * 0.001f;
        }

        s_speed_integ_ms = now_ms;

        s_speed_integ += SPEED_KI * err * dt_s;

        /* 积分也非对称：负向（制动）收窄到 -500，理由同上 */
        if (s_speed_integ > 1200.0f) { s_speed_integ = 1200.0f; }
        if (s_speed_integ < -500.0f) { s_speed_integ = -500.0f; }
    }

    p_term = SPEED_KP * err;

    /* ---- P 项限幅 ----
     *
     * ⚠️ 这是防"冲过头"的关键。
     *
     * 前馈已经给出了维持转速所需的主要电流，P 只负责纠偏。
     * 但启动瞬间误差可以很大（目标 3000 而实际 0），
     * 5 × 3000 = 15000mA 的 P 项会把电流顶到限幅，转子被猛推，
     * 等转速上来后惯性又把转速带过目标 —— 就是"冲过头"。
     *
     * 限到 ±4000mA：加速仍然有力（加前馈后总量约 6000~8000mA），
     * 但不会把 15A 全砸上去。实测超调明显减小。 */
    /* ⚠️ 非对称限幅：加速方向给足，制动方向收窄。
     *
     *   对称限幅 ±4000 时，500rpm 的启动会出现：
     *     6000mA 把转速推到 779（超调 56%）→ 转速环看到误差 -279，
     *     P 项直接给 -1116mA、积分也在负向猛积 → 电流砍到 276mA
     *     → 转速掉到 335（-33%）→ 再加速 → 又冲过 …… 来回摆。
     *
     *   低速时转速反馈一圈才更新一次（500rpm 是 171ms），
     *   这么强的制动力根本来不及收手，必然过冲。
     *
     *   所以：加速侧保持 4000（要有力），制动侧收到 900（够用就好）。
     *   转速超调后靠"柔和收力 + 自然摩擦衰减"落回目标，
     *   而不是一脚刹车再重新起步。 */
    if (p_term > 4000.0f) { p_term = 4000.0f; }
    if (p_term < -900.0f) { p_term = -900.0f; }

    out = SPEED_FF_OFFSET_MA + (s_speed_rpm_ramp * SPEED_FF_MA_PER_RPM)
        + p_term + s_speed_integ;

    /* ---- 加速期的电流下限（线性收尾，避免突变振荡）----
     *
     * 实测现象：加速段很平滑（电流恒定 4200mA，转速单调上升），
     * 但一到目标转速就持续振荡（±300rpm，波动 14.6%）。
     *
     * 原因是下限"突然解除"：
     *   接近目标 → 下限从 4200 一下跳回 0 → 电流骤降 → 转速掉
     *   → 转速环又加大电流 → 冲过目标 → 再掉 …… 来回振荡。
     *
     * 改法：下限随"离目标还有多远"线性下降 ——
     *   刚开始加速（离目标远）：下限 = 4200mA
     *   接近目标（离目标近）：下限逐渐降到 0
     * 这样下限是"淡出"的，转速环可以平滑接管。 */
    {
        if ((s_speed_rpm_tgt > 300.0f) && (rpm_now < s_speed_rpm_tgt))
        {
            /* 只在**最后 15%** 才开始淡出，前面 85% 都保持满额加速力。
             *
             * 试过"从 0 就线性淡出"（ratio = 1 - rpm/goal）：
             * 中段只剩 1800mA 的下限，加速无力，3.7 秒才到 1700rpm（实测）。
             * 所以淡出区必须窄，只用来避免"到点突变"。 */
            const float band   = s_speed_rpm_tgt * 0.15f;
            float       ratio  = (s_speed_rpm_tgt - rpm_now) / band;

            if (ratio > 1.0f) { ratio = 1.0f; }
            if (ratio < 0.0f) { ratio = 0.0f; }

            {
                float floor_ma = SPEED_IQ_ACCEL * ratio;

                if (out < floor_ma)
                {
                    out = floor_ma;
                }
            }
        }
    }

    /* 总输出限幅 */
    if (out > FOC_IQ_MAX_MA)
    {
        out = FOC_IQ_MAX_MA;
    }
    else if (out < SPEED_IQ_MIN)
    {
        out = SPEED_IQ_MIN;     /* 允许小的负电流 —— 主动制动，见 SPEED_IQ_MIN 说明 */
    }

    bldc_foc_set_iq(out);
}

/* 启动到指定转速：开环拖起来 → 切霍尔闭环 → 转速闭环接管
 *
 * rpm: 目标机械转速（例如 3000）
 * 返回 false 表示 DRV 故障或电流环没能启动。 */
bool bldc_start_speed(float rpm)
{
    if (rpm < SPEED_RPM_MIN) { rpm = SPEED_RPM_MIN; }
    if (rpm > SPEED_RPM_MAX) { rpm = SPEED_RPM_MAX; }

    /* ---- 两段式启动：先在低速站稳，再冲到目标 ----
     *
     * 为什么必须分开：
     *   从**静止**起步和从"已经在转"加速，是完全不同的两件事。
     *   前者要突破静摩擦（这台电机需要 6000mA 才动），
     *   后者没有静摩擦，用不大的电流就能平滑加速。
     *
     *   如果直接从静止冲 5000rpm，转速环会一直给大电流，
     *   3000mA 的去推 500rpm 就是 2 倍，必然冲过头再刹车，体感很顿。
     *
     * 做法：
     *   阶段1  目标设成 SPEED_BOOT_RPM（低速），用适合低速的小电流稳住
     *   阶段2  转速稳定后，把目标切到用户要的转速，让斜坡平滑加速
     *
     * 用户设的目标本来就低于低速门槛时，直接一段到位（没必要两段）。 */
    s_speed_rpm_final = rpm;

    /* ⚠️ 两段式启动已停用（2026-12-31）。
     *
     * 实测：500rpm 的稳态波动有 26.6%，转速一直跑出 ±15% 的"站稳"窗口，
     * settle 计时被反复重置，永远切不到最终目标 —— 结果大部分档位
     * 卡在 500rpm 就上不去了，比单段还差。
     *
     * 要重新启用得先把低速稳态做稳（那是转速反馈延迟导致的，
     * 不是调参能解决的）。代码和 SPEED_BOOT_* 参数保留在这里。 */
    s_speed_rpm_tgt = rpm;
    s_boot_phase    = false;

    s_boot_settle_ms = 0U;

    s_speed_integ    = 0.0f;
    s_speed_integ_ms = 0U;
    s_speed_mode     = true;

    /* 斜坡从 0 开始：避免启动瞬间目标从 0 跳到 3000 造成的大电流冲击。
     * 由 SPEED_RAMP_RPM_S 控制爬升速率，PI 跟随的始终是这个中间量。 */
    s_speed_rpm_ramp = 0.0f;

    /* 故意设成 -1，让第一次 tick 一定判定为"反馈更新了"，
     * 否则启动瞬间 erpm 和初值都是 0，会被跳过、给不出启动电流。 */
    s_speed_last_erpm = -1;
    s_speed_last_ms   = 0U;
    s_speed_zero_ms   = 0U;
    s_start_retry     = 0U;

    /* 用足够大的初始电流把转子拖起来。
     * 不能直接给转速环输出 —— 零速时它看不到反馈，只会一直顶在限幅。 */
    if (!bldc_start_foc(SPEED_IQ_STARTUP))
    {
        s_speed_mode = false;
        return false;
    }

    return true;
}

/* 运行中改目标转速 */
void bldc_set_speed(float rpm)
{
    if (rpm < SPEED_RPM_MIN) { rpm = SPEED_RPM_MIN; }
    if (rpm > SPEED_RPM_MAX) { rpm = SPEED_RPM_MAX; }

    /* 运行中改目标：直接生效，同时取消两段式的低速阶段
     * （用户明确要新目标了，没必要还卡在 500rpm 上）。 */
    s_speed_rpm_final = rpm;
    s_speed_rpm_tgt   = rpm;
    s_boot_phase      = false;

    /* 目标大幅下降时清掉积分，否则它会顶着大电流迟迟不降速 */
    if (rpm < ((float)bldc_erpm() / BLDC_POLE_PAIRS))
    {
        s_speed_integ = 0.0f;
    }
}

void bldc_speed_mode_off(void)
{
    s_speed_mode  = false;
    s_speed_integ = 0.0f;
}

bool  bldc_speed_mode(void)  { return s_speed_mode; }
float bldc_speed_rpm_tgt(void) { return s_speed_rpm_tgt; }
float bldc_speed_rpm_now(void) { return s_speed_rpm_now; }

void bldc_foc_set_omega(float deg_per_sec)
{
    s_foc_omega_tgt = deg_per_sec;

    /* ⚠️ 同时更新"角度是否固定"的标志。
     *
     * 之前只改了速度，没动 s_foc_theta_fixed —— 而它是 !FOC 启动时
     * 按当时 omega 是否为 0 决定的。结果运行时发 !OMEGA,180 虽然存下了速度，
     * 但角度推进的 if 条件不成立，theta 永远是 0，
     * 表现就是"电流环正常但转子纹丝不动"。
     *
     * 现在：给速度就解除冻结，给 0 就冻结回固定角度模式。
     * 注意实际速度是渐变逼近 s_foc_omega_tgt 的（软启动）。 */
    s_foc_theta_fixed = (deg_per_sec == 0.0f) ? true : false;

    if (deg_per_sec == 0.0f)
    {
        s_foc_omega = 0.0f;     /* 要停就立刻停，不留惯性 */
    }
}

void bldc_foc_stop(void)
{
    s_foc_on = false;
    s_foc_iq_ref_tgt = 0.0f;
}

float bldc_foc_iq(void)      { return s_foc_iq; }
float bldc_foc_id(void)      { return s_foc_id; }
float bldc_foc_vq(void)      { return s_foc_vq; }
float bldc_foc_vd(void)      { return s_foc_vd; }
float bldc_foc_iq_ref(void)  { return s_foc_iq_ref; }
float bldc_foc_theta(void)   { return s_foc_theta; }
float bldc_foc_iq_filt(void) { return s_foc_iq_filt; }
float bldc_foc_id_filt(void) { return s_foc_id_filt; }
float bldc_foc_omega_meas(void) { return s_omega_meas; }
bool  bldc_foc_omega_valid(void) { return s_omega_valid; }

/* 插值诊断：把内部中间量暴露出来，用于定位"插值一开就失控"的原因 */
uint8_t bldc_foc_hall_step_now(void) { return s_hall_last_step; }
float   bldc_foc_sector_start(void)  { return s_sector_start_deg[s_hall_last_step]; }

/* ---- 逐扇区角度微调（闭环自校正用）----
 *
 * 设置某个扇区的角度偏移，单位 0.1 度（整数，避免上位机浮点传输）。
 * 范围限 ±300（= ±30°）—— 再大说明宽度标定本身错了，不该用这个补。
 * 返回 false 表示参数越界。 */
bool bldc_angle_off_set(uint8_t step, int16_t deg10)
{
    if ((step < 1U) || (step > 6U))
    {
        return false;
    }

    if ((deg10 < -300) || (deg10 > 300))
    {
        return false;
    }

    s_angle_off[step] = (float)deg10 * 0.1f;

    return true;
}

/* 读某个扇区的偏移，单位 0.1 度 */
int16_t bldc_angle_off_get(uint8_t step)
{
    if ((step < 1U) || (step > 6U))
    {
        return 0;
    }

    return (int16_t)(s_angle_off[step] * 10.0f);
}

/* 把所有偏移清零（重新标定时用） */
void bldc_angle_off_clear(void)
{
    uint8_t i;

    for (i = 0U; i < 7U; i++)
    {
        s_angle_off[i] = 0.0f;
    }
}
float   bldc_foc_sector_width(void)  { return s_sector_width_deg[s_hall_last_step]; }
float   bldc_foc_sector_elapsed_ms(void)
{
    return (float)(bsp_now_us() - s_foc_edge_us) * 1.0e-3f;
}

/* 三相占空比（直接从 TIM1 的 CCR 读，验证 vd/vq 是否真的落到硬件上）
 *
 * 用途：当 vq 读数和理论反电动势不符时，用它判断到底是
 *   (a) PI 输出的 vq 本身就小，还是
 *   (b) vq 算对了但写入 CCR 时出了错。 */
uint16_t bldc_foc_duty_a(void) { return (uint16_t)TIM1->CCR3; }   /* U 相 = CH3 */
uint16_t bldc_foc_duty_b(void) { return (uint16_t)TIM1->CCR2; }   /* V 相 = CH2 */
uint16_t bldc_foc_duty_c(void) { return (uint16_t)TIM1->CCR1; }   /* W 相 = CH1 */

float bldc_sine_theta(void)
{
    return s_sine_theta;
}

float bldc_sine_get_freq(void)
{
    return s_sine_freq_hz;
}

float bldc_sine_get_tgt(void)
{
    return s_sine_freq_tgt;
}

float bldc_sine_get_amp(void)
{
    return s_sine_amp;
}

/* -------------------------------------------------------------------------- */
/* FOC 电流环：一拍（25kHz 调用）                                               */
/* -------------------------------------------------------------------------- */
/* -------------------------------------------------------------------------- */
/* 角度更新：必须是每一拍最先做的事                                              */
/* -------------------------------------------------------------------------- */
/* ⚠️ 为什么角度要放在最前面：
 *
 *   Park 变换（算 id/iq）和反 Park（算输出电压）必须用**同一个** θ。
 *   原来的顺序是：
 *       采电流 → Park(旧θ) → PI → 更新θ → 反Park(新θ) → 输出
 *   Park 和输出用的 θ 差了一拍。平时这一拍的差别很小，但霍尔跳变时
 *   θ 会瞬间变几十度，这个错位就变成了巨大的角度误差：
 *   PI 算出的 vd/vq 是基于旧角度的，却按新角度输出 —— 电压矢量方向错乱，
 *   电流冲击、转矩反向，实测表现为 iq 读数符号乱跳（+6000 变成 -434）。
 *
 *   现在改成每拍先更新 θ，后面全部用它。 */
static void bldc_foc_update_theta(void)
{
    if (s_foc_theta_fixed)
    {
        return;         /* 固定角度模式：θ 由 !FOC/!ALIGN 指定，不更新 */
    }

    if (s_foc_hall_mode)
    {
        /* ⚠️ 必须用去抖版本。直接用 hal_hall_step() 会把 PWM 耦合的
         * 霍尔毛刺当成真实跳变，导致 ω 虚高 10 倍、插值彻底失效。 */
        uint8_t hs = hal_hall_step_foc();

        if ((hs < 1U) || (hs > 6U))
        {
            return;     /* 霍尔无效码：保持上一次的角度 */
        }

        if (hs != s_hall_last_step)
        {
            /* ---- 霍尔刚跳变：用整圈法更新角速度 ----
             *
             * 一个电周期 = step 6 到下一个 step 6 = 360°。
             * 这样算出来的 ω 不依赖扇区宽度表（那张表是标定值，
             * 而标定时转子没完全对准，实际宽度有偏差）。 */
            /* ---- 时间戳：优先用 EXTI 中断记录的那个 ----
             *
             * 轮询只能知道"这一拍发现了跳变"，真实边沿可能发生在
             * 最多 100µs 之前。5000rpm 时扇区只有 190~476µs，
             * 这个偏差是致命的。
             *
             * EXTI 中断在边沿发生的那一刻就记下 DWT 计数，精度 1µs。 */
            uint32_t now = bsp_now_us();
            uint32_t exti_us = s_hall_exti_us;

            /* 优先用 EXTI 中断记录的边沿时刻（精度 1µs）。
             * 时效判断：500µs 内才算新鲜 —— 超过说明没有新边沿，用当前时刻。 */
            if ((exti_us != 0U) && ((now - exti_us) < 500U))
            {
                now = exti_us;
            }

            if (hs == 6U)
            {
                /* ⚠️ 这里是 == 5 而不是 == 6：
                 *
                 * 从 step 6 回绕到 step 6 的这 6 次跳变里，
                 * 最后一次（1 → 6）走的是本分支，不会执行下面的 cnt++。
                 * 所以计数只累加到 5：
                 *   6(起点,cnt=0) → 5(cnt=1) → 4(2) → 3(3) → 2(4) → 1(5) → 6(检查)
                 *
                 * 之前写 == 6 导致条件永远不成立，ω 一直是 0、valid 一直是 0，
                 * 插值从未真正工作过。 */
                if (s_cycle_valid && (s_cycle_step_cnt == 5U))
                {
                    uint32_t cycle_us = now - s_cycle_start_us;

                    /* 高速时扇区法在工作，整圈法是滞后的，别去覆盖它 */
                    bool sector_active = (s_omega_sector_valid && (s_omega_meas > 50000.0f));

                    /* 合理范围：1ms（约 3400 erpm 上限）到 200ms（约 17 erpm 下限）
                     * 注意上限放宽到 3400 erpm 是因为这里只做合理性检查，
                     * 真正的转速范围由电机决定。 */
                    if ((!sector_active) && (cycle_us >= 1000U) && (cycle_us <= 200000U))
                    {
                        float omega_new = 360.0e6f / (float)cycle_us;

                        if (s_omega_valid)
                        {
                            /* 低通：每圈才测一次，所以系数取大一些（0.4）
                             * 让它跟得上转速变化，又不至于被单圈抖动带偏。 */
                            s_omega_meas = (s_omega_meas * 0.6f) + (omega_new * 0.4f);
                        }
                        else
                        {
                            s_omega_meas  = omega_new;
                            s_omega_valid = true;
                        }
                    }
                }

                s_cycle_start_us = now;
                s_cycle_step_cnt = 0U;
                s_cycle_valid    = true;
            }
            else
            {
                if (s_cycle_step_cnt < 255U)
                {
                    s_cycle_step_cnt++;
                }
            }

            s_foc_edge_us    = now;
            s_hall_last_step = hs;
        }

        /* ---- 角度计算 ---- */
        {
            float theta;

            if (s_foc_interp_on && s_omega_valid && (s_omega_meas > 1.0f) &&
                (s_omega_meas < SPEED_OMEGA_INTERP_MAX))
            {
                /* ---- 扇区内插值 ----
                 *
                 * θ = 扇区起始角 + ω × 已经过的时间
                 *
                 * 用 ω 而不是"预测扇区时长"：ω 是转速、跨扇区连续，
                 * 所以无论当前扇区是 30° 还是 120°，插值都成立。 */
                uint32_t el_us = bsp_now_us() - s_foc_edge_us;

                /* ⚠️ 超时保护（必须有）：
                 *
                 * 转子停转（或堵住）时霍尔不再跳变，el_us 会一直累加。
                 * 实测过 el 涨到 2198ms、4289654ms（已经摸到 uint32 µs 的
                 * 溢出边界 4294967ms）—— 此时如果还按 ω×el 算角度，
                 * θ 会冲出扇区又被 clamp 住，等于锁死在扇区末端，
                 * 而且计数器一旦回绕，角度会瞬间跳变，Park 变换立刻出错。
                 *
                 * 正常情况：一个扇区最多 r'width/ω' 秒。给 3 倍余量，
                 * 超过就认为状态异常，退回扇区中心角（不插值）。 */
                float sector_expected_us = (s_sector_width_deg[hs] / s_omega_meas) * 1.0e6f;

                if ((float)el_us > (sector_expected_us * 3.0f))
                {
                    /* 超时：转子停了 / ω 估错 / 霍尔丢信号 → 不插值 */
                    theta = s_hall_step_deg[hs] + s_angle_off[hs];
                }
                else
                {
                    float elapsed_s = (float)el_us * 1.0e-6f;
                    float advance   = s_omega_meas * elapsed_s;

                    /* 不能走出本扇区（走满就该跳变了，说明 ω 估大了）。
                     * 留 5% 余量，避免正好卡在边界上。 */
                    float max_adv = s_sector_width_deg[hs] * 0.95f;

                    if (advance > max_adv) { advance = max_adv; }
                    if (advance < 0.0f)    { advance = 0.0f; }

                    /* 逐扇区微调在这里生效（闭环自校正的补偿量） */
                    theta = s_sector_start_deg[hs] + s_angle_off[hs] + advance;

                    /* 极低速时 ω 太小，插值几乎不推进，此时用扇区中心更准
                     * （起始角是扇区边界，误差可达半个扇区宽）。 */
                    if (s_omega_meas < 100.0f)
                    {
                        theta = s_hall_step_deg[hs] + s_angle_off[hs];
                    }
                }
            }
            else
            {
                /* 阶跃跟随（默认，或还没测到 ω）：用该状态的代表角度 */
                theta = s_hall_step_deg[hs] + s_angle_off[hs];
            }

            while (theta >= 360.0f) { theta -= 360.0f; }
            while (theta < 0.0f)    { theta += 360.0f; }

            s_foc_theta = theta;

            /* 转矩脉动标定：按 θ 把当前 iq 累加到 6° 的桶里。
             * 放在角度确定之后、电流环之前，用的是上一拍的 iq 实测值
             * （差一拍对 6° 的分桶没有影响）。 */
            bldc_tq_stat_sample(theta, s_foc_iq_filt, s_foc_id_filt);
        }
    }
    else
    {
        /* 开环推进（I/f），带加速度限制 */
        const float acc = 200.0f * FOC_DT;

        if (s_foc_omega < s_foc_omega_tgt)
        {
            s_foc_omega += acc;

            if (s_foc_omega > s_foc_omega_tgt)
            {
                s_foc_omega = s_foc_omega_tgt;
            }
        }
        else if (s_foc_omega > s_foc_omega_tgt)
        {
            s_foc_omega -= acc;

            if (s_foc_omega < s_foc_omega_tgt)
            {
                s_foc_omega = s_foc_omega_tgt;
            }
        }

        s_foc_theta += s_foc_omega * FOC_DT;

        while (s_foc_theta >= 360.0f) { s_foc_theta -= 360.0f; }
        while (s_foc_theta < 0.0f)    { s_foc_theta += 360.0f; }
    }
}

static void bldc_foc_step(void)
{
    uint16_t raw[ADC_IDX_MAX];
    float    ia;
    float    ib;
    float    ic;
    float    ialpha;
    float    ibeta;
    float    id;
    float    iq;
    float    ed;
    float    eq;
    float    p_d;
    float    p_q;
    float    integ_d;
    float    integ_q;
    float    vd;
    float    vq;
    const float vmax = FOC_V_MAX;

    /* ---- 0. 先更新角度 ----
     *
     * Park 和反 Park 必须用同一个 θ，见 bldc_foc_update_theta 的说明。 */
    bldc_foc_update_theta();

    /* ---- 1. 采三相电流 ----
     *
     * 直接在这里读 ADC，而不是用 1ms 节拍存下的 meas_last()：
     * 电流环跑在 25kHz，用 1ms 前的数据等于引入 1ms 纯延迟，
     * 对 500Hz 带宽的环路是灾难（相位滞后 180°，直接振荡）。 */
    if (!hal_adc_read(raw))
    {
        return;     /* DMA 竞态没过：保持上一拍输出，不更新 */
    }

    ib = (float)meas_current_ma(raw[ADC_IDX_IB], ADC_IDX_IB);
    ic = (float)meas_current_ma(raw[ADC_IDX_IC], ADC_IDX_IC);

    /* IA 通道（PC0）有硬件漏电缺陷，实测比真实值小一个数量级，
     * 所以用基尔霍夫定律推算：星形接法下 ia + ib + ic = 0。 */
    ia = -(ib + ic);

    /* ---- 1.5 快速过流保护（25kHz 级）----
     *
     * ⚠️ 为什么要在中断里再做一次，而不是只靠 1ms 的 bldc_protect_check：
     *
     *   1ms 检查是"抽样"——它每毫秒才看一次电流。而电流环跑在 25kHz，
     *   两次检查之间有 25 个控制周期。角度错、PI 失控或者转子突然堵转时，
     *   电流能在这 1ms 内冲到几十安（实测堵转时冲到 26A 还继续涨）。
     *   等 1ms 那一次检查时，MOS 已经在承受大电流了。
     *
     *   这里每一拍都看，连续若干拍超限就立即停机。
     *
     * 阈值分级（和 1ms 那套配合，不重叠）：
     *   本处   > 120A 连续 1ms   → 立即跳闸（救命级，正常绝不该到）
     *   1ms 处 > 50A 持续 5ms    → 跳闸（运转允许到 50A）
     *   1ms 处 > 15A + 堵转 250ms → 跳闸（真正的堵转判据）
     *
     * ⚠️ 为什么从 60A/400µs 放宽到 120A/1ms：
     *
     *   实测 5000rpm 稳态运行时会偶发跳闸，故障记录显示
     *   ipeak=91165mA（91A）而当时的 iq 只有 2~3A ——
     *   电流环的输出根本不可能产生 91A，这是**采样尖峰**。
     *
     *   之前也验证过 ADC 会偶发饱和（静止时读到 32767，
     *   对应满量程 164A），说明模拟通道存在瞬时异常值。
     *
     *   所以：提高阈值 + 延长确认时间，让这种单点假值不会触发跳闸；
     *   真正的过流（持续 1ms）仍然会被抓住。
     *
     *   硬件层面还有 DRV8323 自己的 OCP 作为最后防线 ——
     *   软件这层是"第二道"，不必卡得那么死。 */
#define FOC_OCP_FAST_MA     120000   /* 瞬时危险阈值（放宽，躲采样尖峰）*/
#define FOC_OCP_FAST_TICKS  25U      /* 连续多少拍（25 × 40µs = 1ms）*/

    {
        float ipeak = ia;

        if (ib > ipeak)       { ipeak = ib; }
        if (ic > ipeak)       { ipeak = ic; }
        if ((-ia) > ipeak)    { ipeak = -ia; }
        if ((-ib) > ipeak)    { ipeak = -ib; }
        if ((-ic) > ipeak)    { ipeak = -ic; }

        if (ipeak > (float)FOC_OCP_FAST_MA)
        {
            if (++s_foc_ocp_cnt >= FOC_OCP_FAST_TICKS)
            {
                s_foc_ocp_cnt     = 0U;
                s_fault_code      = FLT_OCP_FAST;
                s_fault_ipeak     = (int32_t)ipeak;
                s_fault_rpm       = (int32_t)s_speed_rpm_now;
                bldc_enter_fault();     /* 内部会清 s_foc_on、关 MOE、关 DRV */
                return;
            }
        }
        else
        {
            s_foc_ocp_cnt = 0U;
        }
    }

    /* ---- 2. Clarke + Park：三相 → αβ → dq ---- */
    foc_clarke(ia, ib, ic, &ialpha, &ibeta);
    foc_park(ialpha, ibeta, s_foc_theta, &id, &iq);

    s_foc_id = id;
    s_foc_iq = iq;

    /* 低通滤波（时间常数 64 拍 = 2.56ms），用于诊断时看真实的平均值。
     * 瞬时值会因为 θ 阶跃跳变而剧烈波动，不代表控制失效。 */
    s_foc_id_filt += (id - s_foc_id_filt) * 0.015625f;    /* 1/64 */
    s_foc_iq_filt += (iq - s_foc_iq_filt) * 0.015625f;

    /* ---- 3. 参考电流做斜坡 ----
     *
     * 直接给阶跃会让 PI 瞬间算出一个巨大的电压，电流冲过头触发过流保护
     * （旧工程实测过）。这里每拍只让参考值走一小步。 */
    {
        const float step_mA = FOC_IQ_RAMP * FOC_DT * 1000.0f;   /* 20 mA/ms × 0.04ms = 0.8 mA */

        if (s_foc_iq_ref < s_foc_iq_ref_tgt)
        {
            s_foc_iq_ref += step_mA;

            if (s_foc_iq_ref > s_foc_iq_ref_tgt)
            {
                s_foc_iq_ref = s_foc_iq_ref_tgt;
            }
        }
        else if (s_foc_iq_ref > s_foc_iq_ref_tgt)
        {
            s_foc_iq_ref -= step_mA;

            if (s_foc_iq_ref < s_foc_iq_ref_tgt)
            {
                s_foc_iq_ref = s_foc_iq_ref_tgt;
            }
        }
    }

    /* ---- 4. PI 调节（标准位置式 + 抗饱和）----
     *
     * ---- 转矩脉动前馈 ----
     *
     * 在参考值上叠加一个与电角度同步的补偿量，抵消 6 倍频转矩脉动
     * （!TQP 实测 6 次谐波 45.9mA，是最强成分）。
     *
     * 为什么加在电流参考上而不是电压上：
     *   转矩正比于 iq，直接在 iq 上补偿最直接。加在电压上还要经过
     *   电机的电气时间常数（L/R = 5µH/0.013Ω = 385µs），相位会滞后。
     *
     * 为什么必须在 25kHz 这里算：
     *   转速环每圈才跑一次（1200rpm 时 8.5ms），而 6 倍频脉动周期只有
     *   0.95ms（1050Hz）—— 转速环根本看不到，也来不及。
     *
     * 补偿表是固定的前馈，不构成闭环，不会像角度自校正那样正反馈发散。 */
    {
        float iq_ref_eff = s_foc_iq_ref;

        if (s_foc_hall_mode)
        {
            /* 用 s_foc_theta（全局，上面角度分支算完存下的），
             * 不是局部的 theta —— 那个出了 if 块就没了 */
            iq_ref_eff += bldc_tq_comp_ma(s_foc_theta);
        }

        ed = s_foc_id_ref - id;         /* d 轴参考恒为 0：不产生无效电流 */
        eq = iq_ref_eff - iq;           /* q 轴 = 转矩电流（含脉动前馈）*/
    }

    p_d = FOC_KP * ed;
    p_q = FOC_KP * eq;

    integ_d = s_foc_integ_vd + (FOC_KI * ed * FOC_DT);
    integ_q = s_foc_integ_vq + (FOC_KI * eq * FOC_DT);

    /* 抗积分饱和：输出已顶到限幅、误差还在同方向推 → 撤销这一步积分 */
    if (((p_d + integ_d) > vmax) && (ed > 0.0f))
    {
        integ_d = s_foc_integ_vd;
    }
    else if (((p_d + integ_d) < -vmax) && (ed < 0.0f))
    {
        integ_d = s_foc_integ_vd;
    }

    if (((p_q + integ_q) > vmax) && (eq > 0.0f))
    {
        integ_q = s_foc_integ_vq;
    }
    else if (((p_q + integ_q) < -vmax) && (eq < 0.0f))
    {
        integ_q = s_foc_integ_vq;
    }

    s_foc_integ_vd = foc_clampf(integ_d, -vmax, vmax);
    s_foc_integ_vq = foc_clampf(integ_q, -vmax, vmax);

    vd = foc_clampf(p_d + s_foc_integ_vd, -vmax, vmax);
    vq = foc_clampf(p_q + s_foc_integ_vq, -vmax, vmax);

    s_foc_vd = vd;
    s_foc_vq = vq;

    /* ---- 6. 输出：反 Park + 正弦调制 ---- */
    foc_output_dq(vd, vq, s_foc_theta);
}

uint32_t bldc_tick_count(void)
{
    return s_sine_tick_cnt;
}
