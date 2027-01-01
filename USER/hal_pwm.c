/**
  ******************************************************************************
  * @file    hal_motor_pwm.c
  * @brief   TIM1 三相互补 PWM 控制实现
  ******************************************************************************
  */
#include "hal_pwm.h"
#include "main.h"
#include "tim.h"

/* -------------------------------------------------------------------------- */
/* 相 → 通道映射                                                               */
/* -------------------------------------------------------------------------- */
/* CCER 里每个通道有两个使能位：
 *   CCxE  (bit 0/4/8)  —— 上管（CHx）输出使能
 *   CCxNE (bit 2/6/10) —— 下管（CHxN）输出使能
 *
 * 这两个位是六步换相的关键：通过单独开关它们，可以让某一相
 * "下管常通"、"上管斩波" 或者 "上下管全关（悬空）"，
 * 而不用去动 PWM 本身的配置。 */
#define MPWM_CCER_CC1E      (1UL << 0)
#define MPWM_CCER_CC1NE     (1UL << 2)
#define MPWM_CCER_CC2E      (1UL << 4)
#define MPWM_CCER_CC2NE     (1UL << 6)
#define MPWM_CCER_CC3E      (1UL << 8)
#define MPWM_CCER_CC3NE     (1UL << 10)

typedef struct
{
    uint32_t ccer_e;        /* 上管使能位 */
    uint32_t ccer_ne;       /* 下管使能位 */
    uint32_t channel;       /* HAL 通道号 */
} mpwm_phase_map_t;

/* ⚠️ 交叉映射：U→CH3，V→CH2，W→CH1（本板实际布线） */
static const mpwm_phase_map_t s_map_fwd[MPWM_PHASE_MAX] =
{
    { MPWM_CCER_CC3E, MPWM_CCER_CC3NE, TIM_CHANNEL_3 },   /* U */
    { MPWM_CCER_CC2E, MPWM_CCER_CC2NE, TIM_CHANNEL_2 },   /* V */
    { MPWM_CCER_CC1E, MPWM_CCER_CC1NE, TIM_CHANNEL_1 },   /* W */
};

/* ---- 反转：交换 U 和 V 的通道 ----
 *
 * 三相系统里**交换任意两相 = 相序反转 = 磁场反向旋转**。
 *
 * 为什么用这个办法做反转，而不是改 FOC 的角度/电流符号：
 *   改 theta 插值方向 + iq 取负，会同时牵动角度跟踪、转矩方向、
 *   转速环符号三处，实测反转起不来、随后固件还会卡死
 *   （调了 3 小时没定位到根因）。
 *
 *   而交换两相：FOC 内部所有控制量（theta、iq、转速环、保护）
 *   **一个都不用改**，只是把 U/V 的 PWM 输出对调。
 *   所以反转的精度、平滑度天然和正转完全一样 —— 因为它们就是同一套代码。 */
static const mpwm_phase_map_t s_map_rev[MPWM_PHASE_MAX] =
{
    { MPWM_CCER_CC2E, MPWM_CCER_CC2NE, TIM_CHANNEL_2 },   /* U -> CH2（原 V）*/
    { MPWM_CCER_CC3E, MPWM_CCER_CC3NE, TIM_CHANNEL_3 },   /* V -> CH3（原 U）*/
    { MPWM_CCER_CC1E, MPWM_CCER_CC1NE, TIM_CHANNEL_1 },   /* W 不变 */
};

/* 运行时使用的映射（由 hal_mpwm_set_dir 切换）*/
static mpwm_phase_map_t s_map[MPWM_PHASE_MAX] =
{
    { MPWM_CCER_CC3E, MPWM_CCER_CC3NE, TIM_CHANNEL_3 },   /* U */
    { MPWM_CCER_CC2E, MPWM_CCER_CC2NE, TIM_CHANNEL_2 },   /* V */
    { MPWM_CCER_CC1E, MPWM_CCER_CC1NE, TIM_CHANNEL_1 },   /* W */
};

/* 切换转向。dir > 0 正转，dir < 0 反转。
 *
 * ⚠️ 只能在输出关闭时切换：如果正在驱动时换映射，
 *    同一时刻的电流矢量会突然反相，转子被猛拽一下。 */
void hal_mpwm_set_dir(int8_t dir)
{
    uint8_t i;

    if (dir < 0)
    {
        for (i = 0U; i < (uint8_t)MPWM_PHASE_MAX; i++)
        {
            s_map[i] = s_map_rev[i];
        }
    }
    else
    {
        for (i = 0U; i < (uint8_t)MPWM_PHASE_MAX; i++)
        {
            s_map[i] = s_map_fwd[i];
        }
    }
}

static bool        s_inited;
static uint16_t    s_duty;
static mpwm_mode_t s_mode[MPWM_PHASE_MAX];   /* 当前三相各自的状态 */

/* -------------------------------------------------------------------------- */
/* PWM 载波频率                                                                */
/* -------------------------------------------------------------------------- */
/* 为什么是 25kHz：
 *
 *   人耳听觉上限约 20kHz，而电机绕组会把 PWM 载波激励成机械振动。
 *   20kHz 时刚好卡在边缘，敏感的人还能听到"尖尖的"高频啸叫
 *   （实测用户能明显听到）。25kHz 已经超出上限，一般听不到。
 *
 * 为什么不再高（30kHz+）：
 *   开关损耗随频率线性上升，MOS 和 DRV8323H 会明显发热；
 *   而且 ADC 采样序列要在一个 PWM 周期内跑完，留给 ADC 的时间会变少。
 *
 * 25kHz（周期 40µs）时的时间预算：
 *   ADC 序列 = (387.5+387.5+64.5+387.5+387.5) 周期 @75MHz ≈ 22µs
 *   → 占周期 55%，余量充足 ✓
 *   死区 100ns 占周期 0.25%，对低占空比影响可忽略 ✓
 *
 * ⚠️ 改这个频率时，bldc_svc.c 里的 SINE_TICK_DT 必须同步改：
 *     SINE_TICK_DT = 1 / 中断频率 = 1 / 25000 = 4.0e-5
 *     （本工程中心对齐 + RCR=0，每 PWM 周期产生一次更新中断） */
#define MPWM_TIM_CLK_HZ     240000000UL
#define MPWM_PWM_FREQ_HZ    25000UL
#define MPWM_ARR_VALUE      (MPWM_TIM_CLK_HZ / (2UL * MPWM_PWM_FREQ_HZ))

/* -------------------------------------------------------------------------- */
/* 内部工具                                                                    */
/* -------------------------------------------------------------------------- */

/* 写某个通道的 CCER 两位 */
static void mpwm_set_ccer(uint32_t ccer_e, uint32_t ccer_ne, bool e, bool ne)
{
    uint32_t tmp = TIM1->CCER;

    tmp &= ~(ccer_e | ccer_ne);

    if (e)
    {
        tmp |= ccer_e;
    }

    if (ne)
    {
        tmp |= ccer_ne;
    }

    TIM1->CCER = tmp;
}

/* 万份比 → CCR 计数 */
static uint32_t mpwm_duty_to_ccr(uint16_t duty)
{
    if (duty > MPWM_DUTY_MAX)
    {
        duty = MPWM_DUTY_MAX;
    }

    return ((uint32_t)duty * (uint32_t)TIM1->ARR) / MPWM_DUTY_MAX;
}

/* -------------------------------------------------------------------------- */
/* 对外接口                                                                    */
/* -------------------------------------------------------------------------- */

bool hal_mpwm_init(void)
{
    /* ---- 先把 PWM 载波频率设到 20kHz（超出人耳）----
     *
     * CubeMX 生成的 tim.c 里是 ARR=12000（=10kHz），这里覆盖掉。
     * 必须在启动定时器**之前**改，运行中改 ARR 会让计数器跳变、
     * 输出出现一个畸变周期。
     *
     * 改 ARR 后要手动产生一次更新事件（UG），让影子寄存器立即加载新值；
     * 否则要等下一个周期才生效（那样第一个周期还是旧频率）。 */
    if (TIM1->ARR != (uint32_t)MPWM_ARR_VALUE)
    {
        TIM1->ARR       = (uint32_t)MPWM_ARR_VALUE;
        htim1.Init.Period = (uint32_t)MPWM_ARR_VALUE;   /* HAL 内部也同步一份 */
        TIM1->EGR       = TIM_EGR_UG;
        TIM1->CNT       = 0U;
    }

    /* ---- 把重复计数器设成 1 ----
     *
     * ⚠️ 这是电流采样能不能对的关键，之前一直是 RCR=0（CubeMX 默认）。
     *
     * 中心对齐 + RCR=0 时，计数器**上溢和下溢各产生一次更新事件**，
     * 于是：
     *   1. TRGO 每周期发 2 次 → ADC 序列每周期被触发 2 次；
     *   2. DMA 是循环模式、缓冲区只有 5 个槽位，两轮数据会**交错覆盖**，
     *      读出来的三相根本不是同一时刻的；
     *   3. 而且中心对齐的谷点（CNT=0）在 50% 占空比时是"三相上管全通"
     *      （零矢量全高），此时**低侧采样电阻上根本没有电流** ——
     *      ADC 采到的是运放漂移和开关噪声。
     *
     *    实测现象：静止时电流正常（±500mA），一给正弦电压就报 ±50A，
     *    而 2% 幅值在物理上最多 10A —— 完全是采样时刻错造成的假值。
     *
     * RCR=1 之后每 **2 次更新（一个完整 PWM 周期）才产生一次事件**，
     * 所以 TRGO 和中断都变成每个 PWM 周期一次 → 采样和 DMA 都对齐了。
     *
     * ⚠️ 改了之后中断频率 = PWM 频率 = 25kHz（不再是 50kHz），
     *    bldc_svc.c 里的 SINE_TICK_DT 必须是 1/25000 = 4.0e-5。 */
    if (TIM1->RCR != 1U)
    {
        TIM1->RCR         = 1U;
        htim1.Init.RepetitionCounter = 1U;
        TIM1->EGR         = TIM_EGR_UG;
        TIM1->CNT         = 0U;
    }

    /* ---- ADC 触发：恢复用 UPDATE 事件 ----
     *
     * ⚠️ 试过改成 OC4REF（计数器=0，理论上"下管全通"时刻更准），
     *    结果**电机明显变热** —— 实际电流确实变大了，不只是读数问题。
     *
     * 原因：5 个 ADC 通道是顺序转换的（ch10 → ch11 → ch8 → ch18 → ch4），
     * 每个 387.5 cycles = 5.17µs，所以 IC 比 IA 晚约 10.3µs 才采到。
     * 在 40µs 的 PWM 周期里这个延迟足以让三相读数落在不同的开关状态上，
     * 于是 Clarke/Park 变换的输入不同步 → 电流矢量算偏 → 实际电流跑偏。
     *
     * 用 UPDATE 时三相虽然都采在"上管导通"这个不理想的时刻，
     * 但至少是**同一个时刻**，三相之间的相位关系还是对的 ——
     * 实测电流环稳定、转速精度 0.2%、温升正常。
     *
     * 结论：宁可读数偏小但三相同步，也不要单点更准但三相错相。
     * 要真正改善得先用"两相采样+第三相推算"减少通道数，
     * 或者用双 ADC 同时采样（本板 ADC2 通道被 VBUS/NTC 占了）。 */    /* 启动 TIM1 计数器。
     *
     * 这一步不能省：ADC 的采样触发来自 TIM1 的 TRGO（更新事件），
     * 定时器不跑就没有 TRGO，ADC 永远不转换（本工程重建时踩过这个坑，
     * 表现为"ADC 读到的电流电压全是 0"而且不报任何错）。
     *
     * HAL_TIM_PWM_Start 会顺带把 MOE 打开，这里**立刻收回来** ——
     * 初始化阶段不能让六路输出有效，否则上电瞬间可能给电机一个冲击。 */
    if (HAL_TIM_PWM_Start(&htim1, TIM_CHANNEL_1) != HAL_OK)
    {
        return false;
    }

    /* 使能 TIM1 的更新中断（UIE）。
     *
     * ⚠️ HAL_TIM_PWM_Start 只开 CCxE（通道输出），**不会开 UIE**。
     *    不开的话 TIM1_UP_IRQHandler 永远不会被调用，
     *    HAL_TIM_PeriodElapsedCallback 里的 TIM1 分支也就是死代码。
     *
     * 用途：用 10kHz 的更新中断采样霍尔（100µs 分辨率），
     * 测真实的边沿间隔和电转速 —— 判断开环有没有失步必须靠它。
     *
     * 中心对齐 + RCR=0 时，上溢和下溢各产生一次更新，实际是 20kHz。 */
    __HAL_TIM_ENABLE_IT(&htim1, TIM_IT_UPDATE);

    /* 三相全关 + MOE 关闭，确保安全态 */
    hal_mpwm_all_off();

    s_duty   = 0U;
    s_inited = true;

    return true;
}

bool hal_mpwm_set_phase(mpwm_phase_t ph, mpwm_mode_t mode, uint16_t duty)
{
    const mpwm_phase_map_t *m;
    uint32_t ccr;

    if (!s_inited || ((uint32_t)ph >= (uint32_t)MPWM_PHASE_MAX))
    {
        return false;
    }

    m   = &s_map[ph];
    ccr = mpwm_duty_to_ccr(duty);

    switch (mode)
    {
    case MPWM_OFF:
        /* 上下管全关 → 该相悬空。
         * 六步换相里"悬空相"就是靠这个，此时该相反电动势可用来测过零。 */
        mpwm_set_ccer(m->ccer_e, m->ccer_ne, false, false);
        __HAL_TIM_SET_COMPARE(&htim1, m->channel, 0U);
        break;

    case MPWM_LOW:
        /* 下管常通（该相接地）。
         *
         * 做法：CCR 设成 0 → OCxREF 恒低 → 上管一直关；
         * 同时把 CCxE 和 CCxNE **都使能**，下管（互补）就恒通。
         *
         * ⚠️ 为什么 CCxE 也必须置 1：
         *    BDTR.OSSR = disable 时，只要 CCxE=0，HAL 的 off-state 逻辑
         *    会把该通道的输出整体拉成无效状态（下管也跟着被关掉），
         *    结果就是"下管常通"没实现，电机缺一相，表现为抖动、电流不平衡。
         *    这是旧工程踩过的坑。 */
        __HAL_TIM_SET_COMPARE(&htim1, m->channel, 0U);
        mpwm_set_ccer(m->ccer_e, m->ccer_ne, true, true);
        break;

    case MPWM_PWM:
        /* 上管按占空比斩波，下管互补（死区由硬件 DTG 自动插入） */
        __HAL_TIM_SET_COMPARE(&htim1, m->channel, ccr);
        mpwm_set_ccer(m->ccer_e, m->ccer_ne, true, true);
        break;

    default:
        return false;
    }

    return true;
}

bool hal_mpwm_set_three(mpwm_mode_t u, mpwm_mode_t v, mpwm_mode_t w, uint16_t duty)
{
    uint32_t primask;
    uint32_t i;

    if (!s_inited)
    {
        return false;
    }

    /* ---- 三相必须原子地写完，这一步是安全的关键 ----
     *
     * hal_mpwm_set_phase() 是"读 CCER → 改两位 → 写回"的非原子操作。
     * 本函数有两个上下文会进来：
     *   1. 主循环（!EN / !DUTY 命令）
     *   2. 1ms 中断（霍尔换相、调占空比）
     *
     * 如果不关中断，中断可能插在"U 相已改、V/W 相还没改"的中间，
     * 后写的一方把前一方刚设的位覆盖掉，最终停在一个谁都没打算的
     * 相位组合上 —— 典型是两相同时常通 → 上下管直通 → 大电流。
     *
     * 旧工程实测过这个现象："捕获换相一进霍尔模式就 30A 过流"。
     * 本次重建也踩到了：电机只震动不转、电流 ±30A 乱跳。
     *
     * 整段关中断约 1µs，1kHz 节拍下占比 0.1%，换来三相永远同步更新。 */
    primask = __get_PRIMASK();
    __disable_irq();

    s_mode[MPWM_PHASE_U] = u;
    s_mode[MPWM_PHASE_V] = v;
    s_mode[MPWM_PHASE_W] = w;

    s_duty = duty;

    (void)hal_mpwm_set_phase(MPWM_PHASE_U, u, duty);
    (void)hal_mpwm_set_phase(MPWM_PHASE_V, v, duty);
    (void)hal_mpwm_set_phase(MPWM_PHASE_W, w, duty);

    (void)i;

    /* 从中断里调用时 PRIMASK 本来就是 1，这里不能误开中断 */
    if (primask == 0U)
    {
        __enable_irq();
    }

    return true;
}

void hal_mpwm_set_duty(uint16_t duty)
{    uint32_t i;

    if (!s_inited)
    {
        return;
    }

    if (duty > MPWM_DUTY_MAX)
    {
        duty = MPWM_DUTY_MAX;
    }

    /* 同样要原子：调占空比时若被换相插入，可能出现
     * "悬空相被写成斩波"的中间态。 */
    {
        uint32_t primask = __get_PRIMASK();
        __disable_irq();

        s_duty = duty;

        /* 按记住的三相状态重写一遍，只把占空比换掉。
         *
         * 这样 "先换相、再调油门" 和 "先调油门、再换相" 两种顺序都能工作，
         * 也不会出现"把悬空相的 CCR 也设成占空比"这种错误 ——
         * 悬空相若被写成斩波，该相就不是悬空了，六步换相会失去
         * 一个反电动势过零检测点，表现为转矩波动、电流不对称。 */
        for (i = 0U; i < (uint32_t)MPWM_PHASE_MAX; i++)
        {
            (void)hal_mpwm_set_phase((mpwm_phase_t)i, s_mode[i], duty);
        }

        if (primask == 0U)
        {
            __enable_irq();
        }
    }
}

uint16_t hal_mpwm_get_duty(void)
{
    return s_duty;
}

bool hal_mpwm_set_duty_abc(uint16_t da, uint16_t db, uint16_t dc)
{
    uint32_t primask;

    if (!s_inited)
    {
        return false;
    }

    if (da > MPWM_DUTY_MAX) { da = MPWM_DUTY_MAX; }
    if (db > MPWM_DUTY_MAX) { db = MPWM_DUTY_MAX; }
    if (dc > MPWM_DUTY_MAX) { dc = MPWM_DUTY_MAX; }

    /* 三相一起写，必须原子 —— 理由和 set_three 一样：
     * 中间态可能出现某一相占空比还是旧值，造成瞬时不平衡电流。 */
    primask = __get_PRIMASK();
    __disable_irq();

    /* 三相全部设成 PWM 模式（上下管互补、带硬件死区），
     * 然后各写各的 CCR —— 这是正弦驱动区别于六步换相的关键点。 */
    s_mode[MPWM_PHASE_U] = MPWM_PWM;
    s_mode[MPWM_PHASE_V] = MPWM_PWM;
    s_mode[MPWM_PHASE_W] = MPWM_PWM;

    (void)hal_mpwm_set_phase(MPWM_PHASE_U, MPWM_PWM, da);
    (void)hal_mpwm_set_phase(MPWM_PHASE_V, MPWM_PWM, db);
    (void)hal_mpwm_set_phase(MPWM_PHASE_W, MPWM_PWM, dc);

    if (primask == 0U)
    {
        __enable_irq();
    }

    return true;
}

void hal_mpwm_all_off(void)
{
    uint32_t i;

    /* 先关 MOE：这一步下去六路输出立刻全部无效，
     * 是唯一能保证"绝对没有输出"的操作。 */
    __HAL_TIM_MOE_DISABLE(&htim1);

    for (i = 0U; i < (uint32_t)MPWM_PHASE_MAX; i++)
    {
        mpwm_set_ccer(s_map[i].ccer_e, s_map[i].ccer_ne, false, false);
        __HAL_TIM_SET_COMPARE(&htim1, s_map[i].channel, 0U);
        s_mode[i] = MPWM_OFF;       /* 记录也要清，否则后续 set_duty 会复活输出 */
    }

    s_duty = 0U;
}

void hal_mpwm_output_enable(bool en)
{
    if (en)
    {
        __HAL_TIM_MOE_ENABLE(&htim1);
    }
    else
    {
        __HAL_TIM_MOE_DISABLE(&htim1);
    }
}

/* -------------------------------------------------------------------------- */
/* DRV8323H 控制                                                               */
/* -------------------------------------------------------------------------- */

void hal_drv8323_enable(bool en)
{
    if (en)
    {
        HAL_GPIO_WritePin(GPIOD, GPIO_PIN_2, GPIO_PIN_SET);
    }
    else
    {
        HAL_GPIO_WritePin(GPIOD, GPIO_PIN_2, GPIO_PIN_RESET);
    }
}

bool hal_drv8323_calibrate(void)
{
    /* CAL 引脚需要一个高脉冲（至少 20ns，这里给 1ms 足够）。
     * DRV 会在脉冲期间测量并锁存电流运放的偏置。 */
    HAL_GPIO_WritePin(GPIOD, GPIO_PIN_3, GPIO_PIN_SET);
    HAL_Delay(1U);
    HAL_GPIO_WritePin(GPIOD, GPIO_PIN_3, GPIO_PIN_RESET);
    HAL_Delay(1U);

    return !hal_drv8323_fault();
}

bool hal_drv8323_fault(void)
{
    /* nFAULT 低有效：读到 RESET（低）表示有故障 */
    return (HAL_GPIO_ReadPin(GPIOD, GPIO_PIN_4) == GPIO_PIN_RESET);
}
