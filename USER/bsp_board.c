/**
  ******************************************************************************
  * @file    bsp_board.c
  * @brief   板级支持实现
  ******************************************************************************
  */
#include "bsp_board.h"
#include "main.h"

/* ---- DWT 周期计数器（微秒计时用）----
 *
 * 为什么用 DWT 而不是定时器：
 *   旧工程用 TIM5 的 CNT 当时间戳，结果 TIM5 的捕获通道根本没使能、
 *   计数单位也不是 1µs，算出来的电转速在 -4786 ~ +1781 之间乱跳
 *   （按霍尔边沿率应该是 +1690）。换成 DWT 后不受任何外设配置影响。
 *
 * 频率取自 SystemCoreClock，480MHz 时 1µs = 480 个周期。 */
static uint32_t s_us_per_tick = 1U;         /* 1µs 对应多少个 CPU 周期 */
static volatile uint32_t s_ms_tick;         /* 毫秒节拍计数 */
static bsp_tick_cb_t s_tick_cb;             /* 1ms 回调 */

/* -------------------------------------------------------------------------- */
/* 微秒计时                                                                    */
/* -------------------------------------------------------------------------- */

bool bsp_board_init(void)
{
    /* 1) 打开 DWT（Data Watchpoint and Trace）的周期计数器
     *
     * 顺序固定：先解锁、再使能 CYCCNT、最后清零。
     * 解锁魔数 0xC5ACCE55 是 ARM 规定的（CoreSight 架构）。 */
    CoreDebug->DEMCR |= CoreDebug_DEMCR_TRCENA_Msk;
    DWT->LAR          = 0xC5ACCE55UL;
    DWT->CTRL        |= DWT_CTRL_CYCCNTENA_Msk;
    DWT->CYCCNT       = 0U;

    /* 2) 算 1µs 是多少个周期
     *    SystemCoreClock 是 AHB 上面的 CPU 主频（本工程 480MHz）。 */
    s_us_per_tick = SystemCoreClock / 1000000U;

    if (s_us_per_tick == 0U)
    {
        s_us_per_tick = 1U;     /* 理论上不可能，防除零 */
    }

    s_ms_tick = 0U;
    s_tick_cb = 0;

    return true;
}

uint32_t bsp_now_us(void)
{
    /* CYCCNT 是 32 位、自由运行、溢出后自然回绕。
     * 除法在 480MHz 下约 15 个周期，1kHz 控制节拍里调用完全无压力。 */
    return (uint32_t)(DWT->CYCCNT / s_us_per_tick);
}

/* -------------------------------------------------------------------------- */
/* 毫秒节拍                                                                    */
/* -------------------------------------------------------------------------- */

void bsp_tick_inc(void)
{
    s_ms_tick++;
}

uint32_t bsp_time_ms(void)
{
    return s_ms_tick;
}

void bsp_set_tick_callback(bsp_tick_cb_t cb)
{
    s_tick_cb = cb;
}

/* -------------------------------------------------------------------------- */
/* 1ms 节拍入口（由 TIM6 中断调用）                                            */
/* -------------------------------------------------------------------------- */

void bsp_on_tim6_tick(void)
{
    bsp_tick_inc();

    /* 控制逻辑挂这里跑，保证节拍不受主循环影响。
     *
     * 注意：这是在中断上下文里，回调里不能有阻塞操作
     * （不能 HAL_Delay、不能等串口发送完成）。 */
    if (s_tick_cb != 0)
    {
        s_tick_cb();
    }
}

/* ========================================================================== */
/* 独立看门狗（IWDG）                                                          */
/* ========================================================================== */
/* 为什么需要：小车一旦跑起来，固件卡死（死循环、HardFault、某个外设等待超时）
 * 就意味着电机保持最后的状态、失控。没有看门狗时只能断电重启。
 *
 * 这个工程在 2027-01-01 调试反转时真的遇到了固件卡死：
 * 反转启动后串口不再响应，电机停在某个状态 —— 现场只能拔电。
 *
 * 超时选 2 秒：
 *   太短（<500ms）会被正常的阻塞操作（遥测 5.2ms、HAL_Delay(20)）误触发；
 *   太长（>5s）对小车来说制动距离已经不可接受。
 *   2 秒是"明显异常"和"不至于误判"的折中。
 *
 * ⚠️ 看门狗复位会关闭 PWM 输出，电机进入**自由滑行**状态（不是主动刹车）。
 *    对坡道停车不安全 —— 真正的安全停车要配合控制侧的主动制动，
 *    这里只保证"不会一直失控"。 */

#define IWDG_KR_KEY_ENABLE   0xCCCCU
#define IWDG_KR_KEY_ACCESS   0x5555U
#define IWDG_KR_KEY_FEED     0xAAAAU

void bsp_iwdg_init(uint32_t timeout_ms)
{
    /* LSI 约 32kHz。预分频 64 → 500Hz 计数，1 个 tick = 2ms。
     * 重载值 = timeout_ms / 2（上限 4095）。 */
    uint32_t reload = timeout_ms / 2U;

    if (reload < 1U)    { reload = 1U; }
    if (reload > 4095U) { reload = 4095U; }

    IWDG1->KR = IWDG_KR_KEY_ENABLE;      /* 启动 IWDG（LSI 自动开启）*/
    IWDG1->KR = IWDG_KR_KEY_ACCESS;      /* 允许写 PR/RLR */

    IWDG1->PR  = 0x04U;                  /* 预分频 /64 */
    IWDG1->RLR = reload;                 /* 重载值 */

    /* 等 SR 的 PVU/RVU 清零（参数生效）。加超时，避免 LSI 起振慢时卡死。 */
    {
        uint32_t guard = 100000U;

        while ((IWDG1->SR != 0U) && (guard > 0U))
        {
            --guard;
        }
    }

    IWDG1->KR = IWDG_KR_KEY_FEED;        /* 立刻喂一次，否则上电就开始倒计时 */
}

void bsp_iwdg_feed(void)
{
    IWDG1->KR = IWDG_KR_KEY_FEED;
}

/* ========================================================================== */
/* 黑匣子：记录"最后执行到哪" —— 卡死后复位，读出来就知道现场                    */
/* ========================================================================== */
/* 为什么需要：调试反转时遇到"固件卡死、看门狗复位、但不知道卡在哪"。
 * 串口在卡死时读不到，RAM 普通变量在复位时会被清（.bss 初始化）。
 *
 * 做法：在 AXI SRAM 末尾放一块**不被启动代码初始化**的区域（固定地址，
 * 不放进 .bss），把执行进度写进去。复位后这些值还在，用 !BB 读出来。
 *
 * 地址选择：0x2407F000 —— AXI SRAM 是 0x24000000~0x2407FFFF，
 *   - .data/.bss 在 0x24000000 起，约 16KB
 *   - 栈在 0x24004000 附近往下
 *   - ADC DMA 缓冲区在 0x24008000
 *   末尾 4KB 完全没人用。
 *
 * ⚠️ 这块区域不会被清零，所以：
 *    - 首次上电是随机值（有 magic 校验，无效就不显示）
 *    - 每次 bsp_bb_mark 覆盖写，只保留最后一次 */

#define BB_BASE   0x2407F000UL
#define BB_MAGIC  0x42423031UL      /* "BB01" */

typedef struct
{
    uint32_t magic;
    uint32_t seq;       /* 序号：每次 mark 递增，能看出"写了多少次" */
    uint32_t tag;       /* 标记值（调用方自己定义含义）*/
    uint32_t ms;        /* 写下时的时间戳 */
    int32_t  d0;        /* 附加数据 0 */
    int32_t  d1;        /* 附加数据 1 */
    int32_t  d2;        /* 附加数据 2 */
    uint32_t crc;       /* 简单校验 */
} bsp_bb_t;

void bsp_bb_mark(uint32_t tag, int32_t d0, int32_t d1, int32_t d2)
{
    volatile bsp_bb_t *bb = (volatile bsp_bb_t *)BB_BASE;

    bb->magic = BB_MAGIC;
    bb->seq  += 1U;
    bb->tag   = tag;
    bb->ms    = bsp_time_ms();
    bb->d0    = d0;
    bb->d1    = d1;
    bb->d2    = d2;
    bb->crc   = BB_MAGIC ^ tag ^ bb->ms ^ (uint32_t)d0 ^ (uint32_t)d1 ^ (uint32_t)d2;
}

bool bsp_bb_read(uint32_t *seq, uint32_t *tag, uint32_t *ms,
                 int32_t *d0, int32_t *d1, int32_t *d2)
{
    volatile bsp_bb_t *bb = (volatile bsp_bb_t *)BB_BASE;

    if (bb->magic != BB_MAGIC)
    {
        return false;
    }

    if (bb->crc != (BB_MAGIC ^ bb->tag ^ bb->ms
                    ^ (uint32_t)bb->d0 ^ (uint32_t)bb->d1 ^ (uint32_t)bb->d2))
    {
        return false;
    }

    if (seq) { *seq = bb->seq; }
    if (tag) { *tag = bb->tag; }
    if (ms)  { *ms  = bb->ms; }
    if (d0)  { *d0  = bb->d0; }
    if (d1)  { *d1  = bb->d1; }
    if (d2)  { *d2  = bb->d2; }

    return true;
}

void bsp_bb_clear(void)
{
    volatile bsp_bb_t *bb = (volatile bsp_bb_t *)BB_BASE;

    bb->magic = 0U;
}
