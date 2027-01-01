/**
  ******************************************************************************
  * @file    comm.c
  * @brief   串口通讯实现
  *
  * 设计取舍：
  *   接收用"轮询 + 行缓冲"。命令频率很低（人手敲），
  *   不需要 DMA 或中断，省事且不会和控制节拍抢优先级。
  *
  *   发送用阻塞 HAL_UART_Transmit。115200 下每帧约 60 字节 = 5.2ms，
  *   所以**只在 100ms 任务里发**，绝不能放进 1ms 控制节拍 ——
  *   否则电机控制会被拖慢 5 倍。
  *
  *   （如果以后要 20kHz 级的遥测，必须改用 DMA 发送。）
  ******************************************************************************
  */
#include "app_comm.h"
#include "bsp_board.h"
#include "hal_hall.h"
#include "hal_pwm.h"      /* hal_drv8323_fault */
#include "hal_adc.h"            /* hal_adc_read_count（诊断） */
#include "alg_meas.h"
#include "app_bldc.h"
#include "main.h"
#include "usart.h"
#include <stdio.h>
#include <stdlib.h>             /* atol */
#include <string.h>

/* ---- 接收行缓冲 ---- */
#define COMM_LINE_MAX   32U

static char    s_line[COMM_LINE_MAX];
static uint8_t s_line_len;
static bool    s_line_overflow;

/* ---- 遥测静默（调试时关掉，避免命令响应被遥测帧挤掉）---- */
static bool    s_quiet;

/* ---- 发送缓冲 ----
 * 256 字节：!BLDC 那条诊断有 12 个字段，128 字节会被截断
 * （实测截在 fault=0，后面的 hz/ticks 全丢）。 */
static char s_tx[512];   /* 波形分块上传需要更大缓冲（见 !WB） */

/* -------------------------------------------------------------------------- */
/* 内部实现                                                                    */
/* -------------------------------------------------------------------------- */

/* -------------------------------------------------------------------------- */
/* 底层收发：直接用寄存器驱动 UART4（PB9=TX / PB8=RX）                          */
/* -------------------------------------------------------------------------- */
/* ⚠️ 为什么是 UART4 而不是 CubeMX 里配的 USART6：
 *
 *   本板的 USB 转串口（CH340）实际飞线接在 **PB9(TX) / PB8(RX)** 上，
 *   对应 UART4。这是旧工程验证过的接线（board.h 里 BSP_DEBUG_UART 默认
 *   BSP_DEBUG_UART_UART4）。
 *
 *   新工程的 CubeMX 按"文档里的 USART6 = PC6/PC7"配置，
 *   结果数据从 PC6 发出去、CH340 接在 PB9 上 —— 现象就是
 *   "MCU 侧 TXE/TC 全部正常、数据确实发出去了，PC 侧一个字节都收不到"。
 *
 *   实测对比确认：烧回旧固件立刻能收到 1350 字节遥测帧，
 *   说明硬件和接线完全正常，纯粹是选错了串口。
 *
 *   所以这里绕过 CubeMX 生成的 USART6，直接初始化 UART4。
 *   CubeMX 那边的 USART6 留着不影响（引脚不同，不冲突），
 *   以后如果想改用 PC6/PC7，把这里换成 USART6 即可。
 *
 * 另一个坑：**不用 HAL_UART_Transmit/Receive**。
 *   HAL 的 UART 句柄有 gState 状态机，HAL_UART_Receive() 超时后
 *   在部分路径上不恢复成 READY，导致后续 HAL_UART_Transmit() 
 *   直接返回 HAL_BUSY、一个字节都不发（本工程实际踩到过：
 *   s_tx 里明明有完整遥测帧，串口上什么都没有）。
 *   直接读写寄存器完全没有这个问题。 */

/* UART4 寄存器（APB1，基址 0x40004C00） */
#define UART4_CR1     (UART4->CR1)
#define UART4_BRR     (UART4->BRR)
#define UART4_ISR     (UART4->ISR)
#define UART4_RDR     (UART4->RDR)
#define UART4_TDR     (UART4->TDR)

#define U_ISR_TXE     (1UL << 7)
#define U_ISR_TC      (1UL << 6)
#define U_ISR_RXNE    (1UL << 5)

/* UART4 的时钟源是 APB1（本工程 120MHz），115200 对应 BRR=1042。
 * 如果以后改了 APB1 分频，这里必须跟着改，否则收到的全是乱码。 */
#define UART4_BRR_115200    1042UL

static bool s_uart_ready;

/* 初始化 UART4：PB9 = TX，PB8 = RX，AF8 */
static void comm_uart4_init(void)
{
    uint32_t v;

    /* 1) 开时钟：GPIOB + UART4 */
    RCC->AHB4ENR  |= RCC_AHB4ENR_GPIOBEN;
    RCC->APB1LENR |= RCC_APB1LENR_UART4EN;

    /* 等时钟稳定（H7 的外设时钟使能后需要几步才能访问寄存器） */
    __DSB();
    __ISB();

    /* 2) PB8/PB9 设成复用功能
     *    MODER 每 2 位一个引脚：PB8 → bit16-17，PB9 → bit18-19，值 0b10 = 复用 */
    v  = GPIOB->MODER;
    v &= ~((3UL << 16) | (3UL << 18));
    v |=  ((2UL << 16) | (2UL << 18));
    GPIOB->MODER = v;

    /* 3) PB8/PB9 的复用功能号 = AF8（UART4）
     *    AFR[1] 管 PB8~PB15，PB8 在 bit0-3，PB9 在 bit4-7 */
    v  = GPIOB->AFR[1];
    v &= ~0xFFUL;
    v |=  0x88UL;           /* PB8 = 8，PB9 = 8 */
    GPIOB->AFR[1] = v;

    /* 4) 输出速度：串口 115200 用低速就够，但设成中速更稳 */
    v  = GPIOB->OSPEEDR;
    v |= ((2UL << 16) | (2UL << 18));
    GPIOB->OSPEEDR = v;

    /* 5) 波特率：APB1 120MHz / 115200 = 1041.67 → 1042 */
    UART4->BRR = UART4_BRR_115200;

    /* 6) 使能：UE(bit0) + TE(bit3) + RE(bit2) */
    UART4->CR1 = USART_CR1_UE | USART_CR1_TE | USART_CR1_RE;

    s_uart_ready = true;
}

static void comm_tx(const char *s, uint16_t len)
{
    uint16_t i;

    if (!s_uart_ready)
    {
        return;
    }

    for (i = 0U; i < len; i++)
    {
        /* 等发送数据寄存器空。加循环上限，防止串口异常时死等
         * （115200 下一个字节约 87µs，这个上限远超它）。 */
        uint32_t guard = 0U;

        while (((UART4_ISR & U_ISR_TXE) == 0U) && (guard < 200000UL))
        {
            guard++;
        }

        if (guard >= 200000UL)
        {
            return;     /* 串口没反应，放弃这一帧，不能让控制节拍卡死 */
        }

        UART4_TDR = (uint8_t)s[i];
    }

    /* 等最后一个字节真正移出去 */
    {
        uint32_t guard = 0U;

        while (((UART4_ISR & U_ISR_TC) == 0U) && (guard < 200000UL))
        {
            guard++;
        }
    }
}

void comm_print(const char *s)
{
    if (s != 0)
    {
        comm_tx(s, (uint16_t)strlen(s));
    }
}

/* 处理一条完整的命令行（已经去掉 \r\n） */
static void comm_handle_line(const char *cmd)
{
    if (cmd[0] != '!')
    {
        return;         /* 不是命令，忽略 */
    }

    cmd++;              /* 跳过 '!' */

    /* ---- !PING ---- */
    if (strcmp(cmd, "PING") == 0)
    {
        comm_print("#OK,PING\r\n");
        return;
    }

    /* ---- !STAT ---- */
    if (strcmp(cmd, "STAT") == 0)
    {
        const meas_t *m = meas_last();

        (void)snprintf(s_tx, sizeof(s_tx),
                       "#OK,STAT,ms=%lu,ok=%d,ia=%ld,ib=%ld,ic=%ld,vbus=%ld,temp=%ld\r\n",
                       (unsigned long)bsp_time_ms(),
                       (int)(m->ok ? 1 : 0),
                       (long)m->ia_ma, (long)m->ib_ma, (long)m->ic_ma,
                       (long)m->vbus_mv, (long)m->temp_dc);
        comm_tx(s_tx, (uint16_t)strlen(s_tx));
        return;
    }

    /* ---- !RAW：5 个通道的原始值和换算值 ---- */
    if (strcmp(cmd, "RAW") == 0)
    {
        const meas_t *m = meas_last();

        (void)snprintf(s_tx, sizeof(s_tx),
                       "#OK,RAW,%u,%u,%u,%u,%u,ia=%ld,ib=%ld,ic=%ld,vbus=%ld,temp=%ld\r\n",
                       (unsigned)m->raw[0], (unsigned)m->raw[1], (unsigned)m->raw[2],
                       (unsigned)m->raw[3], (unsigned)m->raw[4],
                       (long)m->ia_ma, (long)m->ib_ma, (long)m->ic_ma,
                       (long)m->vbus_mv, (long)m->temp_dc);
        comm_tx(s_tx, (uint16_t)strlen(s_tx));

        /* 第二行诊断：ADC 读取成功次数和零点状态。
         * cnt 不涨说明 hal_adc_read 一直失败（DMA 竞态校验没过）。 */
        (void)snprintf(s_tx, sizeof(s_tx), "#OK,ADC,cnt=%lu,zv=%d,ok=%d\r\n",
                       (unsigned long)hal_adc_read_count(),
                       (int)(meas_zero_valid() ? 1 : 0),
                       (int)(m->ok ? 1 : 0));
        comm_tx(s_tx, (uint16_t)strlen(s_tx));
        return;
    }

    /* ---- !HALL：霍尔原始码和换相步 ---- */
    if (strcmp(cmd, "HALL") == 0)
    {
        uint8_t raw  = hal_hall_raw();
        uint8_t step = hal_hall_step();

        (void)snprintf(s_tx, sizeof(s_tx),
                       "#OK,HALL,raw=%u,step=%u,deg=%u\r\n",
                       (unsigned)raw, (unsigned)step,
                       (unsigned)hal_hall_step_deg(step));
        comm_tx(s_tx, (uint16_t)strlen(s_tx));
        return;
    }

    /* ---- !BLDC：电机状态 ---- */
    if (strcmp(cmd, "BLDC") == 0)
    {
        /* erpm 和 edges 是判断"开环有没有失步"的关键：
         *   edges 是真实霍尔边沿数，comm 是程序自己推进的次数。
         *   如果 edges 明显小于 comm，说明转子在打滑/震动，
         *   换相计数照样在涨但转子没跟上 —— 开环看起来"正常"其实失步了。 */
        /* ⚠️ microlib 的 snprintf 在这个工程里表现很怪：
         *   原来的单条长格式串（12 个字段）只输出到 fault=0 就截断；
         *   拆成两次 snprintf + 两次 comm_tx 后，第二行仍然发不出来，
         *   但程序本身是正常的（!PING / !HALL / !STAT 都正常）。
         *
         * 与其继续和库较劲，不如把正弦参数拆成**独立命令** ——
         * 每条命令只格式化一行、字段很少，互相不影响。 */
        (void)snprintf(s_tx, sizeof(s_tx),
                       "#OK,BLDC,%s,st=%u,d=%u,cm=%lu,ed=%lu,er=%ld,flt=%d,hz=%d\r\n",
                       bldc_state_name(), (unsigned)bldc_step(),
                       (unsigned)bldc_duty(),
                       (unsigned long)bldc_commutations(),
                       (unsigned long)bldc_hall_edges(),
                       (long)bldc_erpm(),
                       (int)(hal_drv8323_fault() ? 1 : 0),
                       (int)(bldc_sine_get_freq() * 100.0f));
        comm_tx(s_tx, (uint16_t)strlen(s_tx));
        return;
    }

    /* ---- !SI：正弦驱动的内部状态 ---- */
    if (strcmp(cmd, "SI") == 0)
    {
        (void)snprintf(s_tx, sizeof(s_tx),
                       "#OK,SI,hz=%d,tgt=%d,th=%d,amp=%d,tick=%lu\r\n",
                       (int)(bldc_sine_get_freq() * 100.0f),
                       (int)(bldc_sine_get_tgt()  * 100.0f),
                       (int)(bldc_sine_theta()    * 10.0f),
                       (int)(bldc_sine_get_amp()  * 1000.0f),
                       (unsigned long)bldc_tick_count());
        comm_tx(s_tx, (uint16_t)strlen(s_tx));
        return;
    }

    /* ---- !EN[,duty]：启动电机（六步换相，电压开环）----
     *
     * ⚠️ duty 是**万份比**，且这是电压开环：占空比直接决定绕组电压。
     * 本电机 0.013Ω，1% ≈ 12A、3% ≈ 37A。
     * 默认值从 5% 降到 2%（约 25A），上限由 bldc_set_duty 卡在 3%。 */
    if (strncmp(cmd, "EN", 2) == 0)
    {
        uint16_t duty = 200U;

        if ((cmd[2] == ',') && (cmd[3] != '\0'))
        {
            long v = atol(&cmd[3]);

            if ((v >= 0) && (v <= 300))
            {
                duty = (uint16_t)v;
            }
            else
            {
                comm_print("#ERR,DUTY_MAX_300\r\n");
                return;
            }
        }

        if (bldc_start(duty))
        {
            (void)snprintf(s_tx, sizeof(s_tx), "#OK,START,duty=%u\r\n", (unsigned)duty);
        }
        else
        {
            (void)snprintf(s_tx, sizeof(s_tx), "#ERR,START_FAILED,fault=%d\r\n",
                           (int)(hal_drv8323_fault() ? 1 : 0));
        }

        comm_tx(s_tx, (uint16_t)strlen(s_tx));
        return;
    }

    /* ---- !DUTY,<n>：调油门（万份比 0~10000）---- */
    if (strncmp(cmd, "DUTY,", 5) == 0)
    {
        long v = atol(&cmd[5]);

        /* ⚠️ 上限 300（3%），不是 10000。
         * 这是电压开环，3% 对 0.013Ω 电机已经是 37A 左右。 */
        if ((v >= 0) && (v <= 300))
        {
            bldc_set_duty((uint16_t)v);
            (void)snprintf(s_tx, sizeof(s_tx), "#OK,DUTY,%ld\r\n", v);
        }
        else
        {
            (void)snprintf(s_tx, sizeof(s_tx), "#ERR,DUTY_RANGE\r\n");
        }

        comm_tx(s_tx, (uint16_t)strlen(s_tx));
        return;
    }

    /* ---- !QUIET / !LOUD：遥测静默开关 ---- */
    if (strcmp(cmd, "QUIET") == 0)
    {
        s_quiet = true;
        comm_print("#OK,QUIET\r\n");
        return;
    }

    if (strcmp(cmd, "LOUD") == 0)
    {
        s_quiet = false;
        comm_print("#OK,LOUD\r\n");
        return;
    }

    /* ---- !OFFSET,n：霍尔相位偏移（0~5）---- */
    if (strncmp(cmd, "OFFSET,", 7) == 0)
    {
        long n = atol(&cmd[7]);

        if ((n >= 0) && (n <= 5))
        {
            bldc_debug_offset((uint8_t)n);
            (void)snprintf(s_tx, sizeof(s_tx), "#OK,OFFSET,%ld\r\n", n);
        }
        else
        {
            (void)snprintf(s_tx, sizeof(s_tx), "#ERR,OFFSET_RANGE\r\n");
        }

        comm_tx(s_tx, (uint16_t)strlen(s_tx));
        return;
    }

    /* ---- !SINE[,hz]：正弦驱动（低震动低噪音）----
     * 第一版是电压开环（I/f）：角度按设定电频率推进，不闭环电流。
     * 用来验证"正弦调制能不能让电机平滑转"。 */
    if (strncmp(cmd, "SINE", 4) == 0)
    {
        float hz = 2.0f;

        if ((cmd[4] == ',') && (cmd[5] != '\0'))
        {
            float v = (float)atof(&cmd[5]);

            if ((v >= 0.2f) && (v <= 400.0f))
            {
                hz = v;
            }
        }

        if (bldc_sine_start(hz))
        {
            (void)snprintf(s_tx, sizeof(s_tx), "#OK,SINE,hz=%.2f,duty=%u\r\n",
                           (double)hz, (unsigned)bldc_duty());
        }
        else
        {
            (void)snprintf(s_tx, sizeof(s_tx), "#ERR,SINE_FAILED,fault=%d\r\n",
                           (int)(hal_drv8323_fault() ? 1 : 0));
        }

        comm_tx(s_tx, (uint16_t)strlen(s_tx));
        return;
    }

    /* ---- !FREQ,hz：改正弦电频率 ---- */
    if (strncmp(cmd, "FREQ,", 5) == 0)
    {
        float v = (float)atof(&cmd[5]);

        if ((v >= 0.2f) && (v <= 400.0f))
        {
            bldc_sine_freq(v);
            (void)snprintf(s_tx, sizeof(s_tx), "#OK,FREQ,%.2f\r\n", (double)v);
        }
        else
        {
            (void)snprintf(s_tx, sizeof(s_tx), "#ERR,FREQ_RANGE\r\n");
        }

        comm_tx(s_tx, (uint16_t)strlen(s_tx));
        return;
    }

    /* ---- !DRV,<0|1>：只开关 DRV8323 的使能，不动 PWM 输出 ----
     *
     * 用途：标定电流零点。
     *
     * DRV8323 的电流检测放大器（CSA）需要 ENABLE 拉高才工作。
     * 使能后零电流时输出 VREF/2（约 1.64V，ADC 原始码约 32768）。
     * 如果标零点时 DRV 是关的，CSA 输出是无效电平（实测约 0.4V，
     * 原始码 8000 左右），这样标出来的零点会让所有电流读数带上
     * 一个巨大的固定偏差 —— 表现就是"明明空载却读到几十安"。
     *
     * 正确顺序：!DRV,1（使能，MOE 仍为 0，电机不动）→ 读 !RAW → 标零点。 */
    if (strncmp(cmd, "DRV,", 4) == 0)
    {
        long on = atol(&cmd[4]);

        /* 只在停机状态下允许操作，避免运行时误触 */
        if (bldc_state() != BLDC_STATE_IDLE)
        {
            comm_print("#ERR,DRV_BUSY\r\n");
            return;
        }

        hal_drv8323_enable((on != 0) ? true : false);
        HAL_Delay(50U);     /* 等 CSA 输出稳定 */

        (void)snprintf(s_tx, sizeof(s_tx), "#OK,DRV,%d,fault=%d\r\n",
                       (on != 0) ? 1 : 0,
                       (int)(hal_drv8323_fault() ? 1 : 0));
        comm_tx(s_tx, (uint16_t)strlen(s_tx));
        return;
    }

    /* ---- !CALZERO：标定电流零点 ----
     *
     * ⚠️ 这是电流测量准不准的前提，之前一直没做对。
     *
     * 正确顺序：
     *   1. DRV8323 使能（CSA 才工作，零电流输出 VREF/2 ≈ 32768）
     *   2. MOE = 0（PWM 不输出，电机不转，分流电阻上确实没有电流）
     *   3. 采 64 帧平均作为零点
     *
     * 原来的做法是在**DRV 使能之前**标定 —— 那时 CSA 不工作，
     * 输出是无效电平（实测 raw≈8100，对应 0.4V，而不是 1.64V），
     * 标出来的零点完全错。而且实际上 meas_init 因为 ADC 还没被
     * TIM1 触发（raw 全 0 被跳过）直接返回了 false，
     * 所以后来一直用中点 32768 当零点 —— 而真实零点是 34800 左右，
     * 差了 2000 LSB ≈ 10A，导致所有电流读数带一个固定偏置。
     *
     * 现在就地在"CSA 已工作且无电流"的状态下重标，一步到位。 */
    if (strcmp(cmd, "CALZERO") == 0)
    {
        if (bldc_state() != BLDC_STATE_IDLE)
        {
            comm_print("#ERR,CAL_BUSY\r\n");
            return;
        }

        /* ⚠️ 三件事缺一不可：
         *
         *   1. hal_drv8323_enable(true)  —— CSA（电流检测放大器）必须供电工作。
         *      如果 DRV 是关的，CSA 输出是无效电平（实测 raw≈8238，对应 0.4V），
         *      标出来的"零点"是假的：之后一旦使能 DRV，raw 跳到 34800 左右，
         *      减掉这个假零点就变成 26000 LSB ≈ 130A 的固定偏置。
         *
         *   2. hal_mpwm_output_enable(true) —— MOE 必须开。
         *      MOE=0 时三相输出全关、CSA 输入悬空，同样是无效电平。
         *
         *   3. 三相占空比 = 0 —— 下管全通、上管全关，
         *      相线被短接到地，采样电阻上有确定的 0A。
         *
         * 三者同时满足，CSA 才处在"真实零电流"状态，标出来的零点才对。 */
        hal_drv8323_enable(true);       /* CSA 供电 */
        HAL_Delay(20U);

        hal_mpwm_output_enable(true);   /* MOE 开 */

        /* 占空比 0 = 三相下管常通（不是关断），CSA 输入接地 */
        (void)hal_mpwm_set_duty_abc(0U, 0U, 0U);

        HAL_Delay(50U);                 /* 等输出和 CSA 稳定 */

        if (meas_zero_calibrate())
        {
            comm_print("#OK,CALZERO\r\n");
        }
        else
        {
            comm_print("#ERR,CALZERO_FAILED\r\n");
        }

        return;
    }

    /* ---- !VEC,<deg>,<permille>：输出固定电压矢量（电流标定用）----
     * 三相全 PWM、角度静止 → 电流是稳定直流，可以和万用表对比。 */
    if (strncmp(cmd, "VEC,", 4) == 0)
    {
        float deg = 0.0f;
        long  amp = 50;

        {
            char *c2;

            deg = (float)atof(&cmd[4]);
            c2  = strchr(&cmd[4], ',');

            if (c2 != 0)
            {
                amp = atol(c2 + 1);
            }
        }

        /* ⚠️ 幅值上限必须卡死。
         *
         * !VEC 是**电压开环**：给定占空比就直接加在电机上，没有任何反馈。
         * 本电机相电阻只有约 0.013Ω，线电压 = amp × √3 × 24V：
         *   amp = 2%  → 0.83V → 约 60A
         *   amp = 5%  → 2.1V  → 约 160A
         *   amp = 20% → 8.3V  → 约 600A   ← 会直接烧板
         *
         * 之前允许到 500‰（50%），标定时用 200‰ 差点烧板子。
         * 现在上限压到 30‰（3%），对应约 90A 的极端情况，
         * 而且还要经过下面 40A 的过流保护兜底。
         *
         * 需要更大电流时请用 !FOC（电流闭环），那里有真实的电流反馈。 */
        if ((amp < 1) || (amp > 30))
        {
            comm_print("#ERR,VEC_AMP_RANGE,1..30\r\n");
            return;
        }

        bldc_fixed_vector(deg, (uint16_t)amp);

        (void)snprintf(s_tx, sizeof(s_tx), "#OK,VEC,deg=%d,amp=%d\r\n",
                       (int)deg, (int)amp);
        comm_tx(s_tx, (uint16_t)strlen(s_tx));
        return;
    }

    /* ---- !FOC,<iq_mA>,<theta_deg>,<omega>：电流闭环 ----
     *
     * 例：!FOC,5000,0,0     固定角度 0°，目标 q 电流 5A（测试 PI）
     *     !FOC,5000,0,1800  角度按 1800°/s 推进（=5Hz 电频率），转起来
     *
     * iq 为负则反向。omega=0 表示角度固定（转子会被拉到对齐位置）。 */
    if (strncmp(cmd, "FOC,", 4) == 0)
    {
        float iq   = 0.0f;
        float deg  = 0.0f;
        float omg  = 0.0f;
        char *c2;
        char *c3;

        iq  = (float)atof(&cmd[4]);
        c2  = strchr(&cmd[4], ',');
        c3  = (c2 != 0) ? strchr(c2 + 1, ',') : 0;

        if (c2 != 0)
        {
            deg = (float)atof(c2 + 1);
        }

        if (c3 != 0)
        {
            omg = (float)atof(c3 + 1);
        }

        if ((iq < -30000.0f) || (iq > 30000.0f))
        {
            comm_print("#ERR,FOC_IQ_RANGE\r\n");
            return;
        }

        if (bldc_foc_start(iq, deg, (omg == 0.0f) ? true : false))
        {
            if (omg != 0.0f)
            {
                bldc_foc_set_omega(omg);
            }

            (void)snprintf(s_tx, sizeof(s_tx), "#OK,FOC,iq=%d,deg=%d,omega=%d\r\n",
                           (int)iq, (int)deg, (int)omg);
        }
        else
        {
            (void)snprintf(s_tx, sizeof(s_tx), "#ERR,FOC_FAILED,fault=%d\r\n",
                           (int)(hal_drv8323_fault() ? 1 : 0));
        }

        comm_tx(s_tx, (uint16_t)strlen(s_tx));
        return;
    }

    /* ---- !IQ,<mA>：切到纯转矩模式 ----
     *
     * 用了它就不再是转速闭环了 —— 电流环直接按给定电流跑，
     * 转速随负载漂。调试、测效率、验证角度精度时用。 */
    if (strncmp(cmd, "IQ,", 3) == 0)
    {
        float v = (float)atof(&cmd[3]);

        bldc_speed_mode_off();      /* 先退出转速环，否则它会立刻覆盖这里设的值 */
        bldc_foc_set_iq(v);

        (void)snprintf(s_tx, sizeof(s_tx), "#OK,IQ,%d,mode=TORQUE\r\n", (int)v);
        comm_tx(s_tx, (uint16_t)strlen(s_tx));
        return;
    }

    /* ---- !OMEGA,<deg/s>：改角度推进速度 ---- */
    if (strncmp(cmd, "OMEGA,", 6) == 0)
    {
        float v = (float)atof(&cmd[6]);

        bldc_foc_set_omega(v);

        (void)snprintf(s_tx, sizeof(s_tx), "#OK,OMEGA,%d\r\n", (int)v);
        comm_tx(s_tx, (uint16_t)strlen(s_tx));
        return;
    }

    /* ---- !ARESET,<0|1>：故障自动恢复开关 ---- */
    if (strncmp(cmd, "ARESET,", 7) == 0)
    {
        long en = atol(&cmd[7]);

        bldc_areset_enable(en != 0);

        (void)snprintf(s_tx, sizeof(s_tx), "#OK,ARESET,on=%ld\r\n", en);
        comm_tx(s_tx, (uint16_t)strlen(s_tx));
        return;
    }

    /* ---- !ARQ：查自动恢复状态 ---- */
    if (strcmp(cmd, "ARQ") == 0)
    {
        (void)snprintf(s_tx, sizeof(s_tx), "#OK,ARQ,on=%u,tries=%u\r\n",
                       bldc_areset_enabled() ? 1U : 0U,
                       (unsigned)bldc_areset_tries());
        comm_tx(s_tx, (uint16_t)strlen(s_tx));
        return;
    }

    /* ---- !AUTOCAL[,rpm]：一键自动标定霍尔扇区宽度 ----
     * 会自己启动电机，跑完自动停机。建议 800~1500rpm。 */
    if ((strncmp(cmd, "AUTOCAL", 7) == 0) && ((cmd[7] == '\0') || (cmd[7] == ',')))
    {
        float rpm = 800.0f;

        if (cmd[7] == ',')
        {
            rpm = (float)atof(&cmd[8]);
        }

        if (bldc_autocal_start(rpm))
        {
            (void)snprintf(s_tx, sizeof(s_tx), "#OK,AUTOCAL,rpm=%d\r\n", (int)rpm);
            comm_tx(s_tx, (uint16_t)strlen(s_tx));
        }
        else
        {
            comm_print("#ERR,AUTOCAL_BUSY\r\n");
        }
        return;
    }

    /* ---- !ACST：查自动标定进度 ---- */
    if (strcmp(cmd, "ACST") == 0)
    {
        (void)snprintf(s_tx, sizeof(s_tx), "#OK,ACST,state=%s,n=%u\r\n",
                       bldc_autocal_state_str(),
                       (unsigned)bldc_autocal_progress());
        comm_tx(s_tx, (uint16_t)strlen(s_tx));
        return;
    }

    /* ---- !ACAB：中止自动标定 ---- */
    if (strcmp(cmd, "ACAB") == 0)
    {
        bldc_autocal_abort();
        comm_print("#OK,ACAB,aborted\r\n");
        return;
    }

    /* ---- !SAVE：把当前标定与参数存进 Flash ----
     * ⚠️ 必须停机：擦 Flash 时控制器忙，25kHz 电流环取指会停顿 */
    if (strcmp(cmd, "SAVE") == 0)
    {
        if (bldc_state() != BLDC_STATE_IDLE)
        {
            comm_print("#ERR,SAVE_NEED_IDLE\r\n");
            return;
        }

        if (bldc_param_save())
        {
            comm_print("#OK,SAVE,done\r\n");
        }
        else
        {
            comm_print("#ERR,SAVE_FAILED\r\n");
        }
        return;
    }

    /* ---- !PARAM：查 Flash 参数状态 ---- */
    if (strcmp(cmd, "PARAM") == 0)
    {
        (void)snprintf(s_tx, sizeof(s_tx), "#OK,PARAM,stored=%u\r\n",
                       bldc_param_stored() ? 1U : 0U);
        comm_tx(s_tx, (uint16_t)strlen(s_tx));
        return;
    }

    /* ---- !DEF：恢复出厂标定（只改内存，要持久化再 !SAVE）---- */
    if (strcmp(cmd, "DEF") == 0)
    {
        if (bldc_state() != BLDC_STATE_IDLE)
        {
            comm_print("#ERR,DEF_NEED_IDLE\r\n");
            return;
        }

        bldc_param_reset_default();
        comm_print("#OK,DEF,reset to factory\r\n");
        return;
    }

    /* ---- !FDIAG：故障诊断（哪条保护动作、当时的电流和转速）----
     * code: 1=DRV硬件 2=过流50A 3=堵转 4=过温 5=欠压 6=开环超时 7=快速过流60A */
    if (strcmp(cmd, "FDIAG") == 0)
    {
        (void)snprintf(s_tx, sizeof(s_tx),
                       "#OK,FDIAG,code=%ld,ipeak=%ld,rpm=%ld\r\n",
                       (long)bldc_fault_code(),
                       (long)bldc_fault_ipeak(),
                       (long)bldc_fault_rpm());
        comm_tx(s_tx, (uint16_t)strlen(s_tx));
        return;
    }

    /* ---- !DIR,<0|1>：设置转向（0=正转，1=反转）---- */
    if (strncmp(cmd, "DIR,", 4) == 0)
    {
        long d = atol(&cmd[4]);

        if (bldc_set_dir((int8_t)d))
        {
            (void)snprintf(s_tx, sizeof(s_tx), "#OK,DIR,%d\r\n", (bldc_get_dir() < 0) ? 1 : 0);
            comm_tx(s_tx, (uint16_t)strlen(s_tx));
        }
        else
        {
            comm_print("#ERR,DIR_NEED_IDLE\r\n");
        }
        return;
    }

    /* ---- !DIRQ：查当前转向 ---- */
    if (strcmp(cmd, "DIRQ") == 0)
    {
        (void)snprintf(s_tx, sizeof(s_tx), "#OK,DIRQ,dir=%d\r\n", (bldc_get_dir() < 0) ? 1 : 0);
        comm_tx(s_tx, (uint16_t)strlen(s_tx));
        return;
    }

    /* ---- !FI：电流环内部状态（瞬时值）---- */
    if (strcmp(cmd, "FI") == 0)
    {
        (void)snprintf(s_tx, sizeof(s_tx), "#OK,FI,iq=%d,id=%d,ref=%d,vq=%d,vd=%d\r\n",
                       (int)bldc_foc_iq(), (int)bldc_foc_id(),
                       (int)bldc_foc_iq_ref(),
                       (int)(bldc_foc_vq() * 10000.0f),
                       (int)(bldc_foc_vd() * 10000.0f));
        comm_tx(s_tx, (uint16_t)strlen(s_tx));
        return;
    }

    /* ---- !FM：电流环滤波器后的平均值（判断控制是否真稳）----
     *
     * 瞬时值 id/iq 会因为角度阶跃而剧烈跳变，那只是测量瞬态。
     * 这个命令给的是 2.56ms 时间常数滤波后的值，反映真实的
     * 平均转矩电流（iq）和励磁电流（id，应接近 0）。 */
    if (strcmp(cmd, "FM") == 0)
    {
        (void)snprintf(s_tx, sizeof(s_tx), "#OK,FM,iq=%d,id=%d,ref=%d\r\n",
                       (int)bldc_foc_iq_filt(), (int)bldc_foc_id_filt(),
                       (int)bldc_foc_iq_ref());
        comm_tx(s_tx, (uint16_t)strlen(s_tx));
        return;
    }

    /* ---- !FTH：电流环角度（单独一条，避免连续 comm_tx 丢失）---- */
    if (strcmp(cmd, "FTH") == 0)
    {
        (void)snprintf(s_tx, sizeof(s_tx), "#OK,FTH,th=%d\r\n",
                       (int)(bldc_foc_theta() * 10.0f));
        comm_tx(s_tx, (uint16_t)strlen(s_tx));
        return;
    }

    /* ---- !ALIGN,<deg>,<mA>：Id 对齐（标定霍尔用）----
     *
     * 给 d 轴一个电流，转子被吸到 deg 方向，稳定后读 !HALL 就是
     * 该电角度对应的霍尔状态。这是标定"霍尔 ↔ 电角度"的正确方法。
     *
     * 例：!ALIGN,0,3000   → 转子对齐到 0°，励磁电流 3A */
    if (strncmp(cmd, "ALIGN,", 6) == 0)
    {
        float deg = 0.0f;
        float cur = 3000.0f;
        char *c2 = strchr(&cmd[6], ',');

        deg = (float)atof(&cmd[6]);

        if (c2 != 0)
        {
            cur = (float)atof(c2 + 1);
        }

        if (bldc_align_id(deg, cur))
        {
            (void)snprintf(s_tx, sizeof(s_tx), "#OK,ALIGN,deg=%d,mA=%d\r\n",
                           (int)deg, (int)cur);
        }
        else
        {
            (void)snprintf(s_tx, sizeof(s_tx), "#ERR,ALIGN_FAILED\r\n");
        }

        comm_tx(s_tx, (uint16_t)strlen(s_tx));
        return;
    }

    /* ---- !HALLON / !HALLOFF：霍尔闭环开关（FOC 的位置反馈）---- */
    if (strcmp(cmd, "HALLON") == 0)
    {
        bldc_foc_set_hall_mode(true);
        comm_print("#OK,HALLON\r\n");
        return;
    }

    if (strcmp(cmd, "HALLOFF") == 0)
    {
        bldc_foc_set_hall_mode(false);
        comm_print("#OK,HALLOFF\r\n");
        return;
    }

    /* ---- !INTERP,<0|1>：扇区内插值开关 ---- */
    if (strncmp(cmd, "INTERP,", 7) == 0)
    {
        long on = atol(&cmd[7]);

        bldc_foc_set_interp((on != 0) ? true : false);

        (void)snprintf(s_tx, sizeof(s_tx), "#OK,INTERP,%d\r\n", (on != 0) ? 1 : 0);
        comm_tx(s_tx, (uint16_t)strlen(s_tx));
        return;
    }

    /* ---- !START[,rpm]：一键启动到目标转速（推荐）----
     *
     * ⚠️ 参数语义已从"转矩电流 mA"改成"目标机械转速 rpm"。
     *
     * 原因：电流环给的是转矩，转速取决于负载。空载给 5000mA 会跑到 3456rpm，
     * 一旦加负载立刻掉下来 —— 给定电流不等于给定转速。
     * 现在内部套了转速外环，直接给 rpm 就行。
     *
     * 需要纯转矩模式（调试用）时，启动后用 !IQ,<mA> 切换。
     *
     * 默认 3000 rpm。范围 150~7000（320KV × 24V 空载约 7680）。 */
    if (strncmp(cmd, "START", 5) == 0)
    {
        float rpm = 3000.0f;

        /* ---- 启动前确保电流零点有效 ----
         *
         * ⚠️ 不校准零点的话电流读数是假的，转速环基于假反馈工作 ——
         * 表现就是"给定了转速却转不起来"。
         *
         * 实测踩到：上位机点【启动】时如果没先点【零点校准】，
         * 电机完全起不来；而脚本里每次先发 !CALZERO 就没问题。
         *
         * 上电后 s_zero_valid 是 false，第一次 !START 时自动补一次
         * （约 200ms，用户感知不到），之后 valid 为 true 就直接跳过。
         *
         * 为什么要整套准备工作（见 !CALZERO 的说明）：DRV 必须使能
         * 让 CSA 供电、MOE 必须开让 CSA 有确定输入、三相占空比必须为 0
         * 让采样电阻上真的是 0A —— 三者缺一个标出来的零点就是错的。 */
        if (!meas_zero_valid() && (bldc_state() == BLDC_STATE_IDLE))
        {
            hal_drv8323_enable(true);
            HAL_Delay(20U);
            hal_mpwm_output_enable(true);
            (void)hal_mpwm_set_duty_abc(0U, 0U, 0U);
            HAL_Delay(50U);

            (void)meas_zero_calibrate();
        }

        if ((cmd[5] == ',') && (cmd[6] != '\0'))
        {
            float v = (float)atof(&cmd[6]);

            if ((v >= 150.0f) && (v <= 7000.0f))
            {
                rpm = v;
            }
            else
            {
                comm_print("#ERR,START_RPM_RANGE,150..7000\r\n");
                return;
            }
        }

        if (bldc_start_speed(rpm))
        {
            (void)snprintf(s_tx, sizeof(s_tx), "#OK,START_SPEED,rpm=%d\r\n", (int)rpm);
        }
        else
        {
            (void)snprintf(s_tx, sizeof(s_tx), "#ERR,START_SPEED_FAILED\r\n");
        }

        comm_tx(s_tx, (uint16_t)strlen(s_tx));
        return;
    }

    /* ---- !WAVE：开始记录三相电流波形（示波器模式）----
     *
     * 按 25kHz 记录 256 点 = 10.24ms。用 !WB 分块读走。
     *
     * 为什么不在串口里实时传：3600rpm 时电频率 420Hz，
     * 要看清正弦波得 4kHz+ 采样率，115200 波特率根本不够。
     * 缓存后每点 3 个值、每次传 24 点，11 次拿完。 */
    if (strcmp(cmd, "WAVE") == 0)
    {
        if (!bldc_wave_start())
        {
            comm_print("#ERR,WAVE_BUSY\r\n");
            return;
        }

        comm_print("#OK,WAVE,rec\r\n");
        return;
    }

    /* ---- !HDT：开始记录霍尔边沿间隔（诊断转矩脉动）---- */
    if (strcmp(cmd, "HDT") == 0)
    {
        if (!bldc_hall_dt_start())
        {
            comm_print("#ERR,HDT_BUSY\r\n");
            return;
        }

        comm_print("#OK,HDT,rec\r\n");
        return;
    }

    /* ---- !HDTL：查点数 ---- */
    if (strcmp(cmd, "HDTL") == 0)
    {
        (void)snprintf(s_tx, sizeof(s_tx), "#OK,HDTL,n=%u,busy=%u\r\n",
                       (unsigned)bldc_hall_dt_len(),
                       bldc_hall_dt_busy() ? 1U : 0U);
        comm_tx(s_tx, (uint16_t)strlen(s_tx));
        return;
    }

    /* ---- !HDTG：读全部间隔（一次传完，36 个值）---- */
    if (strcmp(cmd, "HDTG") == 0)
    {
        uint8_t n = bldc_hall_dt_len();
        uint8_t i;
        int     pos;

        pos = snprintf(s_tx, sizeof(s_tx), "#OK,HDTG");

        /* 输出格式 ",step:dt" 配对，方便上位机按扇区归类 */
        for (i = 0U; i < n; i++)
        {
            pos += snprintf(&s_tx[pos], sizeof(s_tx) - (size_t)pos,
                            ",%u:%u",
                            (unsigned)bldc_hall_dt_step_get(i),
                            (unsigned)bldc_hall_dt_get(i));
            if (pos >= (int)sizeof(s_tx) - 14)
            {
                break;
            }
        }

        (void)snprintf(&s_tx[pos], sizeof(s_tx) - (size_t)pos, "\r\n");
        comm_tx(s_tx, (uint16_t)strlen(s_tx));
        return;
    }

    /* ---- !TCS,<idx>,<ma>：设置补偿表某一点（mA，带符号）---- */
    if (strncmp(cmd, "TCS,", 4) == 0)
    {
        char *p2 = strchr(&cmd[4], ',');
        long  ix = atol(&cmd[4]);
        float mv = (p2 != 0) ? (float)atof(p2 + 1) : 0.0f;

        if ((ix < 0) || (ix >= (long)TQ_COMP_LEN))
        {
            comm_print("#ERR,TCS_RANGE\r\n");
            return;
        }

        bldc_tq_comp_set((uint8_t)ix, mv);

        (void)snprintf(s_tx, sizeof(s_tx), "#OK,TCS,i=%ld,mA=%ld\r\n", ix, (long)mv);
        comm_tx(s_tx, (uint16_t)strlen(s_tx));
        return;
    }

    /* ---- !TCG,<gain>：设置补偿增益（×10，即 10 = 1.0）---- */
    if (strncmp(cmd, "TCG,", 4) == 0)
    {
        float g = (float)atof(&cmd[4]) * 0.1f;

        bldc_tq_comp_gain(g);

        (void)snprintf(s_tx, sizeof(s_tx), "#OK,TCG,gain=%ld\r\n", (long)(g * 10.0f));
        comm_tx(s_tx, (uint16_t)strlen(s_tx));
        return;
    }

    /* ---- !TCE,<0|1>：使能/关闭前馈补偿 ---- */
    if (strncmp(cmd, "TCE,", 4) == 0)
    {
        long en = atol(&cmd[4]);

        bldc_tq_comp_enable(en != 0);

        (void)snprintf(s_tx, sizeof(s_tx), "#OK,TCE,on=%ld\r\n", en);
        comm_tx(s_tx, (uint16_t)strlen(s_tx));
        return;
    }

    /* ---- !TCC：清零补偿表 ---- */
    if (strcmp(cmd, "TCC") == 0)
    {
        bldc_tq_comp_clear();
        bldc_tq_comp_enable(false);
        comm_print("#OK,TCC,cleared\r\n");
        return;
    }

    /* ---- !TCQ：查补偿状态 ---- */
    if (strcmp(cmd, "TCQ") == 0)
    {
        (void)snprintf(s_tx, sizeof(s_tx), "#OK,TCQ,on=%u,gain=%ld\r\n",
                       bldc_tq_comp_is_on() ? 1U : 0U,
                       (long)(bldc_tq_comp_gain_get() * 10.0f));
        comm_tx(s_tx, (uint16_t)strlen(s_tx));
        return;
    }

    /* ---- !TQP：开始按电角度分桶统计 iq（转矩脉动标定）---- */
    if (strcmp(cmd, "TQP") == 0)
    {
        bldc_tq_stat_start();
        comm_print("#OK,TQP,rec\r\n");
        return;
    }

    /* ---- !TQS：停止 ---- */
    if (strcmp(cmd, "TQS") == 0)
    {
        bldc_tq_stat_stop();
        (void)snprintf(s_tx, sizeof(s_tx), "#OK,TQS,n=%lu\r\n",
                       (unsigned long)bldc_tq_stat_total());
        comm_tx(s_tx, (uint16_t)strlen(s_tx));
        return;
    }

    /* ---- !TQL：查总样本数 ---- */
    if (strcmp(cmd, "TQL") == 0)
    {
        (void)snprintf(s_tx, sizeof(s_tx), "#OK,TQL,n=%lu,busy=%u\r\n",
                       (unsigned long)bldc_tq_stat_total(),
                       bldc_tq_stat_busy() ? 1U : 0U);
        comm_tx(s_tx, (uint16_t)strlen(s_tx));
        return;
    }

    /* ---- !TQG,<block>：读一块（20 个桶），格式 idx:avg:cnt ---- */
    if (strncmp(cmd, "TQG,", 4) == 0)
    {
        uint8_t blk = (uint8_t)atol(&cmd[4]);
        uint8_t lo  = (uint8_t)(blk * TQ_READ_PER);
        uint8_t hi  = (uint8_t)(lo + TQ_READ_PER);
        uint8_t i;
        int     pos;

        if (hi > TQ_BUCKETS) { hi = TQ_BUCKETS; }
        if (lo >= hi)        { comm_print("#ERR,TQG_RANGE\r\n"); return; }

        pos = snprintf(s_tx, sizeof(s_tx), "#OK,TQG,%u", (unsigned)blk);

        for (i = lo; i < hi; i++)
        {
            int32_t  avg;
            uint16_t cnt;

            int32_t avgId;

            (void)bldc_tq_stat_get(i, &avg, &cnt);
            (void)bldc_tq_stat_get_id(i, &avgId, &cnt);

            pos += snprintf(&s_tx[pos], sizeof(s_tx) - (size_t)pos,
                            ",%u:%ld:%ld:%u", (unsigned)i, (long)avg, (long)avgId, (unsigned)cnt);

            if (pos >= (int)sizeof(s_tx) - 32)
            {
                break;
            }
        }

        (void)snprintf(&s_tx[pos], sizeof(s_tx) - (size_t)pos, "\r\n");
        comm_tx(s_tx, (uint16_t)strlen(s_tx));
        return;
    }

    /* ---- !AOF,<step>,<deg10>：设置某扇区的角度微调（闭环自校正用）---- */
    if (strncmp(cmd, "AOF,", 4) == 0)
    {
        char *p2 = strchr(&cmd[4], ',');
        long  st = atol(&cmd[4]);
        long  dg = (p2 != 0) ? atol(p2 + 1) : 0;

        if (bldc_angle_off_set((uint8_t)st, (int16_t)dg))
        {
            (void)snprintf(s_tx, sizeof(s_tx), "#OK,AOF,s=%ld,deg10=%ld\r\n", st, dg);
        }
        else
        {
            (void)snprintf(s_tx, sizeof(s_tx), "#ERR,AOF_RANGE\r\n");
        }

        comm_tx(s_tx, (uint16_t)strlen(s_tx));
        return;
    }

    /* ---- !AOG：读全部 6 个扇区的角度微调（单位 0.1 度）---- */
    if (strcmp(cmd, "AOG") == 0)
    {
        (void)snprintf(s_tx, sizeof(s_tx), "#OK,AOG,%d,%d,%d,%d,%d,%d\r\n",
                       (int)bldc_angle_off_get(1), (int)bldc_angle_off_get(2),
                       (int)bldc_angle_off_get(3), (int)bldc_angle_off_get(4),
                       (int)bldc_angle_off_get(5), (int)bldc_angle_off_get(6));
        comm_tx(s_tx, (uint16_t)strlen(s_tx));
        return;
    }

    /* ---- !AOC：清零所有角度微调 ---- */
    if (strcmp(cmd, "AOC") == 0)
    {
        bldc_angle_off_clear();
        comm_print("#OK,AOC,cleared\r\n");
        return;
    }

    /* ---- !TBQ：按扇区统计平均转矩电流（诊断 1 倍频脉动）---- */
    if (strcmp(cmd, "TBQ") == 0)
    {
        if (!bldc_tbq_start())
        {
            comm_print("#ERR,TBQ_BUSY\r\n");
            return;
        }
        comm_print("#OK,TBQ,rec\r\n");
        return;
    }

    /* ---- !TBQR：读结果（6 个扇区的平均 iq）---- */
    if (strcmp(cmd, "TBQR") == 0)
    {
        int32_t  avg[7];
        int32_t  avgId[7];
        uint16_t cnt[7];
        uint8_t  i;

        bldc_tbq_avg(avg, cnt);
        bldc_tbq_avg_id(avgId, cnt);

        /* 格式: #OK,TBQR,n=<总样本>,<iq>,<id>,<cnt> × 6 */
        (void)snprintf(s_tx, sizeof(s_tx), "#OK,TBQR,n=%u", (unsigned)bldc_tbq_len());
        comm_tx(s_tx, (uint16_t)strlen(s_tx));

        for (i = 1U; i <= 6U; i++)
        {
            (void)snprintf(s_tx, sizeof(s_tx), ",%ld,%ld,%u",
                           (long)avg[i], (long)avgId[i], (unsigned)cnt[i]);
            comm_tx(s_tx, (uint16_t)strlen(s_tx));
        }
        comm_print("\r\n");
        return;
    }

    /* ---- !WB,<block>：读一块波形数据 ----
     *
     * 每块 24 点（24 × 3 个值，每个最多 7 字符，共约 500 字节）。
     * 格式：#WB,<block>,ia,ib,ic,ia,ib,ic,...
     *
     * 用 mk=1 表示这一块是最后一块（方便上位机判断结束）。 */
    if (strncmp(cmd, "WB,", 3) == 0)
    {
        long blk = atol(&cmd[3]);
        uint16_t total = bldc_wave_len();
        uint16_t start = (uint16_t)((blk < 0) ? 0 : blk) * 24U;
        uint16_t i;
        uint16_t n = 0U;
        int      pos;

        if (blk < 0)
        {
            comm_print("#ERR,WB_RANGE\r\n");
            return;
        }

        pos = snprintf(s_tx, sizeof(s_tx), "#WB,%ld", blk);

        for (i = start; (i < total) && (n < 24U); i++, n++)
        {
            int16_t a = 0;
            int16_t b = 0;
            int16_t c = 0;

            if (!bldc_wave_get(i, &a, &b, &c))
            {
                break;
            }

            pos += snprintf(&s_tx[pos], sizeof(s_tx) - (size_t)pos,
                            ",%d,%d,%d", (int)a, (int)b, (int)c);

            if (pos >= (int)sizeof(s_tx) - 32)
            {
                break;      /* 缓冲快满，下一块再继续 */
            }
        }

        (void)snprintf(&s_tx[pos], sizeof(s_tx) - (size_t)pos, "\r\n");
        comm_tx(s_tx, (uint16_t)strlen(s_tx));
        return;
    }

    /* ---- !WLEN：波形总点数（先查再决定传几块）---- */
    if (strcmp(cmd, "WLEN") == 0)
    {
        (void)snprintf(s_tx, sizeof(s_tx), "#OK,WLEN,len=%u,busy=%u\r\n",
                       (unsigned)bldc_wave_len(),
                       bldc_wave_busy() ? 1U : 0U);
        comm_tx(s_tx, (uint16_t)strlen(s_tx));
        return;
    }

    /* ---- !SPEED,<rpm>：运行中改目标转速 ---- */
    if (strncmp(cmd, "SPEED,", 6) == 0)
    {
        float v = (float)atof(&cmd[6]);

        if ((v >= 150.0f) && (v <= 7000.0f))
        {
            bldc_set_speed(v);
            (void)snprintf(s_tx, sizeof(s_tx), "#OK,SPEED,rpm=%d\r\n", (int)v);
        }
        else
        {
            (void)snprintf(s_tx, sizeof(s_tx), "#ERR,SPEED_RANGE,150..7000\r\n");
        }

        comm_tx(s_tx, (uint16_t)strlen(s_tx));
        return;
    }

    /* ---- !SPD：转速环状态 ---- */
    if (strcmp(cmd, "SPD") == 0)
    {
        (void)snprintf(s_tx, sizeof(s_tx), "#OK,SPD,mode=%d,tgt=%d,now=%d\r\n",
                       bldc_speed_mode() ? 1 : 0,
                       (int)bldc_speed_rpm_tgt(),
                       (int)bldc_speed_rpm_now());
        comm_tx(s_tx, (uint16_t)strlen(s_tx));
        return;
    }

    /* ---- !OMG：实测角速度（插值的关键量）----
     *
     * 换算：erpm = ω / 6。用 !BLDC 的 er= 值对照，应该满足 ω ≈ er × 6。
     * 这个值不对，插值就一定错。 */
    if (strcmp(cmd, "OMG") == 0)
    {
        (void)snprintf(s_tx, sizeof(s_tx), "#OK,OMG,w=%d,valid=%d\r\n",
                       (int)bldc_foc_omega_meas(),
                       bldc_foc_omega_valid() ? 1 : 0);
        comm_tx(s_tx, (uint16_t)strlen(s_tx));
        return;
    }

    /* ---- !THD：插值内部状态（定位插值问题）----
     *
     * 输出：step, theta, start, width, elapsed_ms, omega
     * 检查要点：
     *   · theta 是否落在 [start, start+width] 区间内
     *   · elapsed_ms 是否 < 该扇区应有的持续时间（width/omega×1000）
     *   · start+width 是否等于下一个扇区的 start（表是否自洽） */
    if (strcmp(cmd, "THD") == 0)
    {
        (void)snprintf(s_tx, sizeof(s_tx),
                       "#OK,THD,hs=%u,th=%d,st=%d,w=%d,el=%d,wm=%d\r\n",
                       (unsigned)bldc_foc_hall_step_now(),
                       (int)(bldc_foc_theta() * 10.0f),
                       (int)(bldc_foc_sector_start() * 10.0f),
                       (int)(bldc_foc_sector_width() * 10.0f),
                       (int)(bldc_foc_sector_elapsed_ms() * 10.0f),
                       (int)bldc_foc_omega_meas());
        comm_tx(s_tx, (uint16_t)strlen(s_tx));
        return;
    }

    /* ---- !DUTY3：三相实际占空比（直接读 TIM1 CCR）----
     *
     * 验证 vd/vq 是否真的落到硬件上。理论关系：
     *   duty ≈ (0.5 + v) × 10000
     * 三相的平均值应该接近 5000（零矢量中心），
     * 最大偏移量反映调制深度。 */
    if (strcmp(cmd, "DUTY3") == 0)
    {
        (void)snprintf(s_tx, sizeof(s_tx), "#OK,DUTY3,%u,%u,%u\r\n",
                       (unsigned)bldc_foc_duty_a(),
                       (unsigned)bldc_foc_duty_b(),
                       (unsigned)bldc_foc_duty_c());
        comm_tx(s_tx, (uint16_t)strlen(s_tx));
        return;
    }

    /* ---- !DIS：停止电机 ---- */
    if (strcmp(cmd, "DIS") == 0)
    {
        bldc_debug_scan(false, 0U);     /* 顺带关掉调试扫描 */
        bldc_stop();
        comm_print("#OK,STOP\r\n");
        return;
    }

    /* ---- !STEP,n[,duty]：强制输出第 n 步（1~6）----
     * 验证换相表和相序用，不依赖霍尔。 */
    if (strncmp(cmd, "STEP,", 5) == 0)
    {
        long n    = atol(&cmd[5]);
        long d    = 500;
        char *comma = strchr(&cmd[5], ',');

        if (comma != 0)
        {
            d = atol(comma + 1);
        }

        /* 占空比上限 300（3%）—— 六步换相是电压开环，见 bldc_debug_step 的说明 */
        if ((n >= 1) && (n <= 6) && (d >= 0) && (d <= 300))
        {
            if (bldc_debug_step((uint8_t)n, (uint16_t)d))
            {
                (void)snprintf(s_tx, sizeof(s_tx), "#OK,STEP,%ld,duty=%ld\r\n", n, d);
            }
            else
            {
                (void)snprintf(s_tx, sizeof(s_tx), "#ERR,STEP_FAILED\r\n");
            }
        }
        else
        {
            (void)snprintf(s_tx, sizeof(s_tx), "#ERR,STEP_RANGE\r\n");
        }

        comm_tx(s_tx, (uint16_t)strlen(s_tx));
        return;
    }

    /* ---- !SCAN[,duty[,ms]]：慢速扫描 ----
     * 判断换相表对不对的关键测试：
     *   电机一格一格平滑转 → 表和相序对
     *   原地抖动/不动 → 表或相映射错
     *
     * 格式：!SCAN          默认 duty=500, 500ms/步
     *       !SCAN,300      改占空比
     *       !SCAN,300,20   改占空比 + 20ms/步（快速，接近开环） */
    if (strncmp(cmd, "SCAN", 4) == 0)
    {
        uint16_t duty     = bldc_duty();
        uint16_t interval = 500U;

        if ((cmd[4] == ',') && (cmd[5] != '\0'))
        {
            long d = atol(&cmd[5]);
            char *c2 = strchr(&cmd[5], ',');

            /* 占空比上限 300（3%）：六步扫描也是电压开环，
             * 见 bldc_debug_step 的说明。bldc_set_duty 内部还会再兜一次。 */
            if ((d > 0) && (d <= 300))
            {
                duty = (uint16_t)d;
                bldc_set_duty(duty);
            }

            if (c2 != 0)
            {
                long iv = atol(c2 + 1);

                if ((iv >= 2) && (iv <= 5000))
                {
                    interval = (uint16_t)iv;
                }
            }
        }

        bldc_debug_scan(true, interval);

        (void)snprintf(s_tx, sizeof(s_tx), "#OK,SCAN,duty=%u,interval=%ums\r\n",
                       (unsigned)duty, (unsigned)interval);
        comm_tx(s_tx, (uint16_t)strlen(s_tx));
        return;
    }

    /* ---- !SCANOFF ---- */
    if (strcmp(cmd, "SCANOFF") == 0)
    {
        bldc_debug_scan(false, 0U);
        comm_print("#OK,SCANOFF\r\n");
        return;
    }

    /* ---- 未知命令 ---- */
    (void)snprintf(s_tx, sizeof(s_tx), "#ERR,UNKNOWN,%s\r\n", cmd);
    comm_tx(s_tx, (uint16_t)strlen(s_tx));
}

/* -------------------------------------------------------------------------- */
/* 对外接口                                                                    */
/* -------------------------------------------------------------------------- */

bool comm_init(void)
{
    s_line_len      = 0U;
    s_line_overflow = false;

    /* 初始化 UART4（PB9=TX / PB8=RX），必须在使用 comm_print 之前 */
    comm_uart4_init();

    comm_print("\r\n#BOOT,BLDC-DRV ready\r\n");

    return true;
}

void comm_poll(void)
{
    uint32_t n;

    /* ---- 先处理溢出错误（ORE）----
     *
     * ⚠️ 这是必须的，而且踩过坑：
     *
     *   遥测发送是阻塞的（115200 下一帧约 5ms），这期间 PC 发来的
     *   命令字节没人读，UART 的接收寄存器/FIFO 溢出 → ORE 置位。
     *
     *   **ORE 一旦置位且不清除，接收就永久停止工作** ——
     *   表现为"之前命令好用，某个时刻之后所有命令都无响应了"。
     *   本次调试实际踩到：ISR 读到 0x006000D8（ORE=1），
     *   程序还活得好好的（ms 在涨），但 !PING / !BLDC 全都不回。
     *
     *   H7 的 ICR 是写 1 清除，ORECF 是 bit3。 */
    if ((UART4->ISR & USART_ISR_ORE) != 0U)
    {
        UART4->ICR = USART_ICR_ORECF;

        /* 顺带清掉 FE/NE/PE，避免残留错误标志影响后续接收 */
        UART4->ICR = USART_ICR_ORECF | USART_ICR_FECF | USART_ICR_NECF | USART_ICR_PECF;
    }

    /* 直接读 RXNE 标志和 RDR，不经过 HAL 的接收状态机
     * （原因见上面 comm_tx 的说明）。
     *
     * 每次调用最多处理 64 个字节 —— 比之前的 16 大，减少溢出概率：
     * 一条命令最长 32 字节，64 足够一次吃完。 */
    for (n = 0U; n < 64U; n++)
    {
        uint8_t ch;

        if ((UART4->ISR & U_ISR_RXNE) == 0U)
        {
            break;      /* 没有新字节 */
        }

        ch = (uint8_t)(UART4_RDR & 0xFFU);

        if ((ch == '\r') || (ch == '\n'))
        {
            /* 行结束：长度非 0 且没溢出才处理 */
            if ((s_line_len > 0U) && !s_line_overflow)
            {
                s_line[s_line_len] = '\0';
                comm_handle_line(s_line);
            }

            s_line_len      = 0U;
            s_line_overflow = false;
            continue;
        }

        if (s_line_len < (COMM_LINE_MAX - 1U))
        {
            s_line[s_line_len] = (char)ch;
            s_line_len++;
        }
        else
        {
            /* 一行太长，丢弃整行（防止缓冲区溢出后打印半截命令） */
            s_line_overflow = true;
        }
    }
}

void comm_set_quiet(bool quiet)
{
    s_quiet = quiet;
}

bool comm_is_quiet(void)
{
    return s_quiet;
}

void comm_send_telemetry(void)
{
    const meas_t *m = meas_last();

    /* 静默模式下不发遥测（调试命令时用，避免命令响应被挤掉） */
    if (s_quiet)
    {
        return;
    }

    (void)snprintf(s_tx, sizeof(s_tx),
                   "$T,%lu,%ld,%ld,%ld,%ld,%ld,%u,%u,%u,%u,%u,%u\r\n",
                   (unsigned long)bsp_time_ms(),
                   (long)m->ia_ma, (long)m->ib_ma, (long)m->ic_ma,
                   (long)m->vbus_mv, (long)m->temp_dc,
                   (unsigned)hal_hall_raw(),
                   (unsigned)hal_hall_step(),
                   (unsigned)m->raw[0], (unsigned)m->raw[1], (unsigned)m->raw[2],
                   (unsigned)m->raw[3]);

    comm_tx(s_tx, (uint16_t)strlen(s_tx));
}
