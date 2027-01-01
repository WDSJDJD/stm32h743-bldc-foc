/**
  ******************************************************************************
  * @file    main.c
  * @brief   STM32H743 无刷电驱板 —— 主程序
  *
  * 分层结构：
  *   USER/bsp_board    —— 板级：微秒计时、1ms 节拍
  *   USER/hal_adc      —— ADC + DMA 采样
  *   USER/hal_hall     —— 霍尔读取
  *   USER/meas         —— ADC 原始值 → 物理量
  *   USER/comm         —— 串口遥测与命令
  *
  * 控制节奏：
  *   1ms 节拍（TIM6 中断）→ 采样
  *   100ms 任务（主循环）→ 遥测上报
  *   主循环本身只跑通讯轮询，不做耗时操作
  ******************************************************************************
  */
#include "main.h"
#include "adc.h"
#include "dma.h"
#include "tim.h"
#include "usart.h"
#include "gpio.h"

#include "bsp_board.h"
#include "hal_adc.h"
#include "hal_hall.h"
#include "alg_meas.h"
#include "app_comm.h"
#include "app_bldc.h"

/* -------------------------------------------------------------------------- */
/* 私有变量                                                                    */
/* -------------------------------------------------------------------------- */

static volatile bool s_tick_1ms;        /* 1ms 节拍标志，主循环消费 */

/* -------------------------------------------------------------------------- */
/* 私有函数                                                                    */
/* -------------------------------------------------------------------------- */

static void SystemClock_Config(void);
static void MPU_Config(void);
static void control_tick_1ms(void);

/* -------------------------------------------------------------------------- */
/* 入口                                                                        */
/* -------------------------------------------------------------------------- */

int main(void)
{
    /* ---- 1. 芯片底层 ---- */
    MPU_Config();               /* CubeMX 默认的 MPU 配置，别删 */
    HAL_Init();
    SystemClock_Config();       /* 480MHz / VOS0 */

    /* ---- 2. 外设（CubeMX 生成，顺序不要改）---- */
    MX_GPIO_Init();
    MX_DMA_Init();              /* 必须在 ADC 之前 */
    MX_ADC1_Init();
    MX_TIM1_Init();
    MX_TIM6_Init();
    MX_USART6_UART_Init();

    /* ---- 3. 板级与各层初始化 ---- */
    bsp_board_init();           /* DWT 微秒计时 */
    comm_init();                /* 串口就绪，先打印版本 */
    hal_hall_init();
    hal_adc_init();             /* 启动 ADC + DMA 循环搬运 */

    /* ---- 3.5 启动 TIM1 与电机控制层 ----
     *
     * bldc_init() 内部会调 hal_mpwm_init()，后者启动 TIM1 计数器
     * （ADC 的 TRGO 触发依赖它），但保持 MOE 关闭、三相全关 ——
     * 此时不会驱动电机，只是让定时器跑起来。
     *
     * ⚠️ 这一句不能省：TIM1 不跑就没有 TRGO，ADC 永远不会转换，
     *    表现为"电流电压全是 0"而且不报任何错。 */
    if (!bldc_init())
    {
        comm_print("#ERR,bldc init failed\r\n");
        Error_Handler();
    }

    /* ---- 3b. 加载 Flash 里存的标定参数 ----
     *
     * 必须在 bldc_init() 之后：那时霍尔默认表已经在内存里，
     * 有 Flash 参数就覆盖上去。没有的话保持出厂标定。
     *
     * 这一步只读 Flash，不动硬件，不影响下面的零漂校准。 */
    bldc_param_init();

    if (bldc_param_stored())
    {
        comm_print("#OK,param loaded from flash\r\n");
    }

    /* ---- 4. 电流零点校准 ----
     * 必须在 DRV8323H 使能之前做：此时分流电阻上无电流，
     * 读到的就是纯零点偏置。 */
    if (!meas_init())
    {
        comm_print("#WARN,adc zero calibrate failed\r\n");
    }
    else
    {
        comm_print("#OK,adc zero calibrated\r\n");
    }

    /* ---- 5. 启动 1ms 控制节拍 ---- */
    bsp_set_tick_callback(control_tick_1ms);

    /* ⚠️ 必须在启动定时器之前把 TIM6 的中断在 NVIC 里打开。
     *
     * HAL_TIM_Base_Start_IT() 只负责置定时器自己的 DIER 位
     * （让它产生中断请求），**不会动 NVIC** —— NVIC 的使能原本
     * 是由 HAL_TIM_Base_MspInit() 做的，但那个回调在本工程的初始化
     * 顺序下并没有把 TIM6 使能上（实测 NVIC ISER1 的 bit22 = 0）。
     *
     * 后果非常隐蔽：
     *   TIM6 计数器在跑（CEN=1）、UIF 也一直置位，
     *   但中断进不来 → control_tick_1ms 一次都不执行
     *   → meas_update 不跑（ADC 读计数停在 0）
     *   → bldc_tick_1ms 不跑（状态机不推进）。
     * 表现就是"电流电压全是 0，但串口命令都正常"。
     *
     * 这里显式使能一次，幂等，重复调用无害。 */
    HAL_NVIC_SetPriority(TIM6_DAC_IRQn, 1U, 0U);
    HAL_NVIC_EnableIRQ(TIM6_DAC_IRQn);

    HAL_TIM_Base_Start_IT(&htim6);

    comm_print("#OK,init done\r\n");

    /* ---- 5b. 独立看门狗 ----
     *
     * ⚠️ 必须放在所有阻塞初始化之后：
     *    看门狗一旦启动就开始倒计时，初始化里的 HAL_Delay(20) 之类
     *    如果超过超时时间，会立刻复位（表现为"上电就重启"）。
     *
     * 2 秒超时：正常的阻塞操作最长是遥测帧 5.2ms，余量 400 倍。
     * 超出 2 秒还没喂狗 = 真的卡死了。 */
    bsp_iwdg_init(2000U);

    /* ---- 6. 主循环 ---- */
    {
        uint32_t last_telem_ms = 0U;

        while (1)
        {
            /* 命令接收：非阻塞，每次只处理已到达的字节 */
            comm_poll();

            /* 遥测：100ms 一次。
             * ⚠️ 不要改成更快的频率 —— 115200 下每帧约 5.2ms 阻塞发送，
             *    发太勤会把主循环占满（未来加了实时控制会受影响）。 */
            if ((bsp_time_ms() - last_telem_ms) >= 100U)
            {
                last_telem_ms = bsp_time_ms();
                comm_send_telemetry();
            }

            /* 1ms 节拍标志（目前主循环不做实时计算，
             * 保留这个标志是为了以后加状态机时有个统一入口） */
            if (s_tick_1ms)
            {
                s_tick_1ms = false;
            }

            /* 喂狗。
             *
             * 放在循环末尾：只要主循环还在转，就说明 comm_poll 和
             * 遥测都没卡死。控制中断（25kHz 电流环、1ms 转速环）是
             * 独立跑的，即使它们出问题主循环也照样喂狗 ——
             * 所以要检测"控制卡死"，得在控制侧另外置标志，
             * 这里先保证主循环不死。 */
            bsp_iwdg_feed();
        }
    }
}

/* -------------------------------------------------------------------------- */
/* 1ms 控制节拍（TIM6 中断上下文）                                             */
/* -------------------------------------------------------------------------- */
/* 这里只做"必须准点"的事：采样。
 *
 * 为什么采样放中断而不是主循环：
 *   主循环里有串口轮询和遥测发送，时序不确定。而电流采样必须和 PWM
 *   周期严格对应（ADC 由 TIM1 的 TRGO 触发，本身已经同步），
 *   所以只要保证"每一帧都被读走"即可，放中断里最稳。
 *
 * ⚠️ 中断里的代码必须短。hal_adc_read() 内部有最多 4 次重试，
 *    但每次只是几十条内存读，最坏也就几微秒。 */
static void control_tick_1ms(void)
{
    meas_t m;

    /* 读一帧并换算。失败（DMA 竞态没通过）时保持上一次的值。 */
    (void)meas_update(&m);

    /* 电机状态机：对齐计时、霍尔换相、故障检测 */
    bldc_tick_1ms();

    s_tick_1ms = true;
}

/* -------------------------------------------------------------------------- */
/* HAL 回调                                                                    */
/* -------------------------------------------------------------------------- */

/* TIM6 的 1ms 更新中断（CubeMX 的 ISR 里会调 HAL_TIM_IRQHandler，
 * 后者再回调到这里）。
 *
 * 顺带处理 TIM1 的更新中断：也在同一个弱回调里分发。
 * TIM1 的更新频率 = PWM 频率 = 10kHz，用它做霍尔采样（100µs 分辨率），
 * 这样才能测出真实的霍尔边沿间隔和电转速 —— 判断开环有没有失步
 * 必须靠这个，1ms 轮询的分辨率不够。 */
void HAL_TIM_PeriodElapsedCallback(TIM_HandleTypeDef *htim)
{
    if (htim->Instance == TIM6)
    {
        bsp_on_tim6_tick();
    }
    else if (htim->Instance == TIM1)
    {
        bldc_hall_tick_10k();
    }
}

/* -------------------------------------------------------------------------- */
/* 系统时钟：HSE 25MHz → PLL1 → 480MHz，VOS0                                   */
/* -------------------------------------------------------------------------- */
/* 这个函数由 CubeMX 生成，内容不要手改 —— 改时钟请回 CubeMX 重新生成。
 * 这里保留是因为 main() 要用，逻辑本身没动。 */
static void SystemClock_Config(void)
{
    RCC_OscInitTypeDef RCC_OscInitStruct = {0};
    RCC_ClkInitTypeDef RCC_ClkInitStruct = {0};

    /* 供电配置：LDO 模式 */
    HAL_PWREx_ConfigSupply(PWR_LDO_SUPPLY);

    /* 电压档位 VOS0 —— 480MHz 的前提。
     * ⚠️ 这一句要是没生效，480MHz 下会随机死机，而且现象很难查
     *    （旧工程踩过：HAL 的 VOS 宏编码错位，实际没升压）。 */
    __HAL_PWR_VOLTAGESCALING_CONFIG(PWR_REGULATOR_VOLTAGE_SCALE0);

    while (!__HAL_PWR_GET_FLAG(PWR_FLAG_VOSRDY))
    {
    }

    /* PLL1：25MHz / 5 = 5MHz，× 192 = 960MHz，/ 2 = 480MHz */
    RCC_OscInitStruct.OscillatorType = RCC_OSCILLATORTYPE_HSE;
    RCC_OscInitStruct.HSEState       = RCC_HSE_ON;
    RCC_OscInitStruct.PLL.PLLState   = RCC_PLL_ON;
    RCC_OscInitStruct.PLL.PLLSource  = RCC_PLLSOURCE_HSE;
    RCC_OscInitStruct.PLL.PLLM       = 5;
    RCC_OscInitStruct.PLL.PLLN       = 192;
    RCC_OscInitStruct.PLL.PLLP       = 2;
    RCC_OscInitStruct.PLL.PLLQ       = 4;
    RCC_OscInitStruct.PLL.PLLR       = 2;

    if (HAL_RCC_OscConfig(&RCC_OscInitStruct) != HAL_OK)
    {
        Error_Handler();
    }

    /* 总线分频：AHB /2 = 240MHz，APB1/2/3/4 /2 = 120MHz */
    RCC_ClkInitStruct.ClockType      = RCC_CLOCKTYPE_HCLK | RCC_CLOCKTYPE_SYSCLK
                                     | RCC_CLOCKTYPE_PCLK1 | RCC_CLOCKTYPE_PCLK2
                                     | RCC_CLOCKTYPE_D3PCLK1 | RCC_CLOCKTYPE_D1PCLK1;
    RCC_ClkInitStruct.SYSCLKSource   = RCC_SYSCLKSOURCE_PLLCLK;
    RCC_ClkInitStruct.SYSCLKDivider  = RCC_SYSCLK_DIV1;
    RCC_ClkInitStruct.AHBCLKDivider  = RCC_HCLK_DIV2;
    RCC_ClkInitStruct.APB3CLKDivider = RCC_APB3_DIV2;
    RCC_ClkInitStruct.APB1CLKDivider = RCC_APB1_DIV2;
    RCC_ClkInitStruct.APB2CLKDivider = RCC_APB2_DIV2;
    RCC_ClkInitStruct.APB4CLKDivider = RCC_APB4_DIV2;

    /* 480MHz 需要 4 个等待周期 */
    if (HAL_RCC_ClockConfig(&RCC_ClkInitStruct, FLASH_LATENCY_4) != HAL_OK)
    {
        Error_Handler();
    }
}

/* -------------------------------------------------------------------------- */
/* MPU 配置（CubeMX 默认，保留）                                                */
/* -------------------------------------------------------------------------- */
static void MPU_Config(void)
{
    MPU_Region_InitTypeDef MPU_InitStruct = {0};

    HAL_MPU_Disable();

    MPU_InitStruct.Enable           = MPU_REGION_ENABLE;
    MPU_InitStruct.Number           = MPU_REGION_NUMBER0;
    MPU_InitStruct.BaseAddress      = 0x0;
    MPU_InitStruct.Size             = MPU_REGION_SIZE_4GB;
    MPU_InitStruct.SubRegionDisable = 0x87;
    MPU_InitStruct.TypeExtField     = MPU_TEX_LEVEL0;
    MPU_InitStruct.AccessPermission = MPU_REGION_NO_ACCESS;
    MPU_InitStruct.DisableExec      = MPU_INSTRUCTION_ACCESS_DISABLE;
    MPU_InitStruct.IsShareable      = MPU_ACCESS_SHAREABLE;
    MPU_InitStruct.IsCacheable      = MPU_ACCESS_NOT_CACHEABLE;
    MPU_InitStruct.IsBufferable     = MPU_ACCESS_NOT_BUFFERABLE;

    HAL_MPU_ConfigRegion(&MPU_InitStruct);

    HAL_MPU_Enable(MPU_PRIVILEGED_DEFAULT);
}

/* -------------------------------------------------------------------------- */
/* 错误处理                                                                    */
/* -------------------------------------------------------------------------- */
void Error_Handler(void)
{
    /* 关中断后停在这里，方便调试器 attach 看现场。
     * 正式产品里这里应该改成复位或者点亮故障灯。 */
    __disable_irq();

    while (1)
    {
    }
}
