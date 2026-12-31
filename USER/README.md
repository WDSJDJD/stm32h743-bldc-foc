# BYSELF_STM32H743_BLDC（工程名 222）

STM32H743 无刷电驱板，从 CubeMX 干净工程重建，分层代码。

---

## 目录结构

```
Core/                  CubeMX 生成，不手改
  Src/main.c           手写：初始化顺序 + 主循环 + 中断回调
  Src/{adc,dma,tim,usart,gpio}.c     CubeMX 生成的外设初始化
  Inc/main.h           引脚宏（CubeMX 生成）

USER/                  自己写的分层代码
  bsp_board.c/h        板级：DWT 微秒计时、1ms 节拍、节拍回调
  hal_adc.c/h          ADC + DMA：5 通道原始值读取（带竞态校验）
  hal_hall.c/h         霍尔：原始码 → 换相步
  meas.c/h             ADC 原始值 → 电流(mA)/电压(mV)/温度(0.1℃)
  comm.c/h             串口：UART4 遥测上报 + 命令解析
```

---

## 硬件接线（实测确认）

| 功能 | 引脚 | 说明 |
|---|---|---|
| **调试串口** | **PB9 = TX, PB8 = RX** | **UART4**，CH340 接这里 |
| TIM1 CH1/CH1N | PE9 / PE8 | U 相高/低 |
| TIM1 CH2/CH2N | PE11 / PE10 | V 相高/低 |
| TIM1 CH3/CH3N | PE13 / PE12 | W 相高/低 |
| ADC IA | PC0（ch10） | **硬件漏电，用 IB+IC 推算** |
| ADC IB | PC1（ch11） | |
| ADC IC | PC5（ch8） | |
| ADC VBUS | PA4（ch18） | 100k+8.2k 分压 |
| ADC NTC | PC4（ch4） | 10k/10k 分压 |
| 霍尔 H1/H2/H3 | PA2 / PA1 / PA0 | 内部上拉 |
| DRV ENABLE / CAL | PD2 / PD3 | 上电默认 Low |
| DRV nFAULT | PD4 | 低有效，上拉 |

⚠️ **CubeMX 里配的是 USART6（PC6/PC7），但实际 CH340 接在 PB9/PB8。**
所以 `comm.c` 绕过 CubeMX，直接用寄存器初始化 UART4。

---

## 时钟

```
HSE 25MHz → PLL1 (M=5, N=192, P=2) → 480 MHz
AHB /2  → HCLK 240 MHz
APB1/2/3/4 /2 → 120 MHz
VOS = Scale 0
FLASH_LATENCY = 4

PLL2 (M=2, N=12, P=2) → 75 MHz → ADC（异步 /1）
```

⚠️ **ADC 时钟 75 MHz 超过 STM32H743 规格的 50 MHz。**
这是按用户要求"先不改"保留的。如果出现 ADC 读数异常
（非线性、某些通道不转换、随温度漂移），第一个要查的就是这个。

---

## 串口协议

### 上行（板子 → PC），每 100ms 一帧

```
$T,ms,ia,ib,ic,vbus,temp,hall,step,raw0,raw1,raw2,raw3
```

| 字段 | 含义 | 单位 |
|---|---|---|
| ms | 运行时间 | ms |
| ia/ib/ic | 三相电流 | mA（带符号） |
| vbus | 母线电压 | mV |
| temp | 板温 | 0.1℃（239 = 23.9℃） |
| hall | 霍尔原始码 | 0~7 |
| step | 换相步 | 1~6，0=无效 |
| raw0~3 | IA/IB/IC/VBUS 原始 ADC 值 | 0~65535 |

### 下行（PC → 板子）

| 命令 | 回复 |
|---|---|
| `!PING` | `#OK,PING` |
| `!STAT` | `#OK,STAT,ms=...,ok=1,ia=...` |
| `!RAW` | `#OK,RAW,raw0,...,ia=...,vbus=...` |
| `!HALL` | `#OK,HALL,raw=4,step=1,deg=0` |

---

## 重建过程中踩到并修掉的 5 个坑

| # | 坑 | 现象 | 根因 |
|---|---|---|---|
| 1 | **DMA 缓冲区放在 0x24000000** | `SystemCoreClock` 变成 0，全局变量被改写 | 该地址是 `.data` 段起始，DMA 每搬一次就覆盖一遍。改到 0x24008000 |
| 2 | **TIM1 没启动** | ADC 全读 0，且不报错 | ADC 靠 TIM1 的 TRGO 触发，TIM1 不跑就没有 TRGO。加 `HAL_TIM_PWM_Start` |
| 3 | **串口选错** | MCU 侧 TXE/TC 全正常但 PC 收不到 | CH340 接在 PB9/PB8（UART4），不是 PC6/PC7（USART6） |
| 4 | **零点校准时机不对** | 三相电流全是 -20A 以上 | `meas_init()` 紧跟 PWM 启动，ADC 一帧都没转换完，读到缓冲区初值 0 |
| 5 | **IA 通道硬件漏电** | ia 有 -4.6A 固定偏置 | PC0/ch10 引脚漏电（旧工程已记录）。改用 `ia = -(ib+ic)` |

---

## 已验证的功能

```
✅ 串口收发（UART4，115200）
✅ ADC 5 通道（vbus 24.0V，temp 23.9℃，与万用表一致）
✅ 霍尔读取（4 → step 1）
✅ 电流换算（sum = 0，零点误差约 ±1A）
✅ DWT 微秒计时
✅ 1ms 节拍（TIM6）
✅ TIM1 六路互补 PWM（占空比 0，未驱动电机）
```

## 下一步

1. 电流零点再精细校准（当前 ib/ic 还有约 -1A 偏差）
2. 六步换相（`hal_motor_pwm` + 状态机）
3. SINE / I-f 开环
4. FOC 电流环
