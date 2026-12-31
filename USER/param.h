/**
  ******************************************************************************
  * @file    param.h
  * @brief   参数持久化：把标定结果和整定参数存进 Flash
  *
  * 为什么需要：
  *   以前霍尔标定表是编译期常量（写在 bldc_svc.c 里），角度偏移在 RAM。
  *   结果是：换电机要改代码重编译，每次上电偏移清零、转速环参数回到默认。
  *
  *   有了这个模块，标定一次就存下来，之后上电自动加载。
  *
  * 存储位置：Bank2 的 Sector 7（0x081E0000，128KB）
  *   代码在 Bank1（0x08000000，实测只占 67KB），Bank2 全空。
  *   双 Bank 的好处：擦写 Bank2 时 CPU 仍可从 Bank1 取指，
  *   但中断服务程序也在 Bank1，擦除期间 Flash 控制器忙，
  *   所以**保存前必须停机**（见 param_save 里的检查）。
  *
  * 编程单位：STM32H7 是 256-bit FlashWord（32 字节），
  *   所以结构体必须按 32 字节对齐、大小是 32 的整数倍。
  ******************************************************************************
  */

#ifndef __PARAM_H
#define __PARAM_H

#include <stdint.h>
#include <stdbool.h>

/* 存储地址与标识 */
#define PARAM_ADDR      0x081E0000UL
#define PARAM_SECTOR    FLASH_SECTOR_7
#define PARAM_BANK      FLASH_BANK_2
#define PARAM_MAGIC     0x504D5231UL      /* "PMR1" */
#define PARAM_VERSION   2U

/* 参数结构。字段顺序变了要升 PARAM_VERSION，否则旧数据会被当成新格式。
 *
 * 大小必须 32 字节对齐（FlashWord），末尾用 pad 补齐。 */
typedef struct
{
    uint32_t magic;                 /* PARAM_MAGIC */
    uint16_t version;               /* PARAM_VERSION */
    uint16_t size;                  /* sizeof(bldc_param_t) */

    /* ---- 霍尔标定（三张表必须自洽）---- */
    float    sector_start[7];       /* 各扇区起始角（度）*/
    float    sector_width[7];       /* 各扇区宽度（度），总和 360 */
    float    hall_step[7];          /* 各状态代表角度（阶跃模式用）*/
    float    angle_off[7];          /* 逐扇区角度微调（闭环自校正用）*/

    /* ---- 转速环 ---- */
    float    speed_kp;              /* mA/rpm */
    float    speed_ki;              /* mA/(rpm·s) */
    float    ff_offset;             /* 前馈截距（mA）*/
    float    ff_slope;              /* 前馈斜率（mA/rpm）*/

    /* ---- 电流环 ---- */
    float    foc_kp;                /* 归一化电压 / mA */
    float    foc_ki;                /* 归一化电压 / (mA·s) */

    uint32_t crc;                   /* 前面所有字节的 CRC32 */
    uint32_t pad[3];                /* 补齐到 32 字节倍数 */
} bldc_param_t;

/* 从 Flash 加载。成功返回 true（magic/版本/CRC 都校验过）。
 * 失败时 p 不被修改。 */
bool param_load(bldc_param_t *p);

/* 保存到 Flash（先擦再写）。**电机必须在停机状态**，
 * 否则擦除会让 25kHz 中断取指停顿，电流环失控。 */
bool param_save(const bldc_param_t *p);

/* 擦除参数（恢复成代码里的默认值） */
bool param_erase(void);

/* 检查 Flash 里是否有有效参数（不加载） */
bool param_exists(void);

/* 填默认值（和 bldc_svc.c 里的出厂标定一致） */
void param_defaults(bldc_param_t *p);

/* CRC32（IEEE 802.3，多项式 0xEDB88320），对 p 的 crc 之前部分计算 */
uint32_t param_crc(const bldc_param_t *p);

#endif /* __PARAM_H */
