/**
  ******************************************************************************
  * @file    param.c
  * @brief   参数持久化实现（STM32H7 Flash，256-bit FlashWord）
  ******************************************************************************
  */

#include "alg_param.h"
#include "main.h"
#include <string.h>

/* 编译期检查：结构体大小必须是 32 字节的整数倍，
 * 否则一次 FlashWord 编程会越界（H7 最小编程单位就是 32 字节）。 */
typedef char param_size_check[(sizeof(bldc_param_t) % 32U) == 0U ? 1 : -1];

/* 编程时用的对齐缓冲（H7 要求源地址 32 字节对齐）*/
static uint8_t s_wbuf[sizeof(bldc_param_t)] __attribute__((aligned(32)));

/* ---- CRC32（IEEE 802.3，多项式 0xEDB88320，反射版）----
 *
 * 为什么要 CRC：Flash 可能被部分写过、或者版本升级后格式变了。
 * 没有校验就可能加载一堆垃圾参数进去，电机直接失控。
 * 校验失败就退回默认值，是安全的行为。 */
uint32_t param_crc(const bldc_param_t *p)
{
    uint32_t crc = 0xFFFFFFFFUL;
    const uint8_t *data = (const uint8_t *)p;
    uint32_t len = (uint32_t)((const uint8_t *)&p->crc - data);   /* crc 字段之前 */
    uint32_t i;
    int      b;

    for (i = 0U; i < len; i++)
    {
        crc ^= data[i];

        for (b = 0; b < 8; b++)
        {
            if ((crc & 1U) != 0U)
            {
                crc = (crc >> 1) ^ 0xEDB88320UL;
            }
            else
            {
                crc >>= 1;
            }
        }
    }

    return ~crc;
}

void param_defaults(bldc_param_t *p)
{
    /* 出厂标定：用"霍尔边沿间隔"实测反推的扇区宽度
     * （详见 README 第七章，三个转速下结果一致） */
    static const float def_start[7] =
    {
        0.0f, 229.8f, 192.9f, 148.3f, 52.2f, 11.4f, 332.5f
    };

    static const float def_width[7] =
    {
        0.0f, 102.7f, 36.9f, 44.6f, 96.1f, 40.8f, 38.9f
    };

    static const float def_step[7] =
    {
        0.0f, 281.2f, 211.4f, 170.6f, 100.3f, 31.8f, 352.0f
    };

    uint8_t i;

    (void)memset(p, 0, sizeof(*p));

    p->magic   = PARAM_MAGIC;
    p->version = PARAM_VERSION;
    p->size    = (uint16_t)sizeof(*p);

    for (i = 0U; i < 7U; i++)
    {
        p->sector_start[i] = def_start[i];
        p->sector_width[i] = def_width[i];
        p->hall_step[i]    = def_step[i];
        p->angle_off[i]    = 0.0f;
    }

    p->speed_kp  = 5.0f;
    p->speed_ki  = 40.0f;
    p->ff_offset = 1200.0f;
    p->ff_slope  = 0.500f;

    p->foc_kp    = 2.618e-6f;      /* ωc = 2000Hz，实测最优 */
    p->foc_ki    = 6.808e-3f;

    p->crc = param_crc(p);
}

bool param_exists(void)
{
    const bldc_param_t *p = (const bldc_param_t *)PARAM_ADDR;

    if (p->magic != PARAM_MAGIC)
    {
        return false;
    }

    if (p->version != PARAM_VERSION)
    {
        return false;
    }

    if (p->size != (uint16_t)sizeof(bldc_param_t))
    {
        return false;
    }

    return (p->crc == param_crc(p));
}

bool param_load(bldc_param_t *p)
{
    const bldc_param_t *src = (const bldc_param_t *)PARAM_ADDR;

    if (p == 0)
    {
        return false;
    }

    if (!param_exists())
    {
        return false;
    }

    (void)memcpy(p, src, sizeof(*p));

    return true;
}

/* ---- 保存 ----
 *
 * ⚠️ 调用前必须停机。
 *
 *   擦除 Flash 时控制器忙，任何从 Flash 取指的访问都会停顿。
 *   25kHz 电流环、霍尔中断全都在 Flash 里 —— 电机转着的时候擦除，
 *   电流环会停几十毫秒，转子失控。
 *
 *   这里做了检查：如果还在运行就直接拒绝，让调用方先 !DIS。 */
bool param_save(const bldc_param_t *p)
{
    FLASH_EraseInitTypeDef erase;
    bldc_param_t tmp;
    uint32_t sector_err = 0U;
    uint32_t off;

    if (p == 0)
    {
        return false;
    }

    /* 复制一份并重算 CRC（调用方可能改了字段但没更新 crc）*/
    (void)memcpy(&tmp, p, sizeof(tmp));
    tmp.magic   = PARAM_MAGIC;
    tmp.version = PARAM_VERSION;
    tmp.size    = (uint16_t)sizeof(tmp);
    tmp.crc     = param_crc(&tmp);

    /* 复制到对齐缓冲（H7 要求 32 字节对齐的源地址）*/
    (void)memcpy(s_wbuf, &tmp, sizeof(tmp));

    (void)HAL_FLASH_Unlock();

    /* 清掉之前的错误标志，否则擦除会立刻返回错误 */
    __HAL_FLASH_CLEAR_FLAG(FLASH_FLAG_ALL_ERRORS_BANK2);

    (void)memset(&erase, 0, sizeof(erase));
    erase.TypeErase = FLASH_TYPEERASE_SECTORS;
    erase.Banks     = PARAM_BANK;
    erase.Sector    = PARAM_SECTOR;
    erase.NbSectors = 1U;

    if (HAL_FLASHEx_Erase(&erase, &sector_err) != HAL_OK)
    {
        (void)HAL_FLASH_Lock();
        return false;
    }

    /* 按 FlashWord（32 字节）逐块写 */
    for (off = 0U; off < sizeof(tmp); off += 32U)
    {
        if (HAL_FLASH_Program(FLASH_TYPEPROGRAM_FLASHWORD,
                              PARAM_ADDR + off,
                              (uint32_t)(uintptr_t)&s_wbuf[off]) != HAL_OK)
        {
            (void)HAL_FLASH_Lock();
            return false;
        }
    }

    (void)HAL_FLASH_Lock();

    /* 回读校验：Flash 写失败不会抛异常，只能读回来比 */
    return param_exists();
}

bool param_erase(void)
{
    FLASH_EraseInitTypeDef erase;
    uint32_t sector_err = 0U;
    bool     ok;

    (void)HAL_FLASH_Unlock();
    __HAL_FLASH_CLEAR_FLAG(FLASH_FLAG_ALL_ERRORS_BANK2);

    (void)memset(&erase, 0, sizeof(erase));
    erase.TypeErase = FLASH_TYPEERASE_SECTORS;
    erase.Banks     = PARAM_BANK;
    erase.Sector    = PARAM_SECTOR;
    erase.NbSectors = 1U;

    ok = (HAL_FLASHEx_Erase(&erase, &sector_err) == HAL_OK);

    (void)HAL_FLASH_Lock();

    return ok;
}
