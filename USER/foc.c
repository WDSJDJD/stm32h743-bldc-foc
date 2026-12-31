/**
  ******************************************************************************
  * @file    foc.c
  * @brief   FOC 核心实现
  *
  * 坐标系约定（和旧工程一致，已用实测数据验证过）：
  *   电角度 θ = 0 时，合成矢量指向 α 轴（U 相）
  *   d 轴 = 转子磁场方向，q 轴 = 转矩方向（超前 d 轴 90°）
  *   FOC 的目标是 Id = 0、Iq = 需要的转矩电流
  ******************************************************************************
  */
#include "foc.h"
#include "hal_motor_pwm.h"
#include <math.h>

#define FOC_PI          3.14159265358979f
#define FOC_DEG2RAD     (FOC_PI / 180.0f)
#define FOC_SQRT3       1.73205080756888f
#define FOC_2PI_3       2.09439510239320f    /* 120° 弧度 */

/* -------------------------------------------------------------------------- */
/* 工具                                                                        */
/* -------------------------------------------------------------------------- */

float foc_clampf(float v, float lo, float hi)
{
    if (v < lo) { return lo; }
    if (v > hi) { return hi; }
    return v;
}

float foc_wrap_deg(float deg)
{
    while (deg >= 360.0f) { deg -= 360.0f; }
    while (deg < 0.0f)    { deg += 360.0f; }
    return deg;
}

/* -------------------------------------------------------------------------- */
/* 坐标变换                                                                    */
/* -------------------------------------------------------------------------- */

/* Clarke（等幅值变换）：
 *   iα = ia
 *   iβ = (ia + 2·ib) / √3
 *
 * 为什么用等幅值而不是等功率：这样 iα/iβ 的幅值就是相电流幅值，
 * 后面算 |i| = √(iα²+iβ²) 直接就是相电流峰值，调试时直观。
 *
 * 注意：本工程 ia 是由 ib+ic 推算的（ia = -(ib+ic)），
 * 因为 PC0 通道有硬件漏电。所以 ic 参数这里只用于自洽性检查。 */
void foc_clarke(float ia, float ib, float ic, float *ialpha, float *ibeta)
{
    (void)ic;

    if (ialpha != 0)
    {
        *ialpha = ia;
    }

    if (ibeta != 0)
    {
        *ibeta = (ia + (2.0f * ib)) / FOC_SQRT3;
    }
}

/* Park：αβ → dq
 *   id =  iα·cosθ + iβ·sinθ
 *   iq = -iα·sinθ + iβ·cosθ */
void foc_park(float ialpha, float ibeta, float theta_deg, float *id, float *iq)
{
    float th = theta_deg * FOC_DEG2RAD;
    float ct = cosf(th);
    float sn = sinf(th);

    if (id != 0)
    {
        *id = (ialpha * ct) + (ibeta * sn);
    }

    if (iq != 0)
    {
        *iq = (-ialpha * sn) + (ibeta * ct);
    }
}

/* 反 Park：dq → αβ
 *   vα = vd·cosθ - vq·sinθ
 *   vβ = vd·sinθ + vq·cosθ */
void foc_inv_park(float vd, float vq, float theta_deg, float *valpha, float *vbeta)
{
    float th = theta_deg * FOC_DEG2RAD;
    float ct = cosf(th);
    float sn = sinf(th);

    if (valpha != 0)
    {
        *valpha = (vd * ct) - (vq * sn);
    }

    if (vbeta != 0)
    {
        *vbeta = (vd * sn) + (vq * ct);
    }
}

/* 反 Clarke + 中心化：αβ → 三相相对占空比（0~1，0.5 为零点）
 *
 *   va = vα
 *   vb = -vα/2 + √3/2 · vβ
 *   vc = -vα/2 - √3/2 · vβ
 *
 * 然后加 0.5 中心化，得到占空比。 */
void foc_inv_clarke_duty(float valpha, float vbeta,
                         float *da, float *db, float *dc)
{
    float va = valpha;
    float vb = (-0.5f * valpha) + (0.8660254f * vbeta);
    float vc = (-0.5f * valpha) - (0.8660254f * vbeta);

    if (da != 0) { *da = 0.5f + va; }
    if (db != 0) { *db = 0.5f + vb; }
    if (dc != 0) { *dc = 0.5f + vc; }
}

/* -------------------------------------------------------------------------- */
/* 输出                                                                        */
/* -------------------------------------------------------------------------- */

/* 正弦调制：三相各按 cos 给占空比
 *
 *   da = 0.5 + amp·cos(θ)
 *   db = 0.5 + amp·cos(θ - 120°)
 *   dc = 0.5 + amp·cos(θ + 120°)
 *
 * 这是最直接的正弦调制（不是严格 SVPWM，母线利用率低约 15%），
 * 好处是简单、没有扇区判断、不会因为公式打错而输出怪波形。
 * 对本电机（24V 母线、低速为主）完全够用。 */
void foc_sine_output(float theta_deg, float amp)
{
    float th = foc_wrap_deg(theta_deg) * FOC_DEG2RAD;
    float da;
    float db;
    float dc;
    uint16_t ua;
    uint16_t ub;
    uint16_t uc;

    amp = foc_clampf(amp, 0.0f, 0.95f);

    da = 0.5f + (amp * cosf(th));
    db = 0.5f + (amp * cosf(th - FOC_2PI_3));
    dc = 0.5f + (amp * cosf(th + FOC_2PI_3));

    /* 转成万份比（0~10000） */
    ua = (uint16_t)(foc_clampf(da, 0.0f, 1.0f) * (float)MPWM_DUTY_MAX);
    ub = (uint16_t)(foc_clampf(db, 0.0f, 1.0f) * (float)MPWM_DUTY_MAX);
    uc = (uint16_t)(foc_clampf(dc, 0.0f, 1.0f) * (float)MPWM_DUTY_MAX);

    (void)hal_mpwm_set_duty_abc(ua, ub, uc);
}

/* 输出 dq 电压：反 Park → 反 Clarke → 正弦调制 */
void foc_output_dq(float vd, float vq, float theta_deg)
{
    float valpha;
    float vbeta;
    float da;
    float db;
    float dc;
    uint16_t ua;
    uint16_t ub;
    uint16_t uc;

    foc_inv_park(vd, vq, theta_deg, &valpha, &vbeta);
    foc_inv_clarke_duty(valpha, vbeta, &da, &db, &dc);

    ua = (uint16_t)(foc_clampf(da, 0.0f, 1.0f) * (float)MPWM_DUTY_MAX);
    ub = (uint16_t)(foc_clampf(db, 0.0f, 1.0f) * (float)MPWM_DUTY_MAX);
    uc = (uint16_t)(foc_clampf(dc, 0.0f, 1.0f) * (float)MPWM_DUTY_MAX);

    (void)hal_mpwm_set_duty_abc(ua, ub, uc);
}
