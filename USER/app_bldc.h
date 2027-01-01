/**
  ******************************************************************************
  * @file    bldc_svc.h
  * @brief   无刷电机状态机：六步换相
  *
  * 状态流转：
  *
  *   IDLE ──bldc_start()──→ ALIGN ──(400ms)──→ RUN
  *     ↑                                          │
  *     └──────────── bldc_stop() ─────────────────┘
  *
  *   IDLE  : 六路输出全关，MOE 关闭，DRV 关闭
  *   ALIGN : 给一个固定电压矢量把转子拉到确定位置（开环强制对齐）
  *   RUN   : 按霍尔信号换相，占空比由油门决定
  *
  * 为什么要 ALIGN：
  *   静止时转子的位置和霍尔读数可能正好落在"净转矩为零"的死点上，
  *   直接换相电机会原地抖动但转不起来。先给固定矢量把转子拉到一个
  *   确定位置，之后按霍尔换相就有转矩了。
  ******************************************************************************
  */
#ifndef __BLDC_SVC_H
#define __BLDC_SVC_H

#include <stdint.h>
#include <stdbool.h>

typedef enum
{
    BLDC_STATE_IDLE = 0,
    BLDC_STATE_ALIGN,
    BLDC_STATE_OPENLOOP,    /* 开环强制推进（六步，起步用） */
    BLDC_STATE_RUN,         /* 六步闭环：按霍尔换相 */
    BLDC_STATE_SINE,        /* 正弦驱动（FOC 的载体，低震动低噪音） */
    BLDC_STATE_FOC,         /* 电流闭环（Id=0，Iq 给转矩） */
    BLDC_STATE_FAULT,
} bldc_state_t;

/* ---- 初始化（PWM + 驱动层，不启动电机）---- */
bool bldc_init(void);

/* ---- 启动：对齐 → 运行 ----
 * duty 是对齐和运行用的初始占空比（万份比，0~10000）。
 * 建议从 400~600（4%~6%）开始，太大对齐时会拉出大电流。 */
bool bldc_start(uint16_t duty);

/* ---- 停止：立即关输出，回到 IDLE ---- */
void bldc_stop(void);

/* ---- 调油门（只在 RUN 状态有效）---- */
void bldc_set_duty(uint16_t duty);

/* ---- 1ms 节拍（由 bsp 的 tick 回调调用）----
 * 负责：对齐计时、霍尔换相、故障检测 */
void bldc_tick_1ms(void);

/* ---- 10kHz 霍尔采样（由 TIM1 更新中断调用）----
 *
 * 为什么需要这么高的采样率：
 *   1ms 轮询测不出霍尔边沿的精确时刻。而判断"开环到底有没有失步"
 *   必须靠**实际边沿间隔**反算电转速，再和程序自己推进的换相频率对比：
 *     两者一致 → 转子真的跟着转
 *     边沿率明显偏低 → 转子在失步/震动（换相计数照样在涨，会骗人）
 *
 * 这里只做测量（边沿时间戳 + 电转速），不做换相 ——
 * 换相仍然由 bldc_tick_1ms 按霍尔状态决定，避免两个上下文互相干扰。 */
void bldc_hall_tick_10k(void);

/* ---- 实测电转速（由霍尔边沿间隔反算）----
 * 返回 0 表示还没测到有效边沿（比如静止）。 */
int32_t bldc_erpm(void);

/* ---- 转向 ----
 * dir > 0 正转，dir < 0 反转。
 * 返回 false 表示电机正在运行 —— 必须先停机再换向，
 * 运行中改方向会让角度插值突然反向，转子被"拽"一下。 */
bool     bldc_set_dir(int8_t dir);
int8_t   bldc_get_dir(void);

/* ---- 霍尔边沿计数（诊断：判断转子是否真的在转）---- */
uint32_t bldc_hall_edges(void);

/* ==== 正弦驱动（FOC 的载体）====
 *
 * 六步换相的转矩脉动是原理性的（每 60° 电流突变），
 * 震动和噪音消不掉。正弦驱动让三相同时按正弦调制、合成矢量平滑旋转，
 * 这是实现低噪音的唯一路径。
 *
 *   bldc_sine_start(hz)  以给定电频率启动（先从 ALIGN 对齐再进入 SINE）
 *   bldc_sine_freq(hz)   运行中改频率
 *
 * 第一版是**电压开环**（I/f）：角度由程序按设定频率推进，
 * 不需要霍尔也不闭环电流。先用它验证"正弦调制能不能让电机平滑转"，
 * 通了之后再把角度换成霍尔估算、把电压换成电流环输出。 */
bool bldc_sine_start(float freq_hz);
void bldc_sine_freq(float freq_hz);
float bldc_sine_theta(void);

/* ---- 固定电压矢量（电流标定专用）----
 *
 * theta_deg      : 电角度（0~360）
 * amp_permille   : 调制幅值（千分比，5~500 → 0.5%~50%）
 *
 * 三相全部 PWM、角度静止。转子会被拉到对齐位并停住，
 * 相电流变成稳定直流 —— 适合和万用表对比标定增益。
 *
 * ⚠️ 不能用 !STEP（六步）标定电流：六步总有一相悬空，
 *    那相的 CSA 输入浮空，读数无效。 */
void bldc_fixed_vector(float theta_deg, uint16_t amp_permille);

/* ==== FOC 电流闭环 ====
 *
 * 为什么必须闭电流：本电机相电阻只有约 0.013Ω，占空比每 1% 就对应
 * 十几安电流，电压开环完全控制不住。只有电流环能把电流压在目标值。
 *
 *   iq_ref_ma   : q 轴（转矩）电流目标，mA。正负决定转向。
 *   theta_deg   : 起始电角度
 *   theta_fixed : true = 角度固定（标定/PI 测试）；
 *                 false = 由 bldc_foc_set_omega 推进（真正转起来）
 *
 * Id 参考恒为 0（不产生无效电流）。 */
bool bldc_foc_start(float iq_ref_ma, float theta_deg, bool theta_fixed);

/* 运行中改 q 轴电流目标（内部有斜坡，不会阶跃冲击） */
void bldc_foc_set_iq(float iq_ref_ma);

/* 设置角度推进速度（度/秒）。0 = 停转 */
void bldc_foc_set_omega(float deg_per_sec);

/* 停止电流环（只清标志，输出由 bldc_stop 关） */
void bldc_foc_stop(void);

/* 诊断读数 */
float bldc_foc_iq(void);
float bldc_foc_id(void);
float bldc_foc_vq(void);
float bldc_foc_vd(void);
float bldc_foc_iq_ref(void);
float bldc_foc_theta(void);

/* 滤波后的 id/iq（时间常数 2.56ms）。
 *
 * 瞬时值会因为"阶跃角度"的霍尔跳变而剧烈波动，那只是数学瞬态；
 * 这两个值反映真实的平均转矩/励磁电流，用来判断控制是否稳定。 */
float bldc_foc_iq_filt(void);
float bldc_foc_id_filt(void);

/* 实测角速度（度/秒），由霍尔边沿间隔算出。
 *
 * 换算关系：erpm（电转速，转/分）= ω / 6
 *   ω = 16200 度/秒  →  erpm 2700
 *
 * 插值开启时这是个关键量：θ = 扇区起始角 + ω × 已过时间。
 * 验证方法：!OMG 读到的 ω 应该和 !BLDC 的 er= 值满足 ω ≈ er × 6。 */
float bldc_foc_omega_meas(void);
bool  bldc_foc_omega_valid(void);

/* 插值诊断（定位插值问题时用） */
uint8_t bldc_foc_hall_step_now(void);       /* 当前霍尔状态 1~6 */
float   bldc_foc_sector_start(void);        /* 该扇区起始角（度） */

/* ---- 逐扇区角度微调（闭环自校正）---- */
bool    bldc_angle_off_set(uint8_t step, int16_t deg10);
int16_t bldc_angle_off_get(uint8_t step);
void    bldc_angle_off_clear(void);
float   bldc_foc_sector_width(void);        /* 该扇区宽度（度） */
float   bldc_foc_sector_elapsed_ms(void);   /* 本扇区已经过的时间（ms） */

/* 三相占空比（直接读 TIM1 的 CCR，单位 0~10000）
 *
 * 用途：验证 PI 算出的 vd/vq 是否真的落到了硬件上。
 * 理论关系：duty ≈ (0.5 + v) × 10000，v 是归一化后的调制量。 */
uint16_t bldc_foc_duty_a(void);
uint16_t bldc_foc_duty_b(void);
uint16_t bldc_foc_duty_c(void);

/* ---- Id 对齐（标定霍尔 ↔ 电角度专用）----
 *
 * ⚠️ 标定必须用 Id，不能用 Iq：
 *   Iq 是切向转矩，角度固定时转子会被拉到"最大转矩点"（超前 90°），
 *   停不到给定角度上，标出来的对应关系是错的。
 *   Id 产生的磁场方向就是给定角度，转子会被吸到该方向，才是正确对齐。
 *
 * current_ma: 2~4A 就够（0.013Ω 电机不需要大电流）。
 * 内部会经过和 !FOC 一样的电流环，有 15A 上限和过流保护。 */
bool bldc_align_id(float theta_deg, float current_ma);

/* ---- 霍尔闭环（真正的 FOC 位置反馈）----
 *
 * 打开后 θ 由霍尔状态给出（用实测标定的映射表），而不是开环推进。
 * 这是 FOC 的必要部分：Park 变换的 θ 必须是转子真实位置，
 * 否则 id/iq 的分解就错，转矩方向乱跳（表现为前进一会儿后退一会儿）。
 *
 * 使用顺序：
 *   1. !FOC,<iq>,0,0      启动电流环（角度固定，先用它对齐）
 *   2. !HALLON            切到霍尔闭环
 *   3. !IQ,<iq>           给转矩电流，转子开始转
 *
 * 注意：霍尔闭环要求转子已经在动或有明确位置。完全静止时霍尔给的是
 * 一个固定角度，此时的 iq 会把它当成"转矩电流"，转子会朝那个方向转。 */
void bldc_foc_set_hall_mode(bool enable);
bool bldc_foc_hall_mode(void);

/* ---- 扇区内插值开关（默认关）----
 *
 * 关闭（默认）：θ 取该霍尔状态的代表角度，6 个离散值。简单可靠，
 *               但转矩有 6 倍频脉动。实测这一版能稳定转。
 * 打开：θ 在扇区内连续推进，理论上更平顺。
 *       但它依赖"预测本扇区会持续多久"，而各扇区宽度 30°~120° 差 4 倍，
 *       预测失准时 θ 会偏几十度 → Park 算错 → 电流失控。
 *       启用后必须检查 id 是否仍在 0 附近、电流是否平稳。 */
void bldc_foc_set_interp(bool enable);
bool bldc_foc_interp(void);

/* ---- 一键启动（推荐用这个，不要手动拼流程）----
 *
 * 实测：直接 !FOC → !HALLON → !IQ 只有 1/6 成功率（阶跃角度太粗，
 * 静止时启动容易卡在齿槽里）。而"开环拖起来再切闭环"是 3/3 成功。
 *
 * 本函数内部自动完成：
 *   1. 开环推进（360°/s）拖 2.5 秒，让转子跟着磁场转起来
 *   2. 切霍尔闭环，θ 交给真实转子位置
 *   3. 如果开环期间霍尔一次都没变化（转子卡死/接线错），直接判失败停机
 *
 * iq_ma: 转矩电流目标，内部钳到 FOC_IQ_MAX_MA（6000mA，实测安全区间）。
 * 返回 false 表示 DRV 故障或电流环没能启动。 */
bool bldc_start_foc(float iq_ma);

/* 启动进度查询（诊断用） */
typedef enum
{
    FOC_START_IDLE = 0,
    FOC_START_OPENLOOP,
    FOC_START_DONE,
} foc_start_state_t;

foc_start_state_t bldc_start_state(void);

/* ---- 转速闭环（外环）----
 *
 * 电流环控的是转矩，转速由"转矩 vs 负载"平衡决定 ——
 * 给定电流不等于给定转速。要"给 3000rpm 就跑 3000rpm"必须加外环。
 *
 * 结构与约束见 bldc_svc.c 里转速环那段注释。要点：
 *   · 反馈每转一圈才更新一次（3456rpm 时约 5.7ms），带宽必须远低于它
 *   · 转速低于 SPEED_RPM_MIN 时闭环失效，会自动给满电流把转子拖起来
 *   · 启动仍走"开环拖动 → 霍尔闭环"，只是闭环后多套一层转速 PI */

/* 启动到指定机械转速。rpm 例子：3000。
 * 返回 false 表示 DRV 故障或电流环没起来。 */
bool  bldc_start_speed(float rpm);

/* 运行中改目标转速 */
void  bldc_set_speed(float rpm);

/* 退出转速模式（之后 !IQ 给的就是纯转矩电流）*/
void  bldc_speed_mode_off(void);

bool  bldc_speed_mode(void);
float bldc_speed_rpm_tgt(void);       /* 目标机械转速 */
float bldc_speed_rpm_now(void);       /* 实测机械转速 */

/* ---- 波形记录（示波器模式）----
 *
 * 串口传不了实时的三相波形（420Hz 电频率 vs 115200 波特率），
 * 所以先按 25kHz 缓存 256 点（10.24ms），再分块读走。
 *
 * 用法：
 *   bldc_wave_start()       开始记录
 *   等 20ms（256 点 × 40µs = 10.24ms）
 *   bldc_wave_busy()        false 表示记完了
 *   bldc_wave_len()         实际点数
 *   bldc_wave_get(i, ...)   逐点读
 *
 * 电流单位 mA（int16 范围 ±32A，够用）。 */
bool     bldc_wave_start(void);
bool     bldc_wave_busy(void);
uint16_t bldc_wave_len(void);
bool     bldc_wave_get(uint16_t idx, int16_t *a, int16_t *b, int16_t *c);

/* ---- 霍尔边沿间隔记录（诊断转矩脉动）----
 *
 * 电流波形受模拟噪声干扰，做不了可靠的频谱分析。
 * 霍尔信号是干净的方波，边沿间隔直接反映转速瞬态 ——
 * 转矩脉动会让间隔呈现周期性起伏，幅度可读。 */
bool     bldc_hall_dt_start(void);
bool     bldc_hall_dt_busy(void);
uint8_t  bldc_hall_dt_len(void);
uint16_t bldc_hall_dt_get(uint8_t idx);
uint8_t  bldc_hall_dt_step_get(uint8_t idx);   /* 该间隔对应的扇区号 1~6 */

/* ---- 按扇区统计 iq（诊断 1 倍频脉动）----
 * 如果 6 个扇区的平均 iq 差异 >2%，说明存在扇区级转矩不均。 */
/* ---- 内部接口：bldc_svc.c 往诊断模块喂数据 ----
 * 波形采样：10kHz 节拍里每拍调一次（自己读 ADC）
 * 霍尔间隔：边沿处理里调一次 */
void     bldc_diag_wave_sample(void);
void     bldc_diag_tbq_sample(float iq_ma, float id_ma, uint8_t hall_step);
void     bldc_diag_hall_dt_record(uint32_t dt_us, uint8_t prev_step);

/* ---- 按扇区统计 iq（诊断 1 倍频脉动）---- */
bool     bldc_tbq_start(void);
bool     bldc_tbq_busy(void);
uint16_t bldc_tbq_len(void);
void     bldc_tbq_avg(int32_t out[7], uint16_t cnt[7]);
void     bldc_tbq_avg_id(int32_t out[7], uint16_t cnt[7]);   /* id 均值，判断角度偏差方向 */

/* ---- 按电角度分桶统计 iq（转矩脉动前馈的标定）----
 * 60 个桶 × 6°，每桶统计 iq 均值和样本数。
 * 标定出 iq(θ) 曲线后，前馈补偿量 = -(iq(θ) - mean(iq))。 */
#define TQ_BUCKETS     60U
#define TQ_READ_PER    20U      /* 每次串口读 20 个桶 */

void     bldc_tq_stat_start(void);
void     bldc_tq_stat_stop(void);
bool     bldc_tq_stat_busy(void);
uint32_t bldc_tq_stat_total(void);
bool     bldc_tq_stat_get(uint8_t idx, int32_t *avg, uint16_t *cnt);
bool     bldc_tq_stat_get_id(uint8_t idx, int32_t *avg, uint16_t *cnt);
void     bldc_tq_stat_sample(float theta_deg, float iq_ma, float id_ma);

/* ---- 转矩脉动前馈补偿 ----
 * comp[i] = iq(θ_i) - mean(iq)，由 !TQP 标定数据填入；
 * 增益 gain 从 1.0 起调。补偿是固定前馈，不构成闭环。 */
#define TQ_COMP_LEN     60U
void  bldc_tq_comp_set(uint8_t idx, float ma);
void  bldc_tq_comp_gain(float g);
void  bldc_tq_comp_enable(bool on);
void  bldc_tq_comp_clear(void);
bool  bldc_tq_comp_is_on(void);
float bldc_tq_comp_gain_get(void);
float bldc_tq_comp_ma(float theta_deg);
float bldc_sine_get_freq(void);
float bldc_sine_get_tgt(void);
float bldc_sine_get_amp(void);

/* ---- 10kHz 中断计数（诊断）----
 * 每秒钟应该增加 20000（中心对齐上下溢各一次）。
 * 远小于这个数说明中断里浮点运算太慢，赶上不上 PWM 周期。 */
uint32_t bldc_tick_count(void);

/* ---- 状态查询 ---- */
bldc_state_t bldc_state(void);
uint8_t      bldc_step(void);       /* 当前换相步 1~6，0=无效 */
uint16_t     bldc_duty(void);
uint32_t     bldc_commutations(void);   /* 累计换相次数（诊断） */
const char  *bldc_state_name(void);

/* ==== 调试接口：手工换相 ====
 *
 * 用途：验证换相表和相序对不对，不依赖霍尔。
 *
 *   bldc_debug_step(n)          强制输出第 n 步（1~6），保持不动
 *   bldc_debug_scan(on, ms)     每 ms 毫秒自动下一步（ms 越小越快）
 *   bldc_debug_offset(n)        霍尔步加偏移（0~5），扫描找正确相位
 *
 * 判断方法：
 *   SCAN 慢速(500ms) 能一格一格转 → 换相表和对
 *   SCAN 快速(20ms) 能连续转      → 开环推进可行，问题在闭环切换
 *   SCAN 快速也震动               → 占空比或相序问题
 *
 *   OFFSET 试 0~5，哪个能让 !EN 正常转起来就是正确相位。 */
bool bldc_debug_step(uint8_t step, uint16_t duty);
void bldc_debug_scan(bool enable, uint16_t interval_ms);
void bldc_debug_offset(uint8_t offset);
uint8_t bldc_debug_offset_get(void);

/* ---- 故障诊断 ----
 * 记录最近一次保护动作的编号、当时的峰值电流和转速。
 * code: 1=DRV硬件 2=过流50A 3=堵转 4=过温 5=欠压 6=开环超时 7=快速过流60A */
int32_t bldc_fault_code(void);
int32_t bldc_fault_ipeak(void);
int32_t bldc_fault_rpm(void);

/* ---- 参数持久化 ----
 * 标定表、角度偏移、PI 参数存进 Flash（Bank2 Sector 7），上电自动加载。
 * ⚠️ !SAVE 前必须停机（擦 Flash 会让 25kHz 中断取指停顿）。 */
void bldc_param_init(void);
bool bldc_param_save(void);
void bldc_param_reset_default(void);
bool bldc_param_stored(void);

/* ---- 一键自动标定（霍尔扇区宽度）----
 * !AUTOCAL[,rpm] 启动，状态机跑在 1ms 节拍里。
 * 标定完不会自动保存，需要再发 !SAVE。 */
bool        bldc_autocal_start(float rpm);
void        bldc_autocal_abort(void);
void        bldc_autocal_tick(void);
const char *bldc_autocal_state_str(void);
uint16_t    bldc_autocal_progress(void);

/* ---- 故障自动恢复 ----
 * 只对可恢复故障（瞬时过流/堵转）重试，过温/欠压/DRV硬件故障不重试。
 * 默认关闭，用 !ARESET,1 开启。 */
void    bldc_areset_enable(bool on);
bool    bldc_areset_enabled(void);
uint8_t bldc_areset_tries(void);
void    bldc_areset_tick(void);

#endif /* __BLDC_SVC_H */
