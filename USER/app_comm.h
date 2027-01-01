/**
  ******************************************************************************
  * @file    comm.h
  * @brief   串口通讯：遥测上报 + 命令解析
  *
  * 协议（ASCII 文本，一行一条，\r\n 结尾）：
  *
  *   上行（板子 → 上位机），每 100ms 一帧：
  *     $T,ms,ia,ib,ic,vbus,temp,hall,raw0,raw1,raw2,raw3,raw4
  *
  *   下行（上位机 → 板子）：
  *     !PING            连通测试，回 #OK,PING
  *     !STAT            回一行状态
  *     !RAW             回 5 个通道的原始 ADC 值和换算值
  *     !HALL            回霍尔原始码和换相步
  ******************************************************************************
  */
#ifndef __COMM_H
#define __COMM_H

#include <stdint.h>
#include <stdbool.h>

/* ---- 初始化串口接收状态 ---- */
bool comm_init(void);

/* ---- 主循环轮询：处理接收到的字节 ----
 * 非阻塞，每次只处理缓冲区里已有的数据，立刻返回。 */
void comm_poll(void);

/* ---- 发送一帧遥测 ----
 * 由 100ms 的任务调用（不要放进 1ms 节拍，阻塞发送会拖慢控制）。 */
void comm_send_telemetry(void);

/* ---- 遥测静默开关 ----
 *
 * 为什么需要：遥测帧每 100ms 一帧、约 60 字节，115200 下要发 5.2ms。
 * 调试时如果一条命令刚好和遥测撞上，命令的响应会被挤在遥测帧中间
 * 甚至被丢弃 —— 表现就是"发命令没反应"（本次调试实际踩到：
 * 连发 6 条 !STEP，只回了前 2 条）。
 *
 * 调试时先 !QUIET 关掉遥测，命令就能稳定收发。 */
void comm_set_quiet(bool quiet);
bool comm_is_quiet(void);

/* ---- 直接打印一行（调试用）---- */
void comm_print(const char *s);

#endif /* __COMM_H */
