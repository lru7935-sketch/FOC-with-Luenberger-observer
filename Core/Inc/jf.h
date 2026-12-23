/**
  ******************************************************************************
  * @file    jf.h
  * @brief   VOFA+ JustFloat 数据流（走 USB CDC 虚拟串口）
  * @note    6 个 float32(小端) + 帧尾 00 00 80 7F，VOFA+ 选 JustFloat、6 通道。
  *
  *          用法（两行）：
  *            1) 在周期性执行的函数里调 JF_Push(...)，传 6 个 float
  *            2) 在主循环 while(1) 里调 JF_Task()，负责把数据搬上 USB
  *
  *          它和 usb.c 的 printf 共用同一个 CDC 端点，同时发会互相抢 BUSY；
  *          printf 只把字符放进 FIFO，需调用 USB_Printf_Flush() 才会真正发出。
  ******************************************************************************
  */

#ifndef __JF_H_
#define __JF_H_

#include <stdint.h>

/* 抽点：每 JF_DECIM 次 JF_Push 存一帧。
 * JF_Push 在电流环中断里调用（42.5 kHz），JF_DECIM=4 → 10625 帧/s
 * （1 帧 28 B → 297.5 KB/s，USB 余量翻倍，VOFA 渲染压力减半）。
 * 曾经是 2 → 21250 帧/s（595 KB/s ≈ USB FS CDC 满速率，实测偏卡）。
 * 注意：不能改成 1（42.5 kHz = 1.19 MB/s，超过 USB 全速 CDC 实际吞吐）。
 * VOFA+ 的时间轴按 10625 Hz（每点 0.09412 ms）设置。 */
#define JF_DECIM        4U

/* 遥测开关：由 main 里的故障/参数打印逻辑控制；0 = 不存新帧（已有帧仍会发完） */
extern volatile uint8_t JF_Enable;

/* 往帧里塞 6 个通道，不保证立即发送（由 JF_Task 搬） */
void JF_Push(float c0, float c1, float c2, float c3, float c4, float c5);

/* 主循环里反复调用，把缓冲里的帧搬到 USB */
void JF_Task(void);

#endif /* __JF_H_ */
