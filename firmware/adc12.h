#ifndef __ADC12_H
#define __ADC12_H

#include"msp430.h"
#include"stdint.h"

// ==== 引脚标注 ====
// == P1.0 -- ADC采样通道
// == P2.2 -- 定时器时钟输入(使用外部晶振可选)

// === 定时器捕获的配置 ===
// == P2.4 -- 内部比较器V+
// == P2.5 -- 内部比较器V-
// == P5.2 -- 捕获定时器的时钟输入（可选）

void ADC_Init(void);
void TimerB1_Init(void);
void eCOMP_Init(void);
void TimerB2_Init(void);
// static void ADC_Sample_Start(void);

#endif

