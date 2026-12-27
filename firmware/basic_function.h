#ifndef __BASIC_FUNCTION_H
#define __BASIC_FUNCTION_H

#include <msp430fr2355.h>
#include <stdint.h>
#include <string.h>
#include <stdlib.h>   
#include <time.h>     
#include <math.h>


#define u8 unsigned char
#define u16 unsigned int
#define u32 unsigned long
#define u64 unsigned long long
/************** 系统时钟配置 ******************/
void Dco_Config_1MHz(void);                 //DCO频率配置为1MHZ
void Dco_Config_2MHz(void);                 //DCO频率配置为2MHZ
void Dco_Config_4MHz(void);                 //DCO频率配置为4MHZ
void Dco_Config_8MHz(void);                 //DCO频率配置为8MHZ
void Dco_Config_16MHz(void);                //DCO频率配置为16MHZ
void Dco_Config_24MHz(void);  
void Software_Trim(u8 MCLK_FREQ_MHZ);       //软件校准时钟频率函数
void Clock_SwitchToXT1_24p576MHz(void);         //时钟来源为外接无源晶振，不需要软件校准
// == 使用外部24.576MHz的晶振 ==
void Out_clock_Init(void);

/********** 延时函数默认1MHz下 *************/
// === 若主时钟频率改变，只需改变Delay_us()的延时数值即可 ====
void Delay_us(u32 us);
void Delay_ms(u16 ms);
void Delay_s (u16 s);

/********* FR2355所有IO初始化 *************/
void GPIO_Init(void);

#endif
