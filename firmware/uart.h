#ifndef __UART_H
#define __UART_H

#include "basic_function.h"

// ====== 串口 UART(引脚标注：P1.6/P1.7) =======
void UART_Init(void);    //波特率：9600
void UART_Send_BytesData(const char *str, uint16_t len);     //串口发送数据

// === 外设 -- TJC串口屏 ===
void UART_SendChar(char c);
void UART_SendString(const char *str);
void HMI_SendCmd(const char *cmd);
void HMI_SetTxt(const char *obj, const char *txt);
void HMI_SetVal(const char *obj, int32_t val);


#endif
