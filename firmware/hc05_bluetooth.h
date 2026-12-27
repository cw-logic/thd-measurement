#ifndef __HC05_BULETOOTH_H
#define __HC05_BULETOOTH_H

#include "basic_function.h"

//---------------- 蓝牙协议常量 ----------------
#define FRAME_HEAD0        0xAAu    // 帧头第1字节
#define FRAME_HEAD1        0x55u    // 帧头第2字节
#define FRAME_TYPE_RESULT  0x01u    // 帧类型: 测量结果帧
#define FRAME_TYPE_WAVE    0x02u    // 帧类型: 波形数据帧
#define HARMONIC_COUNT     5u       // 上传的谐波幅度个数(U1~U5)
#define RESULT_PAYLOAD_LEN ((2u + HARMONIC_COUNT) * 4u)  // 结果帧数据长度: 7个float = 28字节
#define CLEAR_WAVE_POINTS  16u      // 清屏时发送的零波形点数(足够画一条直线)

void Uart_SendByte(uint8_t byteData);
void Bt_SendFrameHead(uint8_t frameType, uint16_t payloadLen);
uint8_t Bt_SendUint16(uint16_t value, uint8_t checkSum);
uint8_t Bt_SendFloat(float value, uint8_t checkSum);
void Bt_SendResult(float freqHz, float thdPercent,
                          const float harmonicAmp[HARMONIC_COUNT]);
void Bt_SendWave(uint16_t *adcSamples, uint16_t pointCount);
void Bt_SendClear(void);



#endif 
