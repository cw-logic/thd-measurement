#include "hc05_bluetooth.h"

//============================================================================
//  函数名 : Uart_SendByte
//  功能   : 串口阻塞发送1个字节
//  传参   : byteData —— 要发送的字节
//  返回值 : 无
//============================================================================
void Uart_SendByte(uint8_t byteData)
{
    while (!(UCA0IFG & UCTXIFG));    // 等待发送缓冲区空
    UCA0TXBUF = byteData;
}

//============================================================================
//  函数名 : Bt_SendFrameHead
//  功能   : 发送一帧的帧头部分: AA 55 | 类型 | 长度(2B小端)
//  传参   : frameType  —— 帧类型(FRAME_TYPE_RESULT / FRAME_TYPE_WAVE)
//           payloadLen —— 数据段总长度(字节数)
//  返回值 : 无
//  说明   : 校验和只对"数据段"累加, 帧头不参与校验, 调用方从0开始累加即可
//============================================================================
void Bt_SendFrameHead(uint8_t frameType, uint16_t payloadLen)
{
    Uart_SendByte(FRAME_HEAD0);
    Uart_SendByte(FRAME_HEAD1);
    Uart_SendByte(frameType);
    Uart_SendByte((uint8_t)(payloadLen & 0xFF)); // 长度低字节
    Uart_SendByte((uint8_t)(payloadLen >> 8));   // 长度高字节
}

//============================================================================
//  函数名 : Bt_SendUint16
//  功能   : 按小端顺序发送1个uint16数据, 并累加校验和
//  传参   : value    —— 要发送的16位数据
//           checkSum —— 当前校验和累加值
//  返回值 : 累加本次2个字节后的新校验和
//============================================================================
uint8_t Bt_SendUint16(uint16_t value, uint8_t checkSum)
{
    uint8_t lowByte  = (uint8_t)(value & 0xFF);
    uint8_t highByte = (uint8_t)(value >> 8);

    Uart_SendByte(lowByte);   checkSum += lowByte;
    Uart_SendByte(highByte);  checkSum += highByte;
    return checkSum;
}

//============================================================================
//  函数名 : Bt_SendFloat
//  功能   : 按小端顺序发送1个float(4字节), 并累加校验和
//  传参   : value    —— 要发送的浮点数
//           checkSum —— 当前校验和累加值
//  返回值 : 累加本次4个字节后的新校验和
//  说明   : MSP430(CCS编译器)的float是32位IEEE754小端格式, memcpy取字节即可
//============================================================================
uint8_t Bt_SendFloat(float value, uint8_t checkSum)
{
    uint8_t floatBytes[4];
    uint8_t i;

    memcpy(floatBytes, &value, 4);
    for (i = 0; i < 4; i++) {
        Uart_SendByte(floatBytes[i]);
        checkSum += floatBytes[i];
    }
    return checkSum;
}

//============================================================================
//  函数名 : Bt_SendResult
//  功能   : 发送测量结果帧(类型0x01), 流式发送, 不占用发送缓冲区
//  传参   : freqHz      —— 基波频率, 单位Hz
//           thdPercent  —— 总谐波失真度, 单位%, 如23.5表示23.5%
//           harmonicAmp —— U1~U5归一化谐波幅度数组(U1=1.0), 共5个元素;
//                          传NULL表示U1~U5全部按0.0发送(用于清屏)
//  返回值 : 无
//============================================================================
void Bt_SendResult(float freqHz, float thdPercent,
                          const float harmonicAmp[HARMONIC_COUNT])
{
    uint8_t checkSum = 0;
    uint8_t i;

    Bt_SendFrameHead(FRAME_TYPE_RESULT, RESULT_PAYLOAD_LEN);
    checkSum = Bt_SendFloat(freqHz,     checkSum);
    checkSum = Bt_SendFloat(thdPercent, checkSum);
    for (i = 0; i < HARMONIC_COUNT; i++) {
        checkSum = Bt_SendFloat((harmonicAmp != 0) ? harmonicAmp[i] : 0.0f,
                                checkSum);
    }
    Uart_SendByte(checkSum);                     // 帧尾: 校验和
}

//============================================================================
//  函数名 : Bt_SendWave
//  功能   : 发送波形数据帧(类型0x02), 流式发送, 不需要额外大缓冲区
//  传参   : adcSamples —— ADC原始码值数组(0~4095);
//                         传NULL表示按全0发送(波形画成一条底线, 用于清屏)
//           pointCount —— 波形点数(建议64~256点, App会自动缩放绘图)
//  返回值 : 无
//============================================================================
void Bt_SendWave(uint16_t *adcSamples, uint16_t pointCount)
{
    uint16_t payloadLen = 2u + 2u * pointCount;  // 数据长度 = 点数字段2B + N*2B
    uint8_t  checkSum   = 0;
    uint16_t i;

    Bt_SendFrameHead(FRAME_TYPE_WAVE, payloadLen);
    checkSum = Bt_SendUint16(pointCount, checkSum);          // 点数N(小端)
    for (i = 0; i < pointCount; i++) {                       // N个uint16采样值
        checkSum = Bt_SendUint16((adcSamples != 0) ? adcSamples[i] : 0u,
                                 checkSum);
    }
    Uart_SendByte(checkSum);                     // 帧尾: 校验和
}

//============================================================================
//  函数名 : Bt_SendClear
//  功能   : "清屏": 把App显示的所有数值归零, 波形画成一条零线
//  传参   : 无
//  返回值 : 无
//  说明   : 直接给发送函数传NULL即可按0发送, 不需要定义全零数组(省52B栈空间);
//           如想让零线显示在屏幕中间, 可自行发送全2048的波形数据
//============================================================================
void Bt_SendClear(void)
{
    Bt_SendResult(0.0f, 0.0f, 0);        // 频率0, THD 0%, U1~U5全0
    Delay_ms(20);                        // 两帧之间留点间隔
    Bt_SendWave(0, CLEAR_WAVE_POINTS);   // 全0波形, 覆盖掉原来的波形
}



