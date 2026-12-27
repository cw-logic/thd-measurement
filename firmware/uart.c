#include"uart.h"

// ====== 串口 UART(引脚标注：P1.6/P1.7) =======
void UART_Init(void)
{
    P1SEL0 |= BIT6 | BIT7;                    // set 2-UART pin as second function
    // Configure UART
    UCA0CTLW0 |= UCSWRST;
    UCA0CTLW0 |= UCSSEL__SMCLK;

    // 波特率配置: SMCLK=24.576MHz, Baud=9600, 使用OS16
    // BR = 24576000 / (9600 * 16) = 160
    UCA0BR0 = 0xA0;  // 160 的低字节
    UCA0BR1 = 0x00;  // 160 的高字节
    UCA0MCTLW = 0x0000 | UCOS16; // OS16使能，UCBRF和UCBRS为0

    UCA0CTLW0 &= ~UCSWRST;                    // Initialize eUSCI
    UCA0IE |= UCRXIE;                         // Enable USCI_A0 RX
}
void UART_Send_BytesData(const char *str, uint16_t len)
{
    if (len == 0 || str == NULL) return;

    uint16_t i = 0;
    for (i = 0; i < len; i++) 
    {
        while (!(UCA0IFG & UCTXIFG));
        UCA0TXBUF = str[i];
    }
}

// === 外设 -- TJC串口屏 ===
void UART_SendChar(char c)
{
    while (!(UCA0IFG & UCTXIFG));       //死等发送缓冲空标志 UCTXIFG 变 1
    UCA0TXBUF = c;
}
void UART_SendString(const char *str)
{
    while (*str)
        UART_SendChar(*str++);   // 注意解引用，
}
void HMI_SendCmd(const char *cmd)
{
    UART_SendString(cmd);
    UART_SendChar(0xFF);
    UART_SendChar(0xFF);
    UART_SendChar(0xFF);
}
//===========一个发文本，一个发数据=================
void HMI_SetTxt(const char *obj, const char *txt)//示例输入（"t2"，"学习中..."）
{
    char buf[64];
    sprintf(buf, "%s.txt=\"%s\"", obj, txt);
    HMI_SendCmd(buf);
}
void HMI_SetVal(const char *obj, int32_t val)//示例输入（"x1"，2）注意，因为幅度有三个小数点，所以2对应0.0002，同理5对应0.0005
{
    char buf[32];
    sprintf(buf, "%s.val=%ld", obj, (long)val);
    HMI_SendCmd(buf);
}


