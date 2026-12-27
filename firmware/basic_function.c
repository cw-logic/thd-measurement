#include"basic_function.h"

/************** 系统时钟配置 ******************/
void Dco_Config_1MHz(void)
{
    __bis_SR_register(SCG0);                              /* 先关闭FLL */
    CSCTL3|=SELREF__REFOCLK;                              /* 晶体时钟源选择为REFOCLK */
    CSCTL1 = DCOFTRIMEN_1 | DCOFTRIM_4 | DCORSEL_1;       /* 频率范围为1MHZ，使能频率微调 */
    CSCTL2 =FLLD_0+60;
    __delay_cycles(3);
    __bic_SR_register(SCG0);
    Software_Trim(2);
    CSCTL4 =SELMS__DCOCLKDIV|SELA__REFOCLK;              /* 设置MCLK、SMCLK来源为DCOCLK,ACLK来源为REFOCLK */
    CSCTL5 = DIVM_1|DIVS_1;
}

void Dco_Config_2MHz(void)
{
    __bis_SR_register(SCG0);                              /* 先关闭FLL */
    CSCTL3|=SELREF__REFOCLK;                              /* 晶体时钟源选择为REFOCLK */
    CSCTL1 = DCOFTRIMEN_1 | DCOFTRIM_4 | DCORSEL_1;       /* 频率范围为2MHZ，使能频率微调 */
    CSCTL2 =FLLD_0+60;
    __delay_cycles(3);
    __bic_SR_register(SCG0);
    Software_Trim(2);
    CSCTL4 =SELMS__DCOCLKDIV|SELA__REFOCLK;              /* 设置MCLK、SMCLK来源为DCOCLK,ACLK来源为REFOCLK */
}

void Dco_Config_4MHz(void)
{
    __bis_SR_register(SCG0);                             /* 先关闭FLL */
    CSCTL3|=SELREF__REFOCLK;                             /* 晶体时钟源选择为REFOCLK */
    CSCTL1 = DCOFTRIMEN_1 | DCOFTRIM_4 | DCORSEL_2;      /* 频率范围为4MHZ，使能频率微调 */
    CSCTL2 =FLLD_0+121;
    __delay_cycles(3);
    __bic_SR_register(SCG0);
    Software_Trim(4);
    CSCTL4 =SELMS__DCOCLKDIV|SELA__REFOCLK;              /* 设置MCLK、SMCLK来源为DCOCLK,ACLK来源为REFOCLK */
}

void Dco_Config_8MHz(void)
{
    __bis_SR_register(SCG0);                              /* 先关闭FLL */
    CSCTL3|=SELREF__REFOCLK;                              /* 晶体时钟源选择为REFOCLK */
    CSCTL1 = DCOFTRIMEN_1 | DCOFTRIM_5 | DCORSEL_3;       /* 频率范围为8MHZ，使能频率微调 */
    CSCTL2 =FLLD_0+243;
    __delay_cycles(3);
    __bic_SR_register(SCG0);
    Software_Trim(8);
    CSCTL4 =SELMS__DCOCLKDIV|SELA__REFOCLK;              /* 设置MCLK、SMCLK来源为DCOCLK,ACLK来源为REFOCLK */
}

void Dco_Config_16MHz(void)
{
    __bis_SR_register(SCG0);                              /* 先关闭FLL */
    FRCTL0 = FRCTLPW | NWAITS_1;
    CSCTL3|=SELREF__REFOCLK;                              /* 晶体时钟源选择为REFOCLK */
    CSCTL1 = DCOFTRIMEN_1 | DCOFTRIM_6 | DCORSEL_5;       /* 频率范围为8MHZ，使能频率微调 */
    CSCTL2 =FLLD_0+488;
    __delay_cycles(3);
    __bic_SR_register(SCG0);
    Software_Trim(16);
    CSCTL4 =SELMS__DCOCLKDIV|SELA__REFOCLK;              /* 设置MCLK、SMCLK来源为DCOCLK,ACLK来源为REFOCLK */
}

void Dco_Config_24MHz(void)
{
    __bis_SR_register(SCG0);                              /* 先关闭FLL */
    FRCTL0 = FRCTLPW | NWAITS_2;
    CSCTL3|=SELREF__REFOCLK;                              /* 晶体时钟源选择为REFOCLK */
    CSCTL1 = DCOFTRIMEN_1 | DCOFTRIM_7 | DCORSEL_7;       /* 频率范围为8MHZ，使能频率微调 */
    CSCTL2 =FLLD_0+731;
    __delay_cycles(3);
    __bic_SR_register(SCG0);
    Software_Trim(24);
    CSCTL4 =SELMS__DCOCLKDIV|SELA__REFOCLK;              /* 设置MCLK、SMCLK来源为DCOCLK,ACLK来源为REFOCLK */
}

void Clock_SwitchToXT1_24p576MHz(void)
{
    FRCTL0 = FRCTLPW | NWAITS_2;                    // Configure two FRAM waitstate as required by the device datasheet for MCLK
    P2SEL1|=(BIT6|BIT7);
    P2SEL0&=~(BIT6|BIT7);
    // === 等待外部晶振起振并稳定 ====
    do {
        CSCTL7&=~(XT1OFFG | DCOFFG);             //清除时钟系统的故障标志位
        SFRIFG1&=~OFIFG;                          //清除系统中断标志寄存器中的振荡器故障标志  
        __delay_cycles(20000); 
    }while(SFRIFG1&OFIFG);
    __bis_SR_register(SCG0);
    CSCTL3|=SELREF__XT1CLK;
    CSCTL0 = 0;                                  // clear DCO and MOD registers
    CSCTL1 |= DCORSEL_7;                         // Set DCO = 24MHz
    CSCTL2 = FLLD_0+749;                              //DCOCLK的时钟配置与XT1CLK同步
    __delay_cycles(3);  
    __bic_SR_register(SCG0);
    while(CSCTL7 & (FLLUNLOCK0 | FLLUNLOCK1));   // FLL locked
    CSCTL4 = SELMS__DCOCLKDIV|SELA__XT1CLK;
    CSCTL5 = DIVM__1 | DIVS__1;  
}

// == 使用外部24.576MHz的晶振 ==
void Out_clock_Init(void)
{
    FRCTL0 = FRCTLPW | NWAITS_2;
    PM5CTL0 &= ~LOCKLPM5;                              //解除IO口高组态
    // 配置P2.6和P2.7为晶振引脚
    P2SEL0 &= ~(BIT6 | BIT7);
    P2SEL1 |= BIT6 | BIT7;                       // P2.6(XOUT), P2.7(XIN)
    // - XT1DRIVE = 11b (最高驱动强度)
    // - XTS = 1 (高频模式)
    // - XT1BYPASS = 0 (晶体模式，非旁路)
    // - XT1HFFREQ = 11b (16-24MHz范围)
    // - XT1AGCOFF = 0 (AGC开启)
    // - XT1AUTOOFF = 0 (XT1自动关闭禁用，保持开启)
    CSCTL6 &= ~(XT1DRIVE | XTS | XT1HFFREQ | XT1BYPASS | XT1AGCOFF | XT1AUTOOFF);
    CSCTL6 |= (XT1DRIVE_3 | XTS | XT1HFFREQ_3);
    do
    {
        CSCTL7 &= ~(XT1OFFG | DCOFFG);           // Clear XT1 and DCO fault flag
        SFRIFG1 &= ~OFIFG;
    } while (SFRIFG1 & OFIFG);                   // Test oscillator fault flag
    __delay_cycles(10000);
    CSCTL4 |= SELMS_2;//选择外部高频时钟为MCLK时钟源,将ACLK时钟源转移到REFO上（ACLK在XT1上接收到最高频率为40khz）
    CSCTL5 &= ~DIVM_7;//MCLK不分频
    CSCTL5 &= ~DIVS_3;//SMCLK不分频
}

void Software_Trim(u8 MCLK_FREQ_MHZ)
{
    unsigned int oldDcoTap = 0xffff;
    unsigned int newDcoTap = 0xffff;
    unsigned int newDcoDelta = 0xffff;
    unsigned int bestDcoDelta = 0xffff;
    unsigned int csCtl0Copy = 0;
    unsigned int csCtl1Copy = 0;
    unsigned int csCtl0Read = 0;
    unsigned int csCtl1Read = 0;
    unsigned int dcoFreqTrim = 3;
    unsigned char endLoop = 0;
    unsigned int StableTime=3000 * MCLK_FREQ_MHZ;

    do
    {
        CSCTL0 = 0x100;                         // DCO Tap = 256
        do
        {
            CSCTL7 &= ~DCOFFG;                  // Clear DCO fault flag
        }while (CSCTL7 & DCOFFG);               // Test DCO fault flag

        Delay_us(StableTime);// Wait FLL lock status (FLLUNLOCK) to be stable
                                                           // Suggest to wait 24 cycles of divided FLL reference clock
        while((CSCTL7 & (FLLUNLOCK0 | FLLUNLOCK1)) && ((CSCTL7 & DCOFFG) == 0));

        csCtl0Read = CSCTL0;                   // Read CSCTL0
        csCtl1Read = CSCTL1;                   // Read CSCTL1

        oldDcoTap = newDcoTap;                 // Record DCOTAP value of last time
        newDcoTap = csCtl0Read & 0x01ff;       // Get DCOTAP value of this time
        dcoFreqTrim = (csCtl1Read & 0x0070)>>4;// Get DCOFTRIM value

        if(newDcoTap < 256)                    // DCOTAP < 256
        {
            newDcoDelta = 256 - newDcoTap;     // Delta value between DCPTAP and 256
            if((oldDcoTap != 0xffff) && (oldDcoTap >= 256)) // DCOTAP cross 256
                endLoop = 1;                   // Stop while loop
            else
            {
                dcoFreqTrim--;
                CSCTL1 = (csCtl1Read & (~DCOFTRIM)) | (dcoFreqTrim<<4);
            }
        }
        else                                   // DCOTAP >= 256
        {
            newDcoDelta = newDcoTap - 256;     // Delta value between DCPTAP and 256
            if(oldDcoTap < 256)                // DCOTAP cross 256
                endLoop = 1;                   // Stop while loop
            else
            {
                dcoFreqTrim++;
                CSCTL1 = (csCtl1Read & (~DCOFTRIM)) | (dcoFreqTrim<<4);
            }
        }

        if(newDcoDelta < bestDcoDelta)         // Record DCOTAP closest to 256
        {
            csCtl0Copy = csCtl0Read;
            csCtl1Copy = csCtl1Read;
            bestDcoDelta = newDcoDelta;
        }

    }while(endLoop == 0);                      // Poll until endLoop == 1

    CSCTL0 = csCtl0Copy;                       // Reload locked DCOTAP
    CSCTL1 = csCtl1Copy;                       // Reload locked DCOFTRIM
    while(CSCTL7 & (FLLUNLOCK0 | FLLUNLOCK1)); // Poll until FLL is locked
}
/******************************************/

/********** 延时函数默认1MHz下 *************/
// === 若主时钟频率改变，只需改变Delay_us()的延时数值即可 ====
void Delay_us(u32 us)
{
    u32 i=0;
    for(i=0;i<us;i++)
    {
        __delay_cycles(24);
    }
}

void Delay_ms(u16 ms)
{
    u16 i=0;
    for(i=0;i<ms;i++)
    {
        Delay_us(1000);
    }
}

void Delay_s(u16 s)
{
    u16 i=0;
    for(i=0;i<s;i++)
    {
        Delay_ms(1000);
    }
}
/**************************************/

/********* FR2355所有IO初始化 *************/
void GPIO_Init(void)
{
    __disable_interrupt();
    
    P1DIR = 0xFF;           // 全部设为输出（根据需要调整）
    P1OUT = 0x00;           // 输出低电平
    P1REN = 0xFF;           // 启用所有内部电阻
    P1IES = 0x00;           // 中断沿选择
    P1IE = 0x00;            // 禁用所有中断
    
    // P2口配置
    P2DIR = 0xFF;
    P2OUT = 0x00;
    P2REN = 0xFF;
    P2IES = 0x00;
    P2IE = 0x00;
    
    // P3口配置
    P3DIR = 0xFF;
    P3OUT = 0x00;
    P3REN = 0xFF;

    // P4口配置
    P4DIR = 0xFF;
    P4OUT = 0x00;
    P4REN = 0xFF;

    // P5口配置
    P5DIR = 0xFF;
    P5OUT = 0x00;
    P5REN = 0xFF;
    
    // P6口配置
    P6DIR = 0xFF;
    P6OUT = 0x00;
    P6REN = 0xFF;
}
