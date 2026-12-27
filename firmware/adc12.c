#include"adc12.h"

// ==== 引脚标注 ====
// == P1.0 -- ADC采样通道
// == P2.2 -- 定时器时钟输入(使用外部晶振可选)

// === 定时器捕获的配置 ===
// == P2.4 -- 内部比较器V+
// == P2.5 -- 内部比较器V-
// == P5.2 -- 捕获定时器的时钟输入（可选）

/*************  ADC初始化配置 ******************/
void ADC_Init(void)
{
    // === 停止并关闭ADC ===
    ADCCTL0 &=~(ADCON|ADCENC);
    ADCCTL0|=ADCMSC_0|ADCSHT_1;      //单次采样模式|8个ADCCLK采样时间
    ADCCTL1|=ADCCONSEQ_2|ADCSSEL_3|ADCDIV_3|ADCSHP_1|ADCSHS_2;    //单通道重复|SMCLK|4分频（6.144MHz）|定时器触发|TimerB1.1触发
    ADCCTL2=ADCRES_2|ADCDF_0;                  //12位ADC|无符号二进制
    ADCMCTL0|=ADCINCH_0;    //P1.0作为ADC采样通道
    P1SEL0|=BIT0;
    P1SEL1|=BIT0;
    // === 配置内部基准电压为2.5V === 
    PMMCTL0_H = PMMPW_H;                                // Unlock the PMM registers
    PMMCTL2 |= INTREFEN | REFVSEL_2;                    // Enable internal 2.5V reference
    ADCMCTL0|=ADCSREF_1;    //选择内部基准电压
    ADCIFG&=~ADCIFG0;       //清除中断标志位
    ADCIE|=ADCIE0_1;        //开启ADC中断
    __delay_cycles(400);                                // Delay for reference settling
    ADCCTL0|=ADCON;
    __delay_cycles(5000);
}

/*************  定时器1配置触发ADC采样 ******************/
void TimerB1_Init(void)
{
    TB1CTL=TBSSEL__SMCLK|TBCLR|MC__UP;
    // （可选）使用外部晶振作为定时器时钟
    // P2DIR&=~BIT2;
    // P2SEL0|=BIT2;
    // P2SEL1&=~BIT2;
    /****** 20.48kHz采样率 ******/
    // TB1CCR0=1199;
    // TB1CCR1=199;
    /****** 204.8kHz采样率 ******/
    TB1CCR0=119;
    TB1CCR1=60;
    /****** 2.048MHz采样率 ******/
    // TB1CCR0=383;
    // TB1CCR1=6;
    TB1CCTL1=CLLD_1|OUTMOD_3;
}

/*************  比较器将输入信号转为LVTTL电平（为捕获） ******************/
void eCOMP_Init(void)
{
    CP1CTL0|=CPNSEL_1|CPPSEL_0;
    CP1CTL0|=CPNEN_1|CPPEN_1;
    //V+>V-输出高|高功耗模式|打开比较器|迟滞电压30mV|数字滤波开启|中断
    CP1CTL1|=CPINV_0|CPMSEL_0|CPEN_1|CPHSEL_3|CPFLT_1|CPIES_1;
    //V+ -->P2.5 ,V- -->P2.4
    P2SEL0|=BIT4|BIT5;
    P2SEL1|=BIT4|BIT5;
}

/*************  定时器2配置测频 ******************/
void TimerB2_Init(void)
{
    TB2CTL=MC_2|TBSSEL__SMCLK|TBCLR;
    // P5DIR&=~BIT2;
    // P5SEL0|=BIT2;
    // P5SEL1&=~BIT2;
    TB2CCTL1=CAP_1|SCS_1|CM_1|CCIS_1;
    // TB2CCTL1&=~CCIFG;
    // TB2CCTL1|=CCIE;     //开启捕获中断
    // TB2CTL&=~TBIFG;
    // TB2CTL|=TBIE;       //开启定时器溢出中断
}

// ==== 说明：复制到主函数
// static void ADC_Sample_Start(void)
// {
//     volatile uint16_t discard;

//     ADCIE   &= ~ADCIE0;               /* 先关中断,防止重配期间ISR乱入   */
//     ADCCTL0 &= ~ADCENC;               /* 禁能转换(在途的会跟完当前转换)  */
//     while (ADCCTL1 & ADCBUSY) { ; }   /* 等在途转换彻底结束,消除重启竞态 */
//     discard = ADCMEM0;                /* 丢弃残留数据(读MEM0同时清IFG0)   */
//     (void)discard;

//     s_sample_index = 0;
//     s_sample_done  = 0;
//     ADCIFG &= ~ADCIFG0;               /* 双保险:清残留中断标志           */
//     ADCIE  |=  ADCIE0;                /* 开ADC中断                       */
//     ADCCTL0 |= ADCENC;                /* 使能转换,等下一个定时器触发沿   */
// }


