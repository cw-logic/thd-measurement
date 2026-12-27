#include "basic_function.h"
#include "freq_meter.h"
#include "adc12.h"
#include "DFT.h"
#include "hc05_bluetooth.h"
#include "uart.h"

// ==== Sinla_In -- P1.0
// ==== eCOM_V+  -- P2.5
// ==== eCOM_V-  -- P2.4
// ==== 继电器   -- P4.1
// ==== TXD      -- P1.7
// ==== RXD      -- P1.6

/************* 常量声明区 ***************/
#define SAMPLES           1024            //ADC的采样点数
#define OFFSET            2048
#define CHECK_TIME        2               //检测时间间隔
#define FUND_MIN_VALUE    4.0e18f         //基波的最小幅度值，小于则THD测量无效
#define HARMONIC_NUM      5
#define FRAME_H0          0xAA            //蓝牙协议帧
#define FRAME_H1          0x55
#define TYPE_RESULT       0x01            // 测量结果帧
#define TYPE_WAVE         0x02            // 波形数据帧
#define TYPE_WAVE         0x02            // 波形数据帧
#define TH_DN_X2          524             // ×2档: pp<524 (160mV输入) → 升×10
#define TH_UP_X10         3277            // ×10档: pp>3277 (200mV输入) → 降×2
#define CLIP_HI           2030            // 削顶兜底
#define CLIP_LO           -2030
#define GAIN_X2           2               // 档位真实倍数,供幅值换算
#define GAIN_X10          10
#define ONE_CYCLE_POINTS  128u            //等效采样等效的一个周期点数

/************* 变量声明区 ***************/
// ==== ADC 采样
#pragma DATA_SECTION(s_sample_buf, "my_data")   
static int16_t s_sample_buf[SAMPLES];
static volatile uint16_t s_sample_index = 0;    
static volatile uint8_t  s_sample_done  = 0;    
static volatile uint8_t s_sample_start = 0;
// ==== 等精度测频
static uint8_t freq_meter_start_flag = 1;

// ==== DFT计算
static float dft_freq = 1000.0f;    //默认1kHz频点
static uint8_t dft_calcu_flag = 0;
DftComplex_t fund_harmonic;         //基波
DftComplex_t second_harmonic;       //二次谐波
DftComplex_t third_harmonic;        //三次谐波
DftComplex_t fourth_harmonic;       //四次谐波
DftComplex_t fifth_harmonic;         //五次谐波
static uint32_t dft_fs = 204800UL;   //DFT当前的采样率
// ==== 自动检测 
static volatile uint8_t check_start_flag = 0;

// ==== THD值计算
static uint8_t thd_calcu_flag = 0;
static float THD_value = 0.0f;
static uint8_t thd_value_valid_flag = 0;

// ==== 幅度归一化
static float normalized_amplitude[HARMONIC_NUM];

// ==== 频谱混叠检测
static uint16_t ADC_timer_set_value = 120;

// ==== 继电器切换(小信号放大)
static uint8_t relay_switch_flag = 0;
static uint8_t mode_gain = 0;           // 0=×2(默认NC), 1=×10(NO)
static uint8_t gain = GAIN_X2;          // 初值与默认×2档对齐

// ==== 随机等效采样
#pragma DATA_SECTION(equal_sample_buf, "my_data")   
static uint16_t equal_sample_buf[ONE_CYCLE_POINTS];


/************* 函数声明区 ***************/
void ADC_Sample_Start(void);
void Timer_For_Auto_Measure(void);
void Harmonic_Calcu_Params(void);
void THD_Calculate(void);
void Normalized_Calc_Amplitude(void);
float FoldFreq(float f, float fs);
bool CheckNoCollision(float f0, float fs);
uint16_t Sampler_FindDivider(float f0);
void Sampler_SetDivider(uint16_t div);
void Range_Check(int16_t *buf, uint16_t n);
void Equivalent_Sampling_ReconWave(int16_t *sample_buf, uint16_t sample_cnt,uint32_t phaseStep, uint16_t *target_buf);

void main(void)
{
    WDTCTL=WDTHOLD|WDTPW;
    GPIO_Init();
    PM5CTL0 &= ~LOCKLPM5;
    // Out_clock_Init();     //系统时钟配置为外部24.576MHz
    Clock_SwitchToXT1_24p576MHz();
    eCOMP_Init();                       //比较器
    FreqMeter_Init();                   //等精度测频
    ADC_Init();                         //ADC采样
    TimerB1_Init();
    MPY32_Init();                       //DFT
    Timer_For_Auto_Measure();           //自动检测
    UART_Init();                        //蓝牙
    P4DIR|=BIT1;                        //继电器
    P4OUT&=~BIT1;
    __bis_SR_register(GIE);

    while(1)
    {
        if(freq_meter_start_flag)
        {
            freq_meter_start_flag = 0;
            FreqMeter_Start();
        }
        if(FreqMeter_IsDone())
        {
            dft_freq = FreqMeter_ReadFreqHz();
            if(dft_freq>0.0f)   
            {
                uint16_t last_ADC_timer_set_value = ADC_timer_set_value;
                ADC_timer_set_value=Sampler_FindDivider(dft_freq);
                if(ADC_timer_set_value != last_ADC_timer_set_value)
                {
                    Sampler_SetDivider(ADC_timer_set_value);        //若发生频谱混叠，重新配置ADC采样的设定值
                }
                s_sample_start = 1;
            }else{
                freq_meter_start_flag = 1;      //重新开始测频
            }
        }
        if(s_sample_start)
        {
            s_sample_start = 0;
            ADC_Sample_Start();          //开启一次采样
        }
        if(s_sample_done)
        {
            s_sample_done = 0;
            Range_Check(s_sample_buf,SAMPLES);
            if(relay_switch_flag)       //如果继电器切换就重新采样数据，本次采集作废
            {
                relay_switch_flag = 0;
                s_sample_start = 1;
            }else{
                dft_calcu_flag = 1;
            }
        }
        if(dft_calcu_flag)
        {
            dft_calcu_flag = 0;
            Accu_Remove_DC(s_sample_buf);                 //精确去直流偏置
            Equivalent_Sampling_ReconWave(s_sample_buf,SAMPLES,DFT_GetPhaseStep(dft_freq,dft_fs),equal_sample_buf);
            DFT_ApplyHannWindow(s_sample_buf,SAMPLES);  //加汉宁窗
            Harmonic_Calcu_Params();                                    //谐波计算参数得到实部虚部
            thd_calcu_flag = 1;
        }
        
        if(thd_calcu_flag)
        {
            thd_calcu_flag = 0;
            THD_Calculate();                                            //THD值计算
            if(thd_value_valid_flag)
            {
                //TODO:发送THD有效数据显示
                Normalized_Calc_Amplitude();                                //归一化幅度
                Bt_SendResult(dft_freq,THD_value,normalized_amplitude);     //THD参数
                Bt_SendWave(equal_sample_buf,ONE_CYCLE_POINTS);                     //一个周期内的波形
            }else {
                //TODO:发送THD无效指令
                Bt_SendClear();     //界面清屏
            }
            
        }

        if(check_start_flag)
        {
            check_start_flag = 0;
            freq_meter_start_flag = 1;
        }
    }

}

// ==== 等精度测频 ====
#pragma vector = TIMER2_B1_VECTOR
__interrupt void Timer2_B1_ISR(void)
{
    FreqMeter_ISR_Handler();   
}

// ==== ADC中断 ====
#pragma vector = ADC_VECTOR
__interrupt void ADC_ISR(void)
{
    switch (ADCIV)
    {
        case ADCIV__ADCIFG0:
            if (s_sample_index < SAMPLES)   /* 越界保护:残留触发不写爆缓冲 */
            {
                s_sample_buf[s_sample_index++] = (int16_t)ADCMEM0 - OFFSET;
            }
            if (s_sample_index >= SAMPLES)
            {
                s_sample_done = 1;
                ADCCTL0 &= ~ADCENC;       /* 停止转换 */
                ADCIE   &= ~ADCIE0;       /* 关ADC中断,主循环处理完再重启 */
            }
            break;
        default:
            break;
    }
}

// ===== 定时计数中断 ====
#pragma vector = TIMER0_B0_VECTOR
__interrupt void Timer_B0_ISR(void)
{
    static uint8_t time_cnt = 0;
    time_cnt++;
    if(time_cnt >= CHECK_TIME)
    {
        time_cnt = 0;
        check_start_flag = 1;
    }
}

/************* 函数定义 *****************/
void ADC_Sample_Start(void)
{
    volatile uint16_t discard;

    ADCIE   &= ~ADCIE0;               /* 先关中断,防止重配期间ISR乱入   */
    ADCCTL0 &= ~ADCENC;               /* 禁能转换(在途的会跟完当前转换)  */
    while (ADCCTL1 & ADCBUSY) { ; }   /* 等在途转换彻底结束,消除重启竞态 */
    discard = ADCMEM0;                /* 丢弃残留数据(读MEM0同时清IFG0)   */
    (void)discard;

    s_sample_index = 0;
    s_sample_done  = 0;
    ADCIFG &= ~ADCIFG0;               /* 双保险:清残留中断标志           */
    ADCIE  |=  ADCIE0;                /* 开ADC中断                       */
    ADCCTL0 |= ADCENC;                /* 使能转换,等下一个定时器触发沿   */
}

void Timer_For_Auto_Measure(void)
{
    TB0CCR0  = 32768u - 1u;                 /* 32768 个 ACLK = 1.000 s   */
    TB0CCTL0 = CCIE;                        /* CCR0 比较中断             */
    TB0CTL   = TBSSEL__ACLK | MC__UP | TBCLR;    
}

void Harmonic_Calcu_Params(void)
{
    /****** 五次谐波的实部虚部计算 *******/
    fund_harmonic.re=DFT_CorrSum(s_sample_buf,SAMPLES,DFT_GetPhaseStep(dft_freq,dft_fs),DFT_COS_OFFSET);          //实部
    fund_harmonic.im=DFT_CorrSum(s_sample_buf,SAMPLES,DFT_GetPhaseStep(dft_freq,dft_fs),DFT_SIN_OFFSET);          //虚部 
    second_harmonic.re=DFT_CorrSum(s_sample_buf,SAMPLES,DFT_GetPhaseStep(dft_freq*2,dft_fs),DFT_COS_OFFSET);      //实部
    second_harmonic.im=DFT_CorrSum(s_sample_buf,SAMPLES,DFT_GetPhaseStep(dft_freq*2,dft_fs),DFT_SIN_OFFSET);      //虚部
    third_harmonic.re=DFT_CorrSum(s_sample_buf,SAMPLES,DFT_GetPhaseStep(dft_freq*3,dft_fs),DFT_COS_OFFSET);       //实部
    third_harmonic.im=DFT_CorrSum(s_sample_buf,SAMPLES,DFT_GetPhaseStep(dft_freq*3,dft_fs),DFT_SIN_OFFSET);       //虚部 
    fourth_harmonic.re=DFT_CorrSum(s_sample_buf,SAMPLES,DFT_GetPhaseStep(dft_freq*4,dft_fs),DFT_COS_OFFSET);      //实部
    fourth_harmonic.im=DFT_CorrSum(s_sample_buf,SAMPLES,DFT_GetPhaseStep(dft_freq*4,dft_fs),DFT_SIN_OFFSET);      //虚部  
    fifth_harmonic.re=DFT_CorrSum(s_sample_buf,SAMPLES,DFT_GetPhaseStep(dft_freq*5,dft_fs),DFT_COS_OFFSET);       //实部
    fifth_harmonic.im=DFT_CorrSum(s_sample_buf,SAMPLES,DFT_GetPhaseStep(dft_freq*5,dft_fs),DFT_SIN_OFFSET);       //虚部  
}

void THD_Calculate(void)
{
    float fund = (float)fund_harmonic.re*(float)fund_harmonic.re+(float)fund_harmonic.im*(float)fund_harmonic.im;
    float harmonic = (float)second_harmonic.re*(float)second_harmonic.re+(float)second_harmonic.im*(float)second_harmonic.im
                    +(float)third_harmonic.re*(float)third_harmonic.re+(float)third_harmonic.im*(float)third_harmonic.im
                    +(float)fourth_harmonic.re*(float)fourth_harmonic.re+(float)fourth_harmonic.im*(float)fourth_harmonic.im
                    +(float)fifth_harmonic.re*(float)fifth_harmonic.re+(float)fifth_harmonic.im*(float)fifth_harmonic.im;
    if(fund <= FUND_MIN_VALUE)
    {
        thd_value_valid_flag = 0;
        return;
    }else{
        thd_value_valid_flag = 1;
        THD_value = sqrtf(harmonic/fund)*100.0f;
    }
}

void Normalized_Calc_Amplitude(void)
{
    DFT_TransAmplitude(&fund_harmonic,&normalized_amplitude[0]);
    DFT_TransAmplitude(&second_harmonic,&normalized_amplitude[1]);
    DFT_TransAmplitude(&third_harmonic,&normalized_amplitude[2]);
    DFT_TransAmplitude(&fourth_harmonic,&normalized_amplitude[3]);
    DFT_TransAmplitude(&fifth_harmonic,&normalized_amplitude[4]);
    normalized_amplitude[0]/=normalized_amplitude[0];
    normalized_amplitude[1]/=normalized_amplitude[0];
    normalized_amplitude[2]/=normalized_amplitude[0];
    normalized_amplitude[3]/=normalized_amplitude[0];
    normalized_amplitude[4]/=normalized_amplitude[0];
}

// ==== 频谱折叠到0 ~ fs/2
float FoldFreq(float f, float fs)
{
    float r = fmodf(f, fs);
    return (r > fs * 0.5f) ? (fs - r) : r;
}

// ==== 检验谱线是否发生碰撞
bool CheckNoCollision(float f0, float fs)
{
    const float GUARD = 5.0f * fs / 1024.0f;    /* ~5个bin 保护间隔 */
    float fk[5];
    uint8_t k = 0;
    uint8_t j = 0;
    for (k = 0; k < 5; k++) {
        fk[k] = FoldFreq((float)(k + 1) * f0, fs);
        if (fk[k] < GUARD || fk[k] > fs * 0.5f - GUARD) return false;
        for (j = 0; j < k; j++)
            if (fabsf(fk[k] - fk[j]) < GUARD) return false;
    }
    return true;
}

// ==== 找到合适的定时器分频值
uint16_t Sampler_FindDivider(float f0)
{
    uint16_t d = 0;
    for (d = 120u; d <= 150u; d++) {       /* 204.8k 往下扫到 ~164k */
        if (CheckNoCollision(f0, 24576000.0f / (float)d))
            return d;
    }
    return 120u;    /* 理论上扫这么宽必有解 */
}

void Sampler_SetDivider(uint16_t div)
{
    ADCCTL0 &= ~ADCENC;       
    TB1CTL|= MC__STOP;         
    TB1CCR0  = div - 1u;       
    TB1CCR1  = div / 2u;       
    TB1CTL  |= TBCLR;          
}

/*传入数组地址及数组元素个数*/
void Range_Check(int16_t *buf, uint16_t n)
{
    int16_t  vmax;               // 本段采样最大值
    int16_t  vmin;               // 本段采样最小值
    uint16_t pp;                 // 峰峰值(恒为正, 用无符号存放)
    uint16_t i;

    if (buf == 0 || n == 0) return;             // 空数组: 保持档位不动

    vmax = buf[0];                              // 用首元素初始化, 避免
    vmin = buf[0];                              // 有符号数的边界魔数
    for (i = 1; i < n; i++) {
        if (buf[i] > vmax) vmax = buf[i];
        if (buf[i] < vmin) vmin = buf[i];
    }
    // MSP430的int是16位, 先升到32位再相减, 防止极端数据下减法溢出
    pp = (uint16_t)((int32_t)vmax - (int32_t)vmin);

    if (mode_gain == 0) {                       // 当前x2档
        if (pp < TH_DN_X2) {                    // 信号太小 -> 切x10
            P4OUT |= BIT1;                      // 吸合继电器
            mode_gain = 1;
            gain = GAIN_X10;
            __delay_cycles(614400);             // 25ms等触点稳定
            relay_switch_flag = 1;
        }
    } else {                                    // 当前x10档
        if (pp > TH_UP_X10 ||
            vmax >= CLIP_HI || vmin <= CLIP_LO) // 信号太大或已削顶 -> 切x2
        {
            P4OUT &= ~BIT1;                     // 释放继电器
            mode_gain = 0;
            gain = GAIN_X2;
            __delay_cycles(614400);             // 25ms等触点稳定
            relay_switch_flag = 1;
        }
    }
}

// ===== 等效随机采样增大ADC采样率
void Equivalent_Sampling_ReconWave(int16_t *sample_buf, uint16_t sample_cnt,uint32_t phaseStep, uint16_t *target_buf)
{
    static int32_t s_acc[ONE_CYCLE_POINTS];        
    static uint8_t s_cnt[ONE_CYCLE_POINTS];        
    memset(s_acc, 0, sizeof(s_acc));
    memset(s_cnt, 0, sizeof(s_cnt));

    uint32_t phase = 0u;
    uint16_t n = 0u;
    uint16_t i = 0u;
    for (n = 0; n < sample_cnt; n++) {
        uint8_t bin = (uint8_t)(phase >> 25);       /* 高7位 -> 0-127 */
        s_acc[bin] += sample_buf[n];        //记录原始数据等效的采样值
        s_cnt[bin]++;                       //记录该等效的采样值总共的数据点数
        phase += phaseStep;
    }

    for (i = 0; i < ONE_CYCLE_POINTS; i++) {
        if (s_cnt[i]) {
            target_buf[i] =(uint16_t)((int16_t)(s_acc[i] / s_cnt[i])+OFFSET);           /* 同相位平均,顺带降噪，抬升到以2048为中线 */
        } else {
            target_buf[i] = target_buf[(i + ONE_CYCLE_POINTS - 1u) % ONE_CYCLE_POINTS];  /* 空格用邻点补 */
        }
    }
}
