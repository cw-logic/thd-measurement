#ifndef __DFT_H
#define __DFT_H

#include "basic_function.h"
#include "wave_table.h"

/*=============================== 常量与波表 ===============================*/
#define DFT_TAB_LEN     1024u                 /* 正弦表长度(2的幂,便于位与取模) */
#define DFT_TAB_MASK    (DFT_TAB_LEN - 1u)
#define DFT_COS_OFFSET  (DFT_TAB_LEN / 4u)    /* cos(x)=sin(x+90°) → 索引+256   */
#define DFT_SIN_OFFSET  0
#define DFT_MAC_BLOCK   8u                    /* 每8次MAC回收一次硬件累加器      */
/* 幅度缩放因子(输出为"峰值伏特"):
 *   SCALE = 2/(N*TAB_AMP) * (10V/65536)
 *   当前取值对应 N=1024, TAB_AMP=8000, AD7606 ±5V档
 *   改窗长/表幅度/量程必须重算!  (RMS值 = 峰值 × 0.7071) */
#define SCALE_FACTOR_AMP    3.6381e-11f
#define SCALE_FACTOR_AMP_APPLY_WINDOW   7.2762e-11f

//---------------- 周期提取相关常量 ----------------
#define CROSS_HYSTERESIS       40u   // 过零判断滞回窗(ADC码值), 抑制噪声误触发
                                     // 要求信号峰峰值 > 2倍此值, 噪声 < 此值
#define MIN_POINTS_PER_PERIOD  8u    // 有效周期的最少点数, 低于此视为检测失败

typedef struct {
    int64_t re;
    int64_t im;
} DftComplex_t;

typedef struct{
    float amp;
    float phase;
}DftAmPhase_t;

void MPY32_Init(void);
// ==== DFT运算 =====
int64_t DFT_CorrSum(int16_t        *pSamples,
                    uint16_t       sampleCount,
                    uint32_t       phaseStep,
                    uint16_t       phaseOffset);
// ==== 双通道分析 ====
void DFT_SingleBin(int16_t       *pVoltBuf,
                   int16_t       *pCurrBuf,
                   uint16_t       sampleCount,
                   uint32_t       phaseStep,
                   DftComplex_t  *pVz,
                   DftComplex_t  *pVi);

void DFT_TransAmpPhase(const DftComplex_t *pChannel,float *pAmplitude, float *pPhase);
void DFT_TransAmplitude(const DftComplex_t *pChannel,float *pAmplitude);        //得到幅度
uint32_t DFT_GetPhaseStep(float freq_hz,uint32_t dft_fs);
void DFT_ApplyHannWindow(int16_t *pSamples, uint16_t count);        //加窗函数 -- HANNING,对采样缓冲区原地加 Hann 窗 (复用正弦表,不占额外 FRAM/RAM)
void Accu_Remove_DC(int16_t *sample_buffer);
/********** 提取数组周期波形 *************/
uint16_t Wave_ExtractPeriods(const uint16_t *adcSamples, uint16_t totalCount,
                             uint8_t periodCount, uint16_t *pStartIndex);


#endif
