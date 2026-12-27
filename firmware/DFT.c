#include "DFT.h"

/*=============================== 硬件乘法器初始化 ===============================*/
void MPY32_Init(void)
{
    MPY32CTL0 |= MPYDLYWRTEN_1        /* 延迟写: 上一次运算完成前的写入自动等待 */
               | MPYOP1_32__16        /* OP1 为16位 */
               | MPYOP2_32__16        /* OP2 为16位 */
               | MPYM__MACS;          /* 有符号乘累加模式 */
    RESLO  = 0;
    RESHI  = 0;
    SUMEXT = 0;
}

/*===============================================================================
 * DFT_CorrSum —— 相关和内核: sum = Σ pSamples[n] * sine_table[(offset+n*step)&1023]
 *
 * 传参:
 *   pSamples    : 采样数据缓冲区(int16_t有符号, AD7606输出的二进制补码直接可用)
 *   sampleCount : 参与运算的点数。必须取"整周期"点数:
 *                 本项目 fs=32kHz 下, 1024 或 512 都同时满足两档整周期条件
 *   phaseStep   : 相位步进(表索引/每采样点), 计算公式:
 *                     phaseStep = DFT_TAB_LEN * (f_signal/fs) mod DFT_TAB_LEN
 *                 电容档: 1024*(10k/32k)      = 320
 *                 电感档: 1024*frac(100k/32k) = 1024*0.125 = 128 (欠采样折叠已自动包含)
 *   phaseOffset : 参考波形初相位(表索引)。0=取sin分量, DFT_COS_OFFSET=取cos分量
 *
 * 返回: 64位相关和(未归一化——后续做复数比值, 公共系数自动约掉, 无需归一化)
 *
 * 注意: 本函数独占MPY32, 运行期间任何ISR不得使用硬件乘法器!
 *===============================================================================*/
int64_t DFT_CorrSum(int16_t        *pSamples,
                    uint16_t       sampleCount,
                    uint32_t       phaseStep,
                    uint16_t       phaseOffset)
{
    int64_t  sum64 = 0;
    uint32_t phase = (uint32_t)(phaseOffset & DFT_TAB_MASK) << 22; /* 32位相位累加器 */
    uint16_t n     = 0;

    while (n < sampleCount)
    {
        uint16_t blkCnt = sampleCount - n;
        if (blkCnt > DFT_MAC_BLOCK) blkCnt = DFT_MAC_BLOCK;

        RESLO = 0;                       /* 清硬件累加器,开始新块 */
        RESHI = 0;
        do {
            MACS = pSamples[n];          /* OP1: 有符号 MAC */
            OP2  = sine_table[(uint16_t)(phase >> 22) & DFT_TAB_MASK];
            phase += phaseStep;          /* 完整32位累加,查表时才取高10位 */
            n++;
        } while (--blkCnt);

        /* |s|<=2048 时块内(<=16次)MAC 不会超出32位有符号范围,拼接读取 */
        sum64 += (int32_t)(((uint32_t)RESHI << 16) | RESLO);
    }
    return sum64;
}

/*===============================================================================
 * DFT_SingleBin —— 对双通道数据提取激励频点的复数值(单频点DFT/正交解调)
 *
 * 传参:
 *   pVoltBuf/pCurrBuf : 电压通道(Vz)/电流通道(Vi)采样缓冲区
 *   sampleCount       : 点数(整周期! 见 DFT_CorrSum 说明)
 *   phaseStep         : 相位步进(320=电容档, 128=电感档)
 * 出参:
 *   pVz, pVi          : 两通道的复数结果(实部/虚部, 64位, 未归一化)
 *
 * 后续: Z = -Rref * Vz / Vi (复数除法), 归一化系数在比值中自动消去
 *===============================================================================*/

void DFT_SingleBin(int16_t       *pVoltBuf,
                   int16_t       *pCurrBuf,
                   uint16_t       sampleCount,
                   uint32_t       phaseStep,
                   DftComplex_t  *pVz,
                   DftComplex_t  *pVi)
{
    /* 4遍扫描: 每遍让MACS不间断流水, 这是MPY32的最高效用法 */
    pVz->re =  DFT_CorrSum(pVoltBuf, sampleCount, phaseStep, DFT_COS_OFFSET);
    pVz->im = -DFT_CorrSum(pVoltBuf, sampleCount, phaseStep, 0);
    pVi->re =  DFT_CorrSum(pCurrBuf, sampleCount, phaseStep, DFT_COS_OFFSET);
    pVi->im = -DFT_CorrSum(pCurrBuf, sampleCount, phaseStep, 0);
}

/**
 * 将单通道DFT结果(re/im)转换为真实幅度和相位
 * @param pChannel    [输入]  DFT输出的复数结果
 * @param pAmplitude  [输出]  信号幅度, 单位: 伏特(峰值)
 * @param pPhase      [输出]  相位, 单位: 弧度, 范围(-π, π]
 *                            注意: 单通道相位无绝对意义(依赖采集起始时刻),
 *                            只有两通道相位差才是物理量!
 */
void DFT_TransAmpPhase(const DftComplex_t *pChannel,float *pAmplitude, float *pPhase)
{
    float re = (float)pChannel->re;    /* int64→float, 精度损失~1e-7, 显示够用 */
    float im = (float)pChannel->im;

    *pAmplitude = SCALE_FACTOR_AMP_APPLY_WINDOW * sqrtf(re * re + im * im);
    *pPhase     = atan2f(im, re);
}

void DFT_TransAmplitude(const DftComplex_t *pChannel,float *pAmplitude)
{
    float re = (float)pChannel->re;    /* int64→float, 精度损失~1e-7, 显示够用 */
    float im = (float)pChannel->im;

    *pAmplitude = SCALE_FACTOR_AMP_APPLY_WINDOW * sqrtf(re * re + im * im);
}

/**
 * @brief  由目标分析频率计算 32 位相位累加步进值
 * @param  freq_hz  目标频率 (Hz),float,可以直接传 k*f0(高于 fs 也没关系,
 *                  函数内部按 fs 取余,自动完成欠采样混叠折叠)
 * @return 每个采样点的相位增量,满圈 = 2^32
 */
uint32_t DFT_GetPhaseStep(float freq_hz,uint32_t dft_fs)
{
    float ratio = freq_hz / (float)dft_fs;   /* 每采样点走多少圈 */
    ratio -= (float)((uint32_t)ratio);       /* 取小数部分 = mod fs,即混叠折叠 */
    return (uint32_t)(ratio * 4294967296.0f + 0.5f);  /* 四舍五入到 2^32 刻度 */
}

/**
 * @brief  对采样缓冲区原地加 Hann 窗 (复用正弦表,不占额外 FRAM/RAM)
 * @param  pSamples  已去直流的采样缓冲区, |值| <= 2048
 * @param  count     点数,必须等于 DFT_TAB_LEN (1024),窗与表同周期
 * @note   w[n] = (32767 - cos表值)/2, Q15;乘完 >>15,幅度只减不增,
 *         |s[n]| <= 2048 的溢出边界依然成立。
 */
void DFT_ApplyHannWindow(int16_t *pSamples, uint16_t count)
{
    uint16_t n = 0u;
    for (n = 0u; n < count; n++) {
        int32_t  cos_q15 = (int32_t)sine_table[(n + 256u) & DFT_TAB_MASK];
        uint16_t w_q15   = (uint16_t)((32767L - cos_q15) >> 1);  /* 0..32767, 不再回绕 */
        pSamples[n] = (int16_t)(((int32_t)pSamples[n] * w_q15) >> 15);
    }
}

// ===== 精确去直流偏置 ====== 
void Accu_Remove_DC(int16_t *sample_buffer)
{
    int32_t sum = 0;
    uint16_t i = 0;
    for (i = 0; i < DFT_TAB_LEN; i++) sum += sample_buffer[i];
    int32_t mean = (sum >= 0) ? (sum + DFT_TAB_LEN/2) / DFT_TAB_LEN
                              : (sum - DFT_TAB_LEN/2) / DFT_TAB_LEN;

    for (i = 0; i < DFT_TAB_LEN; i++)
        sample_buffer[i]-=(int16_t)mean;
}


//============================================================================
//  函数名 : Wave_ExtractPeriods
//  功能   : 从包含多个周期的波形数组中定位出整周期片段, 并计算单周期点数
//           (不拷贝数据, 只输出片段起始下标 —— 零额外RAM开销)
//  原理   : 1) 求整段波形均值作为过零参考电平;
//           2) 滞回比较检测所有"上升沿过零点"(先低于均值-滞回窗,
//              再升到均值+滞回窗以上才算一次, 可抗噪声抖动);
//           3) 单周期点数 = (末次过零位置-首次过零位置)/(过零次数-1), 四舍五入,
//              用多个周期取平均, 比只量一个周期更准
//  传参   : adcSamples  —— 输入波形数组(ADC原始码值0~4095), 需含>=2个完整周期
//           totalCount  —— 输入数组总点数
//           periodCount —— 希望提取的周期个数(>=1)
//           pStartIndex —— [输出] 提取片段在原数组中的起始下标(首个上升沿过零点);
//                          提取结果即从 &adcSamples[*pStartIndex] 开始、
//                          共 periodCount x 返回值 个点
//  返回值 : 单个周期的点数; 返回0表示提取失败
//           (参数非法、信号幅度过小、周期数不足、或请求周期数超出数组范围)
//============================================================================
uint16_t Wave_ExtractPeriods(const uint16_t *adcSamples, uint16_t totalCount,
                             uint8_t periodCount, uint16_t *pStartIndex)
{
    uint32_t sampleSum  = 0;     // 求均值用的累加和(防溢出用32位)
    uint16_t meanLevel;          // 波形直流均值(过零参考电平)
    uint16_t firstCross = 0;     // 首次上升沿过零位置
    uint16_t lastCross  = 0;     // 末次上升沿过零位置
    uint16_t crossCount = 0;     // 上升沿过零次数
    uint16_t pointsPerPeriod;    // 单周期点数(计算结果)
    uint16_t i;
    uint8_t  isArmed    = 0;     // 滞回状态: 1=已低于下限, 等待向上穿越

    //---- 参数合法性检查 ----
    if (adcSamples == 0 || pStartIndex == 0 ||
        periodCount == 0 || totalCount < 2u * MIN_POINTS_PER_PERIOD) {
        return 0;
    }

    //---- 第1步: 求均值作为过零参考电平 ----
    for (i = 0; i < totalCount; i++) {
        sampleSum += adcSamples[i];
    }
    meanLevel = (uint16_t)(sampleSum / totalCount);

    //---- 第2步: 滞回比较, 统计所有上升沿过零点 ----
    for (i = 0; i < totalCount; i++) {
        if (adcSamples[i] + CROSS_HYSTERESIS < meanLevel) {
            isArmed = 1;                        // 跌入下限以下, "武装"触发器
        } else if (isArmed && adcSamples[i] >= meanLevel + CROSS_HYSTERESIS) {
            isArmed = 0;                        // 向上穿越: 记为一次过零
            if (crossCount == 0) {
                firstCross = i;
            }
            lastCross = i;
            crossCount++;
        }
    }
    if (crossCount < 2) {
        return 0;                               // 不足1个完整周期
    }

    //---- 第3步: 首末过零间距 / 周期数, 四舍五入得单周期点数 ----
    pointsPerPeriod = (uint16_t)(((uint32_t)(lastCross - firstCross)
                                  + (crossCount - 1u) / 2u)
                                 / (crossCount - 1u));
    if (pointsPerPeriod < MIN_POINTS_PER_PERIOD) {
        return 0;                               // 周期太短, 疑似噪声
    }

    //---- 第4步: 检查请求的周期数是否超出数组范围 ----
    if ((uint32_t)firstCross
        + (uint32_t)pointsPerPeriod * periodCount > totalCount) {
        return 0;
    }

    *pStartIndex = firstCross;
    return pointsPerPeriod;
}


