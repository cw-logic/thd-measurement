/**
 * @file    freq_meter.c
 * @brief   基于 Timer_B 捕获的等精度测频模块实现 (MSP430FR2355)
 *
 * 相比原始版本的改进:
 *   1. 修复 "捕获-溢出竞争" 漏洞:
 *      当捕获恰好发生在计数器回零之后、溢出中断被处理之前时,
 *      直接拼接 (溢出数 << 16 | CCR) 会得到少 65536 的错误时间戳。
 *      本实现检查 TBIFG 挂起标志并结合 CCR 值判断是否需要补 1。
 *   2. 精简状态机: 去掉多余的 ST_RUNNING_BEGIN / ST_CLOSING 两个状态,
 *      闸门终点直接取 "达到闸门时间的那个边沿",等精度性质不变。
 *   3. 溢出数不再在中断中途清零 (原代码在 ST_IDLE 分支清零,
 *      与已算出的时间戳存在不一致风险),统一在 Start 时复位,
 *      时间差用无符号减法,自然处理回绕。
 *   4. COV (捕获覆盖) 后自动重新同步到下一个边沿,而不是死在空闲态。
 *   5. RAM 占用压缩到 13 字节: 状态与完成标志合并、周期计数用 16 位。
 *
 * [作用域调整] 本版本为配合 "中断向量定义在 main.c" 的工程结构:
 *   - 状态变量去掉 static,改为全局 (头文件中有 extern 声明);
 *   - fm_state_t 枚举移到头文件,供 main.c 判断状态时使用;
 *   - 原 #pragma vector 中断改为普通公共函数 FreqMeter_ISR_Handler(),
 *     由 main.c 里的 TIMER2_B1_VECTOR 中断调用,避免向量重复定义报错。
 */

#include <msp430.h>
#include "freq_meter.h"

/*======================== 全局状态变量 (共 13 字节 RAM) ========================*/
/*
 * [作用域调整] 原为 static(仅本文件可见),现改为全局定义,
 * 与 freq_meter.h 中的 extern 声明一一对应,main.c 引用不会再报
 * "undefined symbol"。volatile 必须保留(中断与主循环共享)。
 */
volatile uint8_t  fm_state;      /**< 状态机当前状态 (fm_state_t) */
volatile uint16_t fm_ovf_cnt;    /**< 定时器 16 位计数器溢出次数 */
volatile uint32_t fm_t_start;    /**< 闸门起点时间戳 (32 位扩展) */
volatile uint32_t fm_t_stop;     /**< 闸门终点时间戳 (32 位扩展) */
volatile uint16_t fm_period_cnt; /**< 闸门内完整信号周期数 */

/*======================== 内部函数 ========================*/

/**
 * @brief  把 16 位捕获值扩展为 32 位时间戳,并处理捕获-溢出竞争。
 * @param  capture_val  本次捕获到的 TB2CCR1 原始值 (16 位)
 * @return 32 位时间戳 = 溢出次数 << 16 | 捕获值
 * @note   只能在捕获中断上下文中调用(保持 static,不对外暴露)。
 *         判据: 若 TBIFG 仍挂起 (溢出尚未被计入 fm_ovf_cnt),
 *         且捕获值位于低半区 (< 0x8000,说明捕获发生在回零之后),
 *         则溢出数需要补 1;若捕获值在高半区,说明捕获发生在回零
 *         之前,不需补偿。
 */
static uint32_t FM_ExpandTimestamp(uint16_t capture_val)
{
    uint16_t ovf = fm_ovf_cnt;

    if ((TB2CTL & TBIFG) && (capture_val < 0x8000u)) {
        ovf++;
    }
    return ((uint32_t)ovf << 16) | capture_val;
}

/*======================== 对外接口实现 ========================*/

void FreqMeter_Init(void)
{
    /* TB2: SMCLK 计数时钟,先停止并清零 */
    TB2CTL = TBSSEL__SMCLK | MC__STOP | TBCLR;

    /* CCR1: 上升沿捕获来自内部信号 (CCI1B),同步捕获,捕获模式,暂不开中断 */
    TB2CCTL1 = CM_1 | CCIS_1 | SCS_1 | CAP;

    fm_state = (uint8_t)FM_STOPPED;
}

void FreqMeter_Start(void)
{
    /* 先关中断,保证下面的复位过程原子 */
    TB2CCTL1 &= ~CCIE;
    TB2CTL   &= ~TBIE;

    fm_state   = (uint8_t)FM_WAIT_FIRST_EDGE;
    fm_ovf_cnt = 0u;

    TB2CTL   |= TBCLR;              /* 清计数器与分频链 */
    TB2CCTL1 &= ~(CCIFG | COV);     /* 清残留捕获标志 */
    TB2CTL   &= ~TBIFG;             /* 清残留溢出标志 */

    TB2CTL   |= MC__CONTINUOUS | TBIE;  /* 连续计数 + 溢出中断 */
    TB2CCTL1 |= CCIE;                   /* 捕获中断 */
}

bool FreqMeter_IsDone(void)
{
    return fm_state == (uint8_t)FM_DONE;
}

float FreqMeter_ReadFreqHz(void)
{
    if (fm_state != (uint8_t)FM_DONE) {
        return 0.0f;
    }

    const uint32_t gate_ticks = fm_t_stop - fm_t_start; /* 无符号减法,回绕安全 */
    const uint16_t periods    = fm_period_cnt;

    fm_state = (uint8_t)FM_STOPPED;   /* 读取即结束本次测量 */

    if (gate_ticks == 0u || periods == 0u) {
        return 0.0f;
    }

    /* f = 周期数 * f_timer / 闸门实际时长(tick)
     * 先算 f_timer/ticks 再乘周期数,避免大数相乘损失 float 精度 */
    return (float)periods * ((float)FM_TIMER_CLOCK_HZ / (float)gate_ticks);
}

void FreqMeter_Abort(void)
{
    TB2CCTL1 &= ~CCIE;
    TB2CTL   &= ~TBIE;
    TB2CTL   &= ~MC_3;              /* MC = STOP,测量间隙不再产生溢出中断 */
    fm_state  = (uint8_t)FM_STOPPED;
}

/*======================== 中断处理函数 ========================*/

/**
 * @brief  TB2 捕获/溢出中断的实际处理逻辑。
 *         捕获分支驱动测量状态机,溢出分支维护 32 位时间基。
 * @param  无
 * @return 无
 * @note   [作用域调整] 不再在本文件内定义 #pragma vector 中断,
 *         而是作为普通公共函数由 main.c 的 TIMER2_B1_VECTOR ISR 调用:
 *
 *             #pragma vector = TIMER2_B1_VECTOR
 *             __interrupt void Timer2_B1_ISR(void)
 *             {
 *                 FreqMeter_ISR_Handler();
 *             }
 *
 *         注意:
 *         1) TB2IV 在本函数内读取一次(读即清标志),外层 ISR 及其它
 *            代码不得重复读 TB2IV,否则会丢中断;
 *         2) 100 kHz 输入时捕获中断每 10 us 触发一次,测量期间
 *            请勿与 ADC 采集等实时任务并行;
 *         3) 函数很短,外层 ISR 转发一层的额外开销仅几个周期,
 *            对测频精度无影响(时间戳由硬件捕获,与软件延迟无关)。
 */
void FreqMeter_ISR_Handler(void)
{
    switch (__even_in_range(TB2IV, TBIV__TBIFG)) {
    case TBIV__TBCCR1: {
        const uint16_t capture_val = TB2CCR1;   /* 读 CCR 自动清 CCIFG */

        /* 捕获覆盖: 中断没跟上边沿,本次数据不可信,重新同步闸门起点 */
        if (TB2CCTL1 & COV) {
            TB2CCTL1 &= ~COV;
            fm_state = (uint8_t)FM_WAIT_FIRST_EDGE;
            break;
        }

        const uint32_t now = FM_ExpandTimestamp(capture_val);

        switch (fm_state) {
        case FM_WAIT_FIRST_EDGE:
            /* 闸门起点与信号边沿严格对齐 —— 等精度的关键之一 */
            fm_t_start    = now;
            fm_period_cnt = 0u;
            fm_state      = (uint8_t)FM_RUNNING;
            break;

        case FM_RUNNING:
            fm_period_cnt++;
            if ((now - fm_t_start) >= FM_GATE_TICKS) {
                /* 闸门终点同样落在边沿上 —— 等精度的关键之二 */
                fm_t_stop = now;
                TB2CCTL1 &= ~CCIE;
                TB2CTL   &= ~TBIE;
                fm_state  = (uint8_t)FM_DONE;
            }
            break;

        default:
            break;
        }
        break;
    }

    case TBIV__TBIFG:
        fm_ovf_cnt++;
        break;

    default:
        break;
    }
}
