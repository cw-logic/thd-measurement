/**
 * @file    freq_meter.h
 * @brief   基于 Timer_B 捕获的等精度测频模块 (MSP430FR2355)
 *
 * 原理:
 *   闸门的起点和终点都同步到被测信号的上升沿上,因此闸门内包含的
 *   信号周期数恰好是整数,不存在 "±1 个信号周期" 的计数误差;
 *   唯一的量化误差是时间轴上的 ±1 个定时器时钟,相对误差恒为
 *   1 / FM_GATE_TICKS(约 4ppm @ 10ms 闸门),与被测频率无关 —— 即等精度。
 *
 *   f_signal = 周期数 * f_timer / (闸门终点时间戳 - 闸门起点时间戳)
 *
 * 使用方法(中断向量写在 main.c 里,向量函数只负责转发):
 *
 *   // ---------------- main.c ----------------
 *   #include "freq_meter.h"
 *
 *   // TIMER2_B1_VECTOR 全工程只允许定义一次,现在定义权交给 main.c。
 *   // 若 TB2 还有其他用途(其它 CCRx),可在这个 ISR 里自行扩展。
 *   #pragma vector = TIMER2_B1_VECTOR
 *   __interrupt void Timer2_B1_ISR(void)
 *   {
 *       FreqMeter_ISR_Handler();   // 转发给测频模块处理
 *   }
 *
 *   int main(void)
 *   {
 *       ...
 *       FreqMeter_Init();                 // 上电调用一次
 *       __bis_SR_register(GIE);
 *       FreqMeter_Start();                // 启动一次测量
 *       while (!FreqMeter_IsDone()) {
 *           // 可在此做超时判断,无信号时调用 FreqMeter_Abort()
 *       }
 *       float f0 = FreqMeter_ReadFreqHz();
 *   }
 *
 * 硬件依赖:
 *   - TB2 连续计数模式,时钟源 SMCLK(频率由 FM_TIMER_CLOCK_HZ 指定)
 *   - TB2.CCI1B 作为捕获输入(内部比较器信号),路由需在板级初始化完成
 *
 * 资源占用:
 *   全局 RAM 共 13 字节,无堆、无浮点运算进入中断。
 */

#ifndef FREQ_METER_H
#define FREQ_METER_H

#include <stdint.h>
#include <stdbool.h>

// ==== TB2CCR1

/** 捕获定时器计数时钟频率 (Hz),必须与 SMCLK 实际配置一致 */
#define FM_TIMER_CLOCK_HZ   24576000UL

/**
 * 闸门时间,单位: 定时器时钟周期数。
 * 24.576 MHz 下 245760 = 10 ms。
 * 闸门越长精度越高(相对误差 ~ 1/FM_GATE_TICKS),但测量耗时越长,
 * 且测量期间捕获中断持续占用 CPU(100 kHz 输入时每 10 us 一次)。
 */
#define FM_GATE_TICKS       245760UL

/*======================== 公共类型 ========================*/

/**
 * 测量状态机取值 (与 "完成标志" 合并,省一个变量并避免状态不一致)。
 * [作用域调整] 枚举从 freq_meter.c 移到头文件:
 * main.c 若需直接判断 fm_state,可使用这些具名常量而不是魔术数字。
 */
typedef enum {
    FM_STOPPED         = 0u, /**< 空闲,未在测量 */
    FM_WAIT_FIRST_EDGE = 1u, /**< 已启动,等待第一个边沿作为闸门起点 */
    FM_RUNNING         = 2u, /**< 闸门计时中,逐边沿计数 */
    FM_DONE            = 3u  /**< 测量完成,结果待读取 */
} fm_state_t;

/*======================== 全局状态变量 ========================*/
/*
 * [作用域调整] 原来在 freq_meter.c 中为 static(模块私有),
 * 现改为全局 + extern 声明,使 main.c 中的中断函数/主循环
 * 也能直接访问而不会链接报错 (undefined symbol)。
 * 注意: 它们由中断修改,必须保留 volatile;
 * 主循环中请只读不写,写操作交给模块 API 完成。
 */
extern volatile uint8_t  fm_state;      /**< 状态机当前状态 (fm_state_t) */
extern volatile uint16_t fm_ovf_cnt;    /**< 定时器 16 位计数器溢出次数 */
extern volatile uint32_t fm_t_start;    /**< 闸门起点时间戳 (32 位扩展) */
extern volatile uint32_t fm_t_stop;     /**< 闸门终点时间戳 (32 位扩展) */
extern volatile uint16_t fm_period_cnt; /**< 闸门内完整信号周期数 */

/*======================== 对外接口 ========================*/

/**
 * @brief  初始化测频模块。
 * @param  无
 * @return 无
 * @note   仅配置定时器本身;捕获输入内部比较器
 *         需在板级初始化中完成。上电后调用一次即可。
 */
void FreqMeter_Init(void);

/**
 * @brief  启动一次等精度频率测量 (非阻塞)。
 * @param  无
 * @return 无
 * @note   调用后由中断驱动完成测量;用 FreqMeter_IsDone() 查询结果。
 *         重复调用会放弃当前测量并重新开始。
 */
void FreqMeter_Start(void);

/**
 * @brief  查询本次测量是否已完成。
 * @param  无
 * @return true  - 测量完成,可调用 FreqMeter_ReadFreqHz() 取结果
 *         false - 仍在测量或未启动
 */
bool FreqMeter_IsDone(void);

/**
 * @brief  读取测量结果并结束本次测量。
 * @param  无
 * @return 被测信号频率 (Hz);若测量未完成或数据无效则返回 0.0f
 * @note   读取一次后内部状态复位为空闲,需再次 Start 才能测下一次。
 */
float FreqMeter_ReadFreqHz(void);

/**
 * @brief  强制终止当前测量 (例如主循环检测到无信号超时)。
 * @param  无
 * @return 无
 * @note   关闭相关中断并将状态机复位为空闲,不产生测量结果。
 */
void FreqMeter_Abort(void);

/**
 * @brief  测频中断处理函数 (原 TB2 ISR 的全部逻辑)。
 * @param  无
 * @return 无
 * @note   [作用域调整] 模块内不再占用 TIMER2_B1_VECTOR 中断向量,
 *         避免与 main.c 中的同名向量定义冲突 (重复定义报错)。
 *         请在 main.c 的 TIMER2_B1_VECTOR 中断里调用本函数,
 *         写法见文件头部的使用示例。
 *         本函数内部自行读 TB2IV 分发捕获/溢出,外层 ISR 不要
 *         再读 TB2IV(读一次就会清标志,读两次会丢中断)。
 */
void FreqMeter_ISR_Handler(void);

#endif /* FREQ_METER_H */
