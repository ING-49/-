#ifndef __SIG_DWT_H__
#define __SIG_DWT_H__


/** @brief DWT精准延时模块使用说明
 *  @note  1. 本文件适用于Cortex-M3/M4/M7内核，使用DWT单元实现us级精确延时，适用平台：STM32F4
 *         2. 首先使用 sigDWT_Init(系统时钟频率) 初始化DWT模块
 *         3. 需要延时调用 sigDWT_Delay_us(us) 或 sigDWT_Delay_ms(ms)
 *         4. 需要测量代码执行时间时，使用 sigDWT_MeasureStart() 开始计时，使用 sigDWT_MeasureEnd() 结束计时
 *         5. 计时结束后，使用 sigDWT_GetMeasure_us() 获取测量结果(us)
 */

#ifdef __cplusplus
extern "C"{
#endif

#include "stm32f4xx.h"

void sigDWT_Init(uint32_t freq);
void sigDWT_Delay_us(uint32_t time_us);
void sigDWT_Delay_ms(uint32_t time_ms);
void sigDWT_MeasureStart(void);
void sigDWT_MeasureEnd(void);
uint32_t sigDWT_GetMeasure_us(void);

#ifdef __cplusplus
}
#endif

#endif

