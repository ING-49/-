#include "mydwt.h"


static uint32_t cpu_clock_hz = 0;
static uint32_t us_period = 0;
static uint32_t measure_val_begin = 0;
static uint32_t measure_val_end = 0;

void sigDWT_Init(uint32_t freq)
{
    cpu_clock_hz = freq;
    us_period = cpu_clock_hz / 1000000;
    
    /* 解锁 DWT 寄存器 */
    CoreDebug->DEMCR |= CoreDebug_DEMCR_TRCENA_Msk;
    
    /* 复位并启动 CYCCNT */
    DWT->CYCCNT  = 0;
    DWT->CTRL |= DWT_CTRL_CYCCNTENA_Msk;
}

void sigDWT_Delay_us(uint32_t time_us)
{
    uint32_t start = DWT->CYCCNT;
    uint32_t ticks = time_us * us_period;
    while((DWT->CYCCNT - start) < ticks);
}

void sigDWT_Delay_ms(uint32_t time_ms)
{
    sigDWT_Delay_us(time_ms * 1000);
}

void sigDWT_MeasureStart(void)
{
    measure_val_begin = DWT->CYCCNT;
}

void sigDWT_MeasureEnd(void)
{
    measure_val_end = DWT->CYCCNT;
}

uint32_t sigDWT_GetMeasure_us(void)
{
    /* 处理计数器溢出回绕的情况 */
    if(measure_val_end <= measure_val_begin){
        return ((0xFFFFFFFF - measure_val_begin) + measure_val_end) / us_period;
    }/* 未溢出 */
    else{
        return (measure_val_end - measure_val_begin) / us_period;
    }
}
