/**
  ******************************************************************************
  * @file    bsp_exti.c
  * @brief   PE0 外部中断初始化，用于 MAX30102 中断信号
  ******************************************************************************
  */

#include "bsp_exti.h"

/**
 * @brief  MAX30102中断NVIC优先级配置
 * @note   配置EXTI0中断通道，抢占优先级0，子优先级0
 *         MAX30102数据就绪时会产生下降沿中断
 * @retval 无
 */
static void NVIC_Configuration(void)
{
    NVIC_InitTypeDef NVIC_InitStructure;

    NVIC_InitStructure.NVIC_IRQChannel = MAX30102_INT_EXTI_IRQn;
    NVIC_InitStructure.NVIC_IRQChannelPreemptionPriority = 0;
    NVIC_InitStructure.NVIC_IRQChannelSubPriority = 0;
    NVIC_InitStructure.NVIC_IRQChannelCmd = ENABLE;
    NVIC_Init(&NVIC_InitStructure);
}

/**
 * @brief  MAX30102中断GPIO和EXTI初始化
 * @note   配置PE0为浮空输入，连接至EXTI0线，下降沿触发中断
 *         MAX30102 INT引脚为开漏输出，平时高电平，数据就绪时拉低
 *         因此配置为下降沿触发，并在中断服务函数中清除标志
 * @retval 无
 */
void max30102_int_gpio_init(void)
{
    GPIO_InitTypeDef GPIO_InitStructure;
    EXTI_InitTypeDef EXTI_InitStructure;

    RCC_AHB1PeriphClockCmd(MAX30102_INT_GPIO_CLK, ENABLE);
    RCC_APB2PeriphClockCmd(RCC_APB2Periph_SYSCFG, ENABLE);

    NVIC_Configuration();

    /* PE0 配置为浮空输入 */
    GPIO_InitStructure.GPIO_Pin = MAX30102_INT_PIN;
    GPIO_InitStructure.GPIO_Mode = GPIO_Mode_IN;
    GPIO_InitStructure.GPIO_PuPd = GPIO_PuPd_NOPULL;
    GPIO_Init(MAX30102_INT_GPIO_PORT, &GPIO_InitStructure);

    /* 连接 EXTI0 信号源到 PE0 */
    SYSCFG_EXTILineConfig(MAX30102_INT_EXTI_PORTSOURCE, MAX30102_INT_EXTI_PINSOURCE);

    EXTI_InitStructure.EXTI_Line = MAX30102_INT_EXTI_LINE;
    EXTI_InitStructure.EXTI_Mode = EXTI_Mode_Interrupt;
    EXTI_InitStructure.EXTI_Trigger = EXTI_Trigger_Falling;  // 下降沿触发
    EXTI_InitStructure.EXTI_LineCmd = ENABLE;
    EXTI_Init(&EXTI_InitStructure);
}
