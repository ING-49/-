#ifndef __BSP_EXTI_H
#define __BSP_EXTI_H

#include "stm32f4xx.h"

/* PE0 引脚为 MAX30102 中断输入配置 */
#define MAX30102_INT_PIN                GPIO_Pin_0
#define MAX30102_INT_GPIO_PORT          GPIOE
#define MAX30102_INT_GPIO_CLK           RCC_AHB1Periph_GPIOE
#define MAX30102_INT_EXTI_IRQn          EXTI0_IRQn
#define MAX30102_INT_EXTI_PORTSOURCE    EXTI_PortSourceGPIOE
#define MAX30102_INT_EXTI_PINSOURCE     EXTI_PinSource0
#define MAX30102_INT_EXTI_LINE          EXTI_Line0
#define MAX30102_INT_IRQHandler         EXTI0_IRQHandler

void max30102_int_gpio_init(void);

#endif /* __BSP_EXTI_H */
