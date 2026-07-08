#ifndef __BSP_I2C_H
#define __BSP_I2C_H

#include "stm32f4xx.h"

/* I2C1 接口 - PB8(SCL), PB9(SDA) */
#define SENSORS_I2Cx                        I2C1
#define SENSORS_I2C_CLK                     RCC_APB1Periph_I2C1
#define SENSORS_I2C_GPIO_CLK                RCC_AHB1Periph_GPIOB
#define SENSORS_I2C_SCL_PORT                GPIOB
#define SENSORS_I2C_SCL_PIN                 GPIO_Pin_8
#define SENSORS_I2C_SCL_PINSOURCE           GPIO_PinSource8
#define SENSORS_I2C_SDA_PORT                GPIOB
#define SENSORS_I2C_SDA_PIN                 GPIO_Pin_9
#define SENSORS_I2C_SDA_PINSOURCE           GPIO_PinSource9
#define SENSORS_I2C_AF                      GPIO_AF_I2C1

/* 超时等待时间 */
#define I2CT_FLAG_TIMEOUT         ((uint32_t)0x1000)
#define I2CT_LONG_TIMEOUT         ((uint32_t)(10 * I2CT_FLAG_TIMEOUT))

void I2C_Bus_Init(void);
uint8_t I2C_ByteWrite(uint8_t pBuffer, uint8_t WriteAddr);
uint8_t I2C_BufferRead(uint8_t* pBuffer, uint8_t ReadAddr, uint16_t NumByteToRead);

#endif /* __BSP_I2C_H */
