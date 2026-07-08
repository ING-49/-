/**
  ******************************************************************************
  * @file    bsp_i2c.c
  * @brief   I2C1 驱动 (PB8-SCL, PB9-SDA)，适配 STM32F407
  ******************************************************************************
  */

#include "bsp_i2c.h"

/* I2C 速率 */
#define I2C_Speed              400000
#define I2Cx_OWN_ADDRESS7      0X0A

static __IO uint32_t  I2CTimeout = I2CT_LONG_TIMEOUT;

/**
 * @brief  I2C通信超时回调函数
 * @note   当I2C通信等待超时（总线忙、从机无响应等）时调用
 *         可在此处添加调试打印或错误恢复代码
 * @retval 0 表示超时错误
 */
static uint8_t I2C_TIMEOUT_UserCallback(void)
{
    /* 超时处理，可在此处添加调试代码 */
    return 0;
}

/**
 * @brief  I2C1 GPIO引脚配置（PB8-SCL, PB9-SDA）
 * @note   配置PB8和PB9为I2C1复用开漏输出，内部上拉
 *         开漏模式是I2C总线标准要求，允许多设备共用总线
 * @retval 无
 */
static void I2C_GPIO_Config(void)
{
    GPIO_InitTypeDef  GPIO_InitStructure;

    RCC_APB1PeriphClockCmd(SENSORS_I2C_CLK, ENABLE);
    RCC_AHB1PeriphClockCmd(SENSORS_I2C_GPIO_CLK, ENABLE);

    /* PB8-I2C1_SCL, PB9-I2C1_SDA */
    GPIO_InitStructure.GPIO_Pin = SENSORS_I2C_SCL_PIN | SENSORS_I2C_SDA_PIN;
    GPIO_InitStructure.GPIO_Mode = GPIO_Mode_AF;
    GPIO_InitStructure.GPIO_Speed = GPIO_Speed_50MHz;
    GPIO_InitStructure.GPIO_OType = GPIO_OType_OD;  // 开漏输出，I2C总线标准
    GPIO_InitStructure.GPIO_PuPd = GPIO_PuPd_UP;    // 内部上拉，确保总线空闲时为高电平
    GPIO_Init(SENSORS_I2C_SCL_PORT, &GPIO_InitStructure);

    /* 复用功能映射到I2C1 */
    GPIO_PinAFConfig(SENSORS_I2C_SCL_PORT, SENSORS_I2C_SCL_PINSOURCE, SENSORS_I2C_AF);
    GPIO_PinAFConfig(SENSORS_I2C_SDA_PORT, SENSORS_I2C_SDA_PINSOURCE, SENSORS_I2C_AF);
}

/**
 * @brief  I2C1 模式配置
 * @note   配置为I2C标准模式：
 *         - 通信速率：400kHz（快速模式）
 *         - 占空比：2:1
 *         - 7位地址模式，使能应答
 *         适用于：MAX30102心率血氧传感器通信
 * @retval 无
 */
static void I2C_Mode_Configu(void)
{
    I2C_InitTypeDef  I2C_InitStructure;

    I2C_InitStructure.I2C_Mode = I2C_Mode_I2C;
    I2C_InitStructure.I2C_DutyCycle = I2C_DutyCycle_2;
    I2C_InitStructure.I2C_OwnAddress1 = I2Cx_OWN_ADDRESS7;
    I2C_InitStructure.I2C_Ack = I2C_Ack_Enable;
    I2C_InitStructure.I2C_AcknowledgedAddress = I2C_AcknowledgedAddress_7bit;
    I2C_InitStructure.I2C_ClockSpeed = I2C_Speed;  // 400kHz快速模式

    I2C_Init(SENSORS_I2Cx, &I2C_InitStructure);
    I2C_Cmd(SENSORS_I2Cx, ENABLE);
}

/**
 * @brief  I2C总线初始化（整合GPIO和模式配置）
 * @note   依次调用GPIO配置和I2C模式配置
 *         主程序中调用此函数完成I2C总线初始化
 * @retval 无
 */
void I2C_Bus_Init(void)
{
    I2C_GPIO_Config();
    I2C_Mode_Configu();
}

/**
 * @brief  I2C单字节写操作（MAX30102专用）
 * @param  pBuffer: 要写入的数据字节
 * @param  WriteAddr: 目标寄存器地址
 * @note   I2C写时序：
 *         1. 发送START起始信号
 *         2. 发送设备写地址0xAE（MAX30102 7位地址=0x57，左移+写位=0xAE）
 *         3. 等待从机应答
 *         4. 发送寄存器地址
 *         5. 发送数据字节
 *         6. 发送STOP停止信号
 *         每个步骤都有超时检测，防止总线死锁
 * @retval 1 写入成功，0 超时失败
 */
uint8_t I2C_ByteWrite(uint8_t pBuffer, uint8_t WriteAddr)
{
    I2C_GenerateSTART(SENSORS_I2Cx, ENABLE);
    I2CTimeout = I2CT_FLAG_TIMEOUT;

    while (!I2C_CheckEvent(SENSORS_I2Cx, I2C_EVENT_MASTER_MODE_SELECT))
    {
        if ((I2CTimeout--) == 0) return I2C_TIMEOUT_UserCallback();
    }

    I2C_Send7bitAddress(SENSORS_I2Cx, 0xAE, I2C_Direction_Transmitter);
    I2CTimeout = I2CT_FLAG_TIMEOUT;

    while (!I2C_CheckEvent(SENSORS_I2Cx, I2C_EVENT_MASTER_TRANSMITTER_MODE_SELECTED))
    {
        if ((I2CTimeout--) == 0) return I2C_TIMEOUT_UserCallback();
    }

    I2C_SendData(SENSORS_I2Cx, WriteAddr);
    I2CTimeout = I2CT_FLAG_TIMEOUT;

    while (!I2C_CheckEvent(SENSORS_I2Cx, I2C_EVENT_MASTER_BYTE_TRANSMITTED))
    {
        if ((I2CTimeout--) == 0) return I2C_TIMEOUT_UserCallback();
    }

    I2C_SendData(SENSORS_I2Cx, pBuffer);
    I2CTimeout = I2CT_FLAG_TIMEOUT;

    while (!I2C_CheckEvent(SENSORS_I2Cx, I2C_EVENT_MASTER_BYTE_TRANSMITTED))
    {
        if ((I2CTimeout--) == 0) return I2C_TIMEOUT_UserCallback();
    }

    I2C_GenerateSTOP(SENSORS_I2Cx, ENABLE);
    return 1;
}

/**
 * @brief  I2C多字节读操作（MAX30102专用）
 * @param  pBuffer: 读取数据存放缓冲区指针
 * @param  ReadAddr: 目标寄存器起始地址
 * @param  NumByteToRead: 要读取的字节数
 * @note   I2C读时序（带重复起始信号）：
 *         1. 检测总线是否忙
 *         2. 发送START起始信号
 *         3. 发送设备写地址0xAE（MAX30102 7位地址=0x57）
 *         4. 发送要读取的寄存器地址
 *         5. 发送重复START信号（RESTART）
 *         6. 发送设备读地址0xAF
 *         7. 循环读取数据，最后一个字节前发送NACK和STOP
 *         8. 重新使能ACK，为下次通信做准备
 *         每个步骤都有超时检测，防止总线死锁
 * @retval 1 读取成功，0 超时失败
 */
uint8_t I2C_BufferRead(uint8_t* pBuffer, uint8_t ReadAddr, uint16_t NumByteToRead)
{
    I2CTimeout = I2CT_LONG_TIMEOUT;

    while (I2C_GetFlagStatus(SENSORS_I2Cx, I2C_FLAG_BUSY))
    {
        if ((I2CTimeout--) == 0) return I2C_TIMEOUT_UserCallback();
    }

    I2C_GenerateSTART(SENSORS_I2Cx, ENABLE);
    I2CTimeout = I2CT_FLAG_TIMEOUT;

    while (!I2C_CheckEvent(SENSORS_I2Cx, I2C_EVENT_MASTER_MODE_SELECT))
    {
        if ((I2CTimeout--) == 0) return I2C_TIMEOUT_UserCallback();
    }

    I2C_Send7bitAddress(SENSORS_I2Cx, 0xAE, I2C_Direction_Transmitter);
    I2CTimeout = I2CT_FLAG_TIMEOUT;

    while (!I2C_CheckEvent(SENSORS_I2Cx, I2C_EVENT_MASTER_TRANSMITTER_MODE_SELECTED))
    {
        if ((I2CTimeout--) == 0) return I2C_TIMEOUT_UserCallback();
    }

    I2C_SendData(SENSORS_I2Cx, ReadAddr);
    I2CTimeout = I2CT_FLAG_TIMEOUT;

    while (!I2C_CheckEvent(SENSORS_I2Cx, I2C_EVENT_MASTER_BYTE_TRANSMITTED))
    {
        if ((I2CTimeout--) == 0) return I2C_TIMEOUT_UserCallback();
    }

    I2C_GenerateSTART(SENSORS_I2Cx, ENABLE);
    I2CTimeout = I2CT_FLAG_TIMEOUT;

    while (!I2C_CheckEvent(SENSORS_I2Cx, I2C_EVENT_MASTER_MODE_SELECT))
    {
        if ((I2CTimeout--) == 0) return I2C_TIMEOUT_UserCallback();
    }

    I2C_Send7bitAddress(SENSORS_I2Cx, 0xAF, I2C_Direction_Receiver);
    I2CTimeout = I2CT_FLAG_TIMEOUT;

    while (!I2C_CheckEvent(SENSORS_I2Cx, I2C_EVENT_MASTER_RECEIVER_MODE_SELECTED))
    {
        if ((I2CTimeout--) == 0) return I2C_TIMEOUT_UserCallback();
    }

    while (NumByteToRead)
    {
        if (NumByteToRead == 1)
        {
            I2C_AcknowledgeConfig(SENSORS_I2Cx, DISABLE);   // 最后一个字节前关闭ACK
            I2C_GenerateSTOP(SENSORS_I2Cx, ENABLE);         // 发送STOP信号
        }

        I2CTimeout = I2CT_FLAG_TIMEOUT;

        while (!I2C_CheckEvent(SENSORS_I2Cx, I2C_EVENT_MASTER_BYTE_RECEIVED))
        {
            if ((I2CTimeout--) == 0) return I2C_TIMEOUT_UserCallback();
        }

        *pBuffer = I2C_ReceiveData(SENSORS_I2Cx);
        pBuffer++;
        NumByteToRead--;
    }

    I2C_AcknowledgeConfig(SENSORS_I2Cx, ENABLE);  // 重新使能ACK，为下次通信做准备
    return 1;
}
