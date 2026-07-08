#include "max30102.h"
#include "bsp_i2c.h"
#include "bsp_exti.h"
#include "delay.h"

/**
 * @brief  MAX30102 I2C写寄存器
 * @param  reg_adder: 寄存器地址
 * @param  data: 要写入的数据
 * @retval 无
 */
void max30102_i2c_write(uint8_t reg_adder, uint8_t data)
{
    I2C_ByteWrite(data, reg_adder);
}

/**
 * @brief  MAX30102 I2C读寄存器
 * @param  reg_adder: 寄存器地址
 * @param  pdata: 读取数据存放缓冲区指针
 * @param  data_size: 要读取的数据字节数
 * @retval 无
 */
void max30102_i2c_read(uint8_t reg_adder, uint8_t *pdata, uint8_t data_size)
{
    I2C_BufferRead(pdata, reg_adder, data_size);
}

/**
 * @brief  MAX30102 初始化
 * @note   配置流程：
 *         1. 初始化I2C总线和中断GPIO
 *         2. 软复位模块
 *         3. 配置中断使能（FIFO几乎满、新数据就绪、环境光溢出、上电就绪）
 *         4. 清空FIFO读写指针
 *         5. 配置FIFO（4次采样平均，FIFO满时循环，几乎满阈值=15）
 *         6. 设置为SpO2模式（同时开启IR和RED LED）
 *         7. 配置SpO2参数（ADC分辨率15.63pA，采样率200Hz，脉冲宽度215us）
 *         8. 设置LED电流强度
 *         9. 清除中断状态
 */
void max30102_init(void)
{
    uint8_t data;

    I2C_Bus_Init();
    delay_ms(500);

    max30102_int_gpio_init();

    max30102_i2c_write(MODE_CONFIGURATION, 0x40);   /* reset */
    delay_ms(5);

    max30102_i2c_write(INTERRUPT_ENABLE1, 0xE0);    /* FIFO almost full, new data ready, ALC overflow, power ready */
    max30102_i2c_write(INTERRUPT_ENABLE2, 0x00);    /* internal temperature ready */

    max30102_i2c_write(FIFO_WR_POINTER, 0x00);
    max30102_i2c_write(FIFO_OV_COUNTER, 0x00);
    max30102_i2c_write(FIFO_RD_POINTER, 0x00);      /* clear pointers */

    max30102_i2c_write(FIFO_CONFIGURATION, 0x4F);   /* sample averaging(4), FIFO rolls on full, FIFO almost full=15 */

    max30102_i2c_write(MODE_CONFIGURATION, 0x03);   /* SpO2 mode */

    max30102_i2c_write(SPO2_CONFIGURATION, 0x2A);   /* ADC:15.63pA, sample rate:200Hz, pulse width:215us */

    max30102_i2c_write(LED1_PULSE_AMPLITUDE, 0x2F); /* IR LED current */
    max30102_i2c_write(LED2_PULSE_AMPLITUDE, 0x2F); /* RED LED current */

    max30102_i2c_write(TEMPERATURE_CONFIG, 0x01);   /* temp enable */

    max30102_i2c_read(INTERRUPT_STATUS1, &data, 1);
    max30102_i2c_read(INTERRUPT_STATUS2, &data, 1);  /* clear status */
}

/**
 * @brief  读取MAX30102的FIFO数据
 * @param  output_data: 输出数据指针，output_data[0]=IR数据, output_data[1]=RED数据
 * @note   FIFO中每个样本6字节：IR(3字节) + RED(3字节)，每个数据有效位18位
 * @retval 无
 */
void max30102_fifo_read(float *output_data)
{
    uint8_t receive_data[6];
    uint32_t data[2];

    max30102_i2c_read(FIFO_DATA, receive_data, 6);

    data[0] = ((receive_data[0] << 16 | receive_data[1] << 8 | receive_data[2]) & 0x03FFFF);
    data[1] = ((receive_data[3] << 16 | receive_data[4] << 8 | receive_data[5]) & 0x03FFFF);

    *output_data = (float)data[0];
    *(output_data + 1) = (float)data[1];
}

/**
 * @brief  计算心率（HR）
 * @param  input_data: 输入数据缓冲区指针（IR或RED数据）
 * @param  cache_nums: 缓存的数据点数
 * @retval 心率值（BPM，次/分钟），计算失败返回0
 * @note   算法原理：
 *         1. 计算输入数据的平均值作为阈值
 *         2. 找到数据从阈值上方穿到下方的两个相邻点（心跳特征点）
 *         3. 计算两个特征点之间的时间间隔（采样点数）
 *         4. 心率 = 3000 / 间隔点数（假设采样率200Hz，3000=60*200/4，4倍频修正）
 *         5. 对结果进行合法性判断（14<间隔<100，对应心率30~214BPM）
 */
uint16_t max30102_getHeartRate(float *input_data, uint16_t cache_nums)
{
    float input_data_sum_aver = 0;
    uint16_t i, temp;

    for (i = 0; i < cache_nums; i++)
    {
        input_data_sum_aver += *(input_data + i);
    }
    input_data_sum_aver = input_data_sum_aver / cache_nums;

    for (i = 0; i < cache_nums; i++)
    {
        if ((*(input_data + i) > input_data_sum_aver) && (*(input_data + i + 1) < input_data_sum_aver))
        {
            temp = i;
            break;
        }
    }
    i++;

    for (; i < cache_nums; i++)
    {
        if ((*(input_data + i) > input_data_sum_aver) && (*(input_data + i + 1) < input_data_sum_aver))
        {
            temp = i - temp;
            break;
        }
    }

    if ((temp > 14) && (temp < 100))
    {
        return 3000 / temp;
    }
    else
    {
        return 0;
    }
}

/**
 * @brief  计算血氧饱和度（SpO2）
 * @param  ir_input_data: IR红外光数据缓冲区指针
 * @param  red_input_data: RED红光数据缓冲区指针
 * @param  cache_nums: 缓存的数据点数
 * @retval 血氧饱和度百分比（%），典型范围95~100%
 * @note   算法原理（R值法）：
 *         1. 分别找出IR和RED数据的最大值和最小值（交流分量峰峰值）
 *         2. 计算R值：R = (IR_max - IR_min) * RED_min / ((RED_max - RED_min) * IR_min)
 *         3. 通过经验二次拟合公式计算SpO2：
 *            SpO2 = -45.060 * R^2 + 30.354 * R + 94.845
 *         4. 该公式基于大量临床数据拟合，适用于特定LED波长配置
 */
float max30102_getSpO2(float *ir_input_data, float *red_input_data, uint16_t cache_nums)
{
    float ir_max = *ir_input_data, ir_min = *ir_input_data;
    float red_max = *red_input_data, red_min = *red_input_data;
    float R;
    uint16_t i;

    for (i = 1; i < cache_nums; i++)
    {
        if (ir_max < *(ir_input_data + i))
            ir_max = *(ir_input_data + i);
        if (ir_min > *(ir_input_data + i))
            ir_min = *(ir_input_data + i);
        if (red_max < *(red_input_data + i))
            red_max = *(red_input_data + i);
        if (red_min > *(red_input_data + i))
            red_min = *(red_input_data + i);
    }

    R = ((ir_max - ir_min) * red_min) / ((red_max - red_min) * ir_min);
    return ((-45.060f) * R * R + 30.354f * R + 94.845f);
}
