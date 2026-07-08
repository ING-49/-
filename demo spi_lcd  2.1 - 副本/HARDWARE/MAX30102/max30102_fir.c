#include "max30102_fir.h"

#define BLOCK_SIZE      1   /* 每次处理的数据块大小（逐点处理） */
#define NUM_TAPS        29  /* FIR滤波器抽头（系数）个数，决定滤波器阶数 */

uint32_t blockSize = BLOCK_SIZE;
uint32_t numBlocks = BLOCK_SIZE;
arm_fir_instance_f32 S_ir, S_red;  /* CMSIS-DSP FIR滤波器实例：分别用于IR和RED通道 */
static float firStateF32_ir[BLOCK_SIZE + NUM_TAPS - 1];   /* IR通道滤波器状态缓冲区 */
static float firStateF32_red[BLOCK_SIZE + NUM_TAPS - 1];  /* RED通道滤波器状态缓冲区 */

/* 低通FIR滤波器系数，通过MATLAB fdatool设计生成
 * 特性：29阶对称FIR，截止频率约5Hz，用于滤除心率信号中的高频噪声
 * 适用：MAX30102采样率200Hz时，保留有效心率信号（0.5~4Hz），抑制工频干扰 */
const float firCoeffs32LP[NUM_TAPS] = {
    -0.001542701735f, -0.002211477375f, -0.003286228748f, -0.00442651147f, -0.004758632276f,
    -0.003007677384f,  0.002192312852f,  0.01188309677f,  0.02637642808f,  0.04498152807f,
     0.06596207619f,   0.0867607221f,   0.1044560149f,   0.1163498312f,   0.1205424443f,
     0.1163498312f,   0.1044560149f,   0.0867607221f,  0.06596207619f,  0.04498152807f,
     0.02637642808f,  0.01188309677f, 0.002192312852f, -0.003007677384f, -0.004758632276f,
    -0.00442651147f, -0.003286228748f, -0.002211477375f, -0.001542701735f
};

/**
 * @brief  初始化MAX30102的FIR数字低通滤波器
 * @note   分别初始化IR和RED两个通道的CMSIS-DSP FIR滤波器实例
 *         使用29阶对称FIR低通系数，截止频率约5Hz
 * @retval 无
 */
void max30102_fir_init(void)
{
    arm_fir_init_f32(&S_ir, NUM_TAPS, (float32_t *)&firCoeffs32LP[0], &firStateF32_ir[0], blockSize);
    arm_fir_init_f32(&S_red, NUM_TAPS, (float32_t *)&firCoeffs32LP[0], &firStateF32_red[0], blockSize);
}

/**
 * @brief  对IR红外光数据进行FIR低通滤波
 * @param  input: 输入数据指针（原始IR数据）
 * @param  output: 输出数据指针（滤波后的IR数据）
 * @note   使用CMSIS-DSP库的arm_fir_f32函数进行高效滤波
 *         滤波后可去除高频噪声，保留脉搏波信号
 * @retval 无
 */
void ir_max30102_fir(float *input, float *output)
{
    arm_fir_f32(&S_ir, input, output, blockSize);
}

/**
 * @brief  对RED红光数据进行FIR低通滤波
 * @param  input: 输入数据指针（原始RED数据）
 * @param  output: 输出数据指针（滤波后的RED数据）
 * @note   使用CMSIS-DSP库的arm_fir_f32函数进行高效滤波
 *         RED数据主要用于SpO2计算，滤波可提高R值精度
 * @retval 无
 */
void red_max30102_fir(float *input, float *output)
{
    arm_fir_f32(&S_red, input, output, blockSize);
}
