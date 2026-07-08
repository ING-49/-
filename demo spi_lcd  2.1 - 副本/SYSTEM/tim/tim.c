#include "tim.h"	

#include "HX711.h"

#include "infusion.h"

int timecount=0;



/**
 * @brief  TIM5 定时器初始化
 * @param  arr: 自动重装载值（Period）
 * @param  psc: 预分频器值（Prescaler）
 * @note   定时频率 = 84MHz / (psc+1) / (arr+1)
 *         例如 arr=999, psc=8399 时：84M/8400/1000 = 10Hz = 100ms周期
 *         用于输液数据刷新（每100ms触发一次中断）
 * @retval 无
 */
void TIM5_Int_Init(u16 arr, u16 psc) {
    TIM_TimeBaseInitTypeDef TIM_TimeBaseStructure;
    NVIC_InitTypeDef NVIC_InitStructure;

    RCC_APB1PeriphClockCmd(RCC_APB1Periph_TIM5, ENABLE); // 使能 TIM5 时钟

    // 定时器 TIM5 初始化
    TIM_TimeBaseStructure.TIM_Period = arr;        // 自动重装载值
    TIM_TimeBaseStructure.TIM_Prescaler = psc;     // 预分频器
    TIM_TimeBaseStructure.TIM_ClockDivision = TIM_CKD_DIV1;
    TIM_TimeBaseStructure.TIM_CounterMode = TIM_CounterMode_Up;
    TIM_TimeBaseInit(TIM5, &TIM_TimeBaseStructure);

    TIM_ITConfig(TIM5, TIM_IT_Update, ENABLE);    // 允许更新中断

    // 中断优先级 NVIC 配置
    NVIC_InitStructure.NVIC_IRQChannel = TIM5_IRQn;
    NVIC_InitStructure.NVIC_IRQChannelPreemptionPriority = 0; // 抢占优先级
    NVIC_InitStructure.NVIC_IRQChannelSubPriority = 3;        // 子优先级
    NVIC_InitStructure.NVIC_IRQChannelCmd = ENABLE;
    NVIC_Init(&NVIC_InitStructure);

    TIM_Cmd(TIM5, ENABLE);  // 使能 TIM5
}

/**
 * @brief  TIM6 定时器初始化（系统核心时基）
 * @note   配置为1ms周期中断：
 *         系统时钟168MHz -> APB1=84MHz -> TIM6时钟=84MHz*2=168MHz（因APB1预分频>1）
 *         实际配置：84MHz / (999+1) / (83+1) = 1kHz = 1ms周期
 *         用于：
 *         1. 红外滴速检测（每1ms调用IR_Drip_Scan_1ms）
 *         2. PID控制时基
 *         3. 系统延时函数
 * @retval 无
 */
void TIM6_Int_Init(void)
{
    TIM_TimeBaseInitTypeDef TIM_TimeBaseStructure;
    NVIC_InitTypeDef NVIC_InitStructure;

    // 1. 使能 TIM6 时钟
    RCC_APB1PeriphClockCmd(RCC_APB1Periph_TIM6, ENABLE);

    // 2. 定时器基础配置
    // 84MHz / (999+1) / (83+1) = 1kHz -> 1ms周期
    TIM_TimeBaseStructure.TIM_Period = 83;          // 自动重装载值
    TIM_TimeBaseStructure.TIM_Prescaler = 999;        // 预分频器
    TIM_TimeBaseStructure.TIM_ClockDivision = TIM_CKD_DIV1;
    TIM_TimeBaseStructure.TIM_CounterMode = TIM_CounterMode_Up;
    TIM_TimeBaseInit(TIM6, &TIM_TimeBaseStructure);

    // 3. 开启定时器更新中断
    TIM_ITConfig(TIM6, TIM_IT_Update, ENABLE);

    // 4. 配置 NVIC (中断优先级)
    NVIC_InitStructure.NVIC_IRQChannel = TIM6_DAC_IRQn; // TIM6 与 DAC 共用中断向量
    NVIC_InitStructure.NVIC_IRQChannelPreemptionPriority = 0x00; // 最高抢占优先级
    NVIC_InitStructure.NVIC_IRQChannelSubPriority = 0x00;
    NVIC_InitStructure.NVIC_IRQChannelCmd = ENABLE;
    NVIC_Init(&NVIC_InitStructure);

    // 5. 开启定时器
    TIM_Cmd(TIM6, ENABLE);
}





/**
 * @brief  TIM5 定时器中断服务函数
 * @note   每100ms触发一次（由TIM5_Int_Init配置）
 *         1. 时间计数器递增（用于输液计时）
 *         2. 当系统运行标志is_running=1时，设置update_data标志
 *            通知主循环刷新输液数据显示和上传云端
 *         3. 清除中断标志位
 * @retval 无
 */
void TIM5_IRQHandler(void)
{
	if(TIM_GetITStatus(TIM5,TIM_IT_Update)!= RESET) //溢出中断
	{
        // 注意：这里读取的应该是“去皮”后的净重
        
        timecount++;
        // --- 核心：由定时器每100ms下达一次“刷新指令” ---
        if (flag.is_running == 1) {
            flag.update_data = 1; 
        }

        TIM_ClearITPendingBit(TIM5, TIM_IT_Update);
	}
	
}





/**
 * @brief  TIM2 编码器接口初始化（电机A位置反馈）
 * @note   配置PA1和PA5为TIM2的CH1和CH2编码器输入
 *         使用TI1和TI2双通道正交编码器模式，4倍频计数
 *         Period设为0xFFFFFFFF，支持大范围计数（有符号32位）
 *         适用于：电机A（抬腿电机）编码器读取
 * @retval 无
 */
void TIM2_Encoder_Init(void)
{
	RCC_APB1PeriphClockCmd(RCC_APB1Periph_TIM2, ENABLE);
	RCC_AHB1PeriphClockCmd(RCC_AHB1Periph_GPIOA,ENABLE); //使能GPIOA时钟
	
	GPIO_InitTypeDef GPIO_InitStructure;
	
	GPIO_InitStructure.GPIO_Pin = GPIO_Pin_5 | GPIO_Pin_1;
    GPIO_InitStructure.GPIO_Mode = GPIO_Mode_AF;           // 复用功能
    GPIO_InitStructure.GPIO_Speed = GPIO_Speed_100MHz;
    GPIO_InitStructure.GPIO_PuPd = GPIO_PuPd_UP;           // 上拉，防止浮空干扰
    GPIO_Init(GPIOA, &GPIO_InitStructure);
	
	// 3. 将引脚连接到 TIM2 的 AF 映射
    GPIO_PinAFConfig(GPIOA, GPIO_PinSource5, GPIO_AF_TIM2); // PA5 -> TIM2_CH1
    GPIO_PinAFConfig(GPIOA, GPIO_PinSource1, GPIO_AF_TIM2); // PA1 -> TIM2_CH2
		
	TIM_TimeBaseInitTypeDef TIM_TimeBaseInitStructure;
	TIM_TimeBaseInitStructure.TIM_ClockDivision = TIM_CKD_DIV1;
	TIM_TimeBaseInitStructure.TIM_CounterMode = TIM_CounterMode_Up;

	TIM_TimeBaseInitStructure.TIM_Period = 0xFFFFFFFF;		//ARR

	TIM_TimeBaseInitStructure.TIM_Prescaler = 1 - 1;		//PSC

	TIM_TimeBaseInitStructure.TIM_RepetitionCounter = 0;

	TIM_TimeBaseInit(TIM2, &TIM_TimeBaseInitStructure);

	

	TIM_ICInitTypeDef TIM_ICInitStructure;

	TIM_ICStructInit(&TIM_ICInitStructure);

	TIM_ICInitStructure.TIM_Channel = TIM_Channel_1;

	TIM_ICInitStructure.TIM_ICFilter = 0xF;

	TIM_ICInit(TIM2, &TIM_ICInitStructure);

	TIM_ICInitStructure.TIM_Channel = TIM_Channel_2;

	TIM_ICInitStructure.TIM_ICFilter = 0xF;

	TIM_ICInit(TIM2, &TIM_ICInitStructure);

	

	TIM_EncoderInterfaceConfig(TIM2, TIM_EncoderMode_TI12, TIM_ICPolarity_Rising, TIM_ICPolarity_Rising);

	

	TIM_Cmd(TIM2, ENABLE);

}

/**
 * @brief  TIM3 编码器接口初始化（电机B位置反馈）
 * @note   配置PB4和PB5为TIM3的CH1和CH2编码器输入
 *         使用TI1和TI2双通道正交编码器模式，4倍频计数
 *         Period设为0xFFFF，16位计数器（带自动溢出处理）
 *         适用于：电机B（翻身电机）编码器读取
 * @retval 无
 */
void TIM3_Encoder_Init(void)
{
	RCC_APB1PeriphClockCmd(RCC_APB1Periph_TIM3, ENABLE);
	RCC_AHB1PeriphClockCmd(RCC_AHB1Periph_GPIOB,ENABLE); //使能GPIOB时钟
	
	GPIO_InitTypeDef GPIO_InitStructure;
	
	GPIO_InitStructure.GPIO_Pin = GPIO_Pin_5 | GPIO_Pin_4;
    GPIO_InitStructure.GPIO_Mode = GPIO_Mode_AF;           // 复用功能
    GPIO_InitStructure.GPIO_Speed = GPIO_Speed_100MHz;
    GPIO_InitStructure.GPIO_PuPd = GPIO_PuPd_UP;           // 上拉，防止浮空干扰
    GPIO_Init(GPIOB, &GPIO_InitStructure);
	
	// 3. 将引脚连接到 TIM3 的 AF 映射
    GPIO_PinAFConfig(GPIOB, GPIO_PinSource4, GPIO_AF_TIM3); // PB4 -> TIM3_CH1
    GPIO_PinAFConfig(GPIOB, GPIO_PinSource5, GPIO_AF_TIM3); // PB5 -> TIM3_CH2

		

	TIM_TimeBaseInitTypeDef TIM_TimeBaseInitStructure;

	TIM_TimeBaseInitStructure.TIM_ClockDivision = TIM_CKD_DIV1;

	TIM_TimeBaseInitStructure.TIM_CounterMode = TIM_CounterMode_Up;

	TIM_TimeBaseInitStructure.TIM_Period = 0xFFFF;		//ARR

	TIM_TimeBaseInitStructure.TIM_Prescaler = 1 - 1;		//PSC

	TIM_TimeBaseInitStructure.TIM_RepetitionCounter = 0;

	TIM_TimeBaseInit(TIM3, &TIM_TimeBaseInitStructure);

	

	TIM_ICInitTypeDef TIM_ICInitStructure;

	TIM_ICStructInit(&TIM_ICInitStructure);

	TIM_ICInitStructure.TIM_Channel = TIM_Channel_1;

	TIM_ICInitStructure.TIM_ICFilter = 0xF;

	TIM_ICInit(TIM3, &TIM_ICInitStructure);

	TIM_ICInitStructure.TIM_Channel = TIM_Channel_2;

	TIM_ICInitStructure.TIM_ICFilter = 0xF;

	TIM_ICInit(TIM3, &TIM_ICInitStructure);

	

	TIM_EncoderInterfaceConfig(TIM3, TIM_EncoderMode_TI12, TIM_ICPolarity_Rising, TIM_ICPolarity_Rising);

	TIM_SetCounter(TIM3, 0);

	TIM_Cmd(TIM3, ENABLE);

}

/**
 * @brief  TIM4 编码器接口初始化（电机C位置反馈）
 * @note   配置PB6和PB7为TIM4的CH1和CH2编码器输入
 *         使用TI1和TI2双通道正交编码器模式，4倍频计数
 *         Period设为0xFFFF，16位计数器
 *         输入捕获滤波器设为0x0F（最大滤波），有效抑制电机抖动毛刺
 *         适用于：电机C（抬背电机）编码器读取
 * @retval 无
 */
void TIM4_Encoder_Init(void)
{
    GPIO_InitTypeDef GPIO_InitStructure;
    TIM_TimeBaseInitTypeDef TIM_TimeBaseInitStructure;
    TIM_ICInitTypeDef TIM_ICInitStructure;

    // 1. 使能时钟
    RCC_APB1PeriphClockCmd(RCC_APB1Periph_TIM4, ENABLE);
    RCC_AHB1PeriphClockCmd(RCC_AHB1Periph_GPIOB, ENABLE); 

    

    // 2. GPIO 配置：PB6 (CH1) 和 PB7 (CH2)

    GPIO_InitStructure.GPIO_Pin = GPIO_Pin_6 | GPIO_Pin_7;

    GPIO_InitStructure.GPIO_Mode = GPIO_Mode_AF;           // 复用功能

    GPIO_InitStructure.GPIO_Speed = GPIO_Speed_100MHz;

    GPIO_InitStructure.GPIO_PuPd = GPIO_PuPd_UP;           // 上拉

    GPIO_Init(GPIOB, &GPIO_InitStructure);

    

    // 3. 将引脚连接到 TIM4 的 AF 映射

    GPIO_PinAFConfig(GPIOB, GPIO_PinSource6, GPIO_AF_TIM4); 

    GPIO_PinAFConfig(GPIOB, GPIO_PinSource7, GPIO_AF_TIM4); 

        

    // 4. 时基单元配置

    TIM_TimeBaseInitStructure.TIM_ClockDivision = TIM_CKD_DIV1;

    TIM_TimeBaseInitStructure.TIM_CounterMode = TIM_CounterMode_Up;

    TIM_TimeBaseInitStructure.TIM_Period = 0xFFFF;         // 65535，方便处理正负溢出

    TIM_TimeBaseInitStructure.TIM_Prescaler = 0;           // 不分频

    TIM_TimeBaseInitStructure.TIM_RepetitionCounter = 0;

    TIM_TimeBaseInit(TIM4, &TIM_TimeBaseInitStructure);

    

    // 5. 输入捕获配置 (设置滤波器防止毛刺)

    TIM_ICStructInit(&TIM_ICInitStructure);

    TIM_ICInitStructure.TIM_Channel = TIM_Channel_1;

    TIM_ICInitStructure.TIM_ICFilter = 0x0F;               // 滤波强度最大

    TIM_ICInit(TIM4, &TIM_ICInitStructure);

    

    TIM_ICInitStructure.TIM_Channel = TIM_Channel_2;

    TIM_ICInitStructure.TIM_ICFilter = 0x0F;

    TIM_ICInit(TIM4, &TIM_ICInitStructure);

    

    // 6. 配置编码器接口：使用 TI1 和 TI2，且两路都在上升沿计数 (4倍频)

    TIM_EncoderInterfaceConfig(TIM4, TIM_EncoderMode_TI12, TIM_ICPolarity_Rising, TIM_ICPolarity_Rising);

    

    // 7. 计数器清零并启动

    TIM_SetCounter(TIM4, 0);

    TIM_Cmd(TIM4, ENABLE);

}



/**
 * @brief  TIM1 互补PWM输出初始化（三相半桥电机驱动）
 * @param  arr: 自动重装载值，决定PWM频率
 * @param  psc: 预分频器值
 * @note   PWM频率 = 168MHz / (psc+1) / (arr+1)
 *         配置三路互补PWM（CH1/CH2/CH3），带死区插入
 *         引脚分配：
 *         - PA8  -> CH1  (主输出)
 *         - PB13 -> CH1N (互补输出)
 *         - PE11 -> CH2  (主输出)
 *         - PB0  -> CH2N (互补输出)
 *         - PE13 -> CH3  (主输出)
 *         - PB1  -> CH3N (互补输出)
 *         死区时间：0x80（约1.5us，防止上下桥臂直通短路）
 *         用于：驱动三相无刷直流电机或三个独立H桥
 * @retval 无
 */
void TIM1_Complementary_PWM_Init(u16 arr, u16 psc)  
{
    GPIO_InitTypeDef GPIO_InitStructure;
    TIM_TimeBaseInitTypeDef  TIM_TimeBaseStructure;
    TIM_OCInitTypeDef  TIM_OCInitStructure;
    TIM_BDTRInitTypeDef TIM_BDTRInitStructure;

    // 1. 开启时钟 (确保 GPIOE 也开启了)
    RCC_APB2PeriphClockCmd(RCC_APB2Periph_TIM1, ENABLE);   
    RCC_AHB1PeriphClockCmd(RCC_AHB1Periph_GPIOA | RCC_AHB1Periph_GPIOB | RCC_AHB1Periph_GPIOE, ENABLE);



    // 2. GPIO 统一配置

    GPIO_InitStructure.GPIO_Mode = GPIO_Mode_AF;

    GPIO_InitStructure.GPIO_Speed = GPIO_Speed_100MHz;

    GPIO_InitStructure.GPIO_OType = GPIO_OType_PP;

    GPIO_InitStructure.GPIO_PuPd = GPIO_PuPd_UP;



    GPIO_InitStructure.GPIO_Pin = GPIO_Pin_8; 

    GPIO_Init(GPIOA, &GPIO_InitStructure); // PA8



    GPIO_InitStructure.GPIO_Pin = GPIO_Pin_13 | GPIO_Pin_0 | GPIO_Pin_1;

    GPIO_Init(GPIOB, &GPIO_InitStructure); // PB13, PB0, PB1



    GPIO_InitStructure.GPIO_Pin = GPIO_Pin_11 | GPIO_Pin_13;

    GPIO_Init(GPIOE, &GPIO_InitStructure); // PE11, PE13



    // 3. 映射 (AF1)

    GPIO_PinAFConfig(GPIOA, GPIO_PinSource8,  GPIO_AF_TIM1); 

    GPIO_PinAFConfig(GPIOB, GPIO_PinSource13, GPIO_AF_TIM1); 

    GPIO_PinAFConfig(GPIOE, GPIO_PinSource11, GPIO_AF_TIM1); 

    GPIO_PinAFConfig(GPIOB, GPIO_PinSource0,  GPIO_AF_TIM1); 

    GPIO_PinAFConfig(GPIOE, GPIO_PinSource13, GPIO_AF_TIM1); 

    GPIO_PinAFConfig(GPIOB, GPIO_PinSource1,  GPIO_AF_TIM1); 



    // 4. 时基

    TIM_TimeBaseStructure.TIM_Prescaler = psc;

    TIM_TimeBaseStructure.TIM_CounterMode = TIM_CounterMode_Up; 

    TIM_TimeBaseStructure.TIM_Period = arr;

    TIM_TimeBaseStructure.TIM_ClockDivision = TIM_CKD_DIV1;

    TIM_TimeBaseStructure.TIM_RepetitionCounter = 0;           

    TIM_TimeBaseInit(TIM1, &TIM_TimeBaseStructure);



    // 5. 通道配置

    TIM_OCInitStructure.TIM_OCMode = TIM_OCMode_PWM1;

    TIM_OCInitStructure.TIM_OutputState = TIM_OutputState_Enable;   

    TIM_OCInitStructure.TIM_OutputNState = TIM_OutputNState_Enable; 

    TIM_OCInitStructure.TIM_Pulse = arr / 2;                        

    TIM_OCInitStructure.TIM_OCPolarity = TIM_OCPolarity_High;       

    TIM_OCInitStructure.TIM_OCNPolarity = TIM_OCNPolarity_High;     

    TIM_OCInitStructure.TIM_OCIdleState = TIM_OCIdleState_Reset;

    TIM_OCInitStructure.TIM_OCNIdleState = TIM_OCNIdleState_Reset;

    

    // --- 核心：必须分别初始化三个通道 ---

    TIM_OC1Init(TIM1, &TIM_OCInitStructure); 

    TIM_OC2Init(TIM1, &TIM_OCInitStructure); 

    TIM_OC3Init(TIM1, &TIM_OCInitStructure); 



    // 6. 死区 (BDTR)

    TIM_BDTRInitStructure.TIM_OSSRState = TIM_OSSRState_Enable;

    TIM_BDTRInitStructure.TIM_OSSIState = TIM_OSSIState_Enable;

    TIM_BDTRInitStructure.TIM_LOCKLevel = TIM_LOCKLevel_1;

    TIM_BDTRInitStructure.TIM_DeadTime = 0x80;                     

    TIM_BDTRInitStructure.TIM_Break = TIM_Break_Disable;           

    TIM_BDTRInitStructure.TIM_AutomaticOutput = TIM_AutomaticOutput_Enable;

    TIM_BDTRConfig(TIM1, &TIM_BDTRInitStructure);



    // 7. 预装载

    TIM_OC1PreloadConfig(TIM1, TIM_OCPreload_Enable);

    TIM_OC2PreloadConfig(TIM1, TIM_OCPreload_Enable);

    TIM_OC3PreloadConfig(TIM1, TIM_OCPreload_Enable);

    

    TIM_Cmd(TIM1, ENABLE);



    // 8. 主输出使能

    TIM_CtrlPWMOutputs(TIM1, ENABLE);

}



/**
 * @brief  获取TIM2编码器当前计数值并清零
 * @note   读取电机A（抬腿电机）编码器脉冲数
 *         编码器模式为4倍频，每转脉冲数=编码器线数*4
 *         读取后立即清零，用于测量单位时间内的转速
 * @retval 编码器计数值（有符号32位，正转递增，反转递减）
 */
int32_t TIM2_Encoder_Get(void)
{
	int32_t Temp;
	Temp = TIM_GetCounter(TIM2);
	TIM_SetCounter(TIM2, 0);
	return Temp;
}

/**
 * @brief  获取TIM3编码器当前计数值并清零
 * @note   读取电机B（翻身电机）编码器脉冲数
 *         编码器模式为4倍频
 *         读取后立即清零，用于测量单位时间内的转速
 * @retval 编码器计数值（有符号16位扩展为32位，正转递增，反转递减）
 */
int32_t TIM3_Encoder_Get(void)
{
	int32_t Temp;
	Temp = TIM_GetCounter(TIM3);
	TIM_SetCounter(TIM3, 0);
	return Temp;
}

/**
 * @brief  获取TIM4编码器当前计数值并清零
 * @note   读取电机C（抬背电机）编码器脉冲数
 *         编码器模式为4倍频
 *         读取后立即清零，用于测量单位时间内的转速
 * @retval 编码器计数值（有符号16位扩展为32位，正转递增，反转递减）
 */
int32_t TIM4_Encoder_Get(void)
{
	int32_t Temp;
	Temp = TIM_GetCounter(TIM4);
	TIM_SetCounter(TIM4, 0);
	return Temp;
}





