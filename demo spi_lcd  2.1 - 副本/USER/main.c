#include "sys.h"
#include "delay.h"
#include "usart.h"
#include "led.h"
#include "st7789.h"
#include "HX711.h"
#include "mydwt.h"
#include "infusion.h"
#include "tim.h"
#include "pid.h"
#include "bsp_i2c.h"
#include "bsp_exti.h"
#include "max30102.h"
#include "max30102_fir.h"
#include <math.h>
#include <stdlib.h>
#include <string.h>


// 外部设备(已禁用)
// #include "esp8266.h"

/* ===================== 全局变量 ===================== */

// 电机编码器累计位置，用于闭环控制
volatile int32_t location_a = 0; // 电机A累计脉冲
volatile int32_t location_b = 0; // 电机B累计脉冲
volatile int32_t location_c = 0; // 电机C累计脉冲

// 电机实时速度，每1ms读取编码器变化量
int16_t speed_a = 0, speed_b = 0, speed_c = 0;

// 系统模式控制：i=0 输液模式，i=1 手动电机控制模式
int i = 0;

// 当前选中的电机编号：1=A, 2=B, 0=C，循环切换
int moto_set = 0;

// 输液袋皮重，空袋时称重的重量
float Weight_Bag = 95.0f;

// 当前剩余液体重量，单位：克
float current_liquid = 0;

// 电机当前角度，0~30度，每次5度，上电初始为0度，无绝对零位
int motor1_angle = 0; // 电机A当前角度
int motor2_angle = 0; // 电机B当前角度
int motor3_angle = 0; // 电机C当前角度

/* ----------------- MAX30102 心率血氧模块 ----------------- */
#define CACHE_NUMS          300
#define PPG_DATA_THRESHOLD  100000
#define HR_MIN_VALID        30
#define HR_MAX_VALID        180
#define SPO2_MIN_VALID      80.0f
#define SPO2_MAX_VALID      100.0f
#define HR_SMOOTH_SIZE      5
#define SPO2_SMOOTH_SIZE    5
#define HR_JUMP_LIMIT       20

uint8_t max30102_int_flag = 0;
uint8_t finger_detected = 0;
float ppg_data_cache_RED[CACHE_NUMS] = {0};
float ppg_data_cache_IR[CACHE_NUMS] = {0};

float hr_history[HR_SMOOTH_SIZE] = {0};
float spo2_history[SPO2_SMOOTH_SIZE] = {0};
uint8_t hr_history_index = 0;
uint8_t spo2_history_index = 0;
uint8_t hr_history_count = 0;
uint8_t spo2_history_count = 0;

static float smooth_average(float *data, uint8_t count, uint8_t size)
{
    float sum = 0;
    uint8_t j;
    for (j = 0; j < count; j++)
    {
        sum += data[j];
    }
    if (count > 0)
        return sum / count;
    return 0;
}

static void clear_history(void)
{
    uint8_t j;
    for (j = 0; j < HR_SMOOTH_SIZE; j++)
        hr_history[j] = 0;
    for (j = 0; j < SPO2_SMOOTH_SIZE; j++)
        spo2_history[j] = 0;
    hr_history_index = 0;
    spo2_history_index = 0;
    hr_history_count = 0;
    spo2_history_count = 0;
}

/* ----------------- USART6 接收控制区 ----------------- */
// USART6 接收缓冲区 - 用于接收移动/护理床等远程控制指令
// (USART6_RX_BUF_SIZE 在 usart.h 中定义)
uint8_t usart6_rx_buf[USART6_RX_BUF_SIZE] = {0}; // 接收缓冲区
volatile uint16_t usart6_rx_len = 0;             // 当前接收长度
volatile uint8_t usart6_rx_ready = 0;            // 接收完成标志

// 电机目标位置限制：0~30度，每次5度
// A电机5度 = 1000脉冲，B/C电机5度 = 3700脉冲
#define MOTOR_A_STEP        1000
#define MOTOR_B_STEP        3700
#define MOTOR_C_STEP        3700
#define MOTOR_A_MAX_PULSE   6000   // A电机30度 = 6 * 1000
#define MOTOR_B_MAX_PULSE   22200  // B电机30度 = 6 * 3700
#define MOTOR_C_MAX_PULSE   22200  // C电机30度 = 6 * 3700

/**
 * @brief  解析 USART6 发来的 MOTOR_TARGETS 绝对角度指令
 * @note   支持格式：MOTOR_TARGETS:A=5,B=0,C=0\r\n
 *         返回 A/B/C 三个电机的目标绝对角度（0~30，5的倍数）
 * @retval 1=解析成功，0=格式错误
 */
static int Parse_Motor_Targets(const char *buf, int *target_a, int *target_b, int *target_c)
{
    const char *p;

    *target_a = 0;
    *target_b = 0;
    *target_c = 0;

    if (strncmp(buf, "MOTOR_TARGETS:", 14) != 0)
        return 0;

    p = buf + 14;

    // 解析 A=...
    if ((p = strstr(p, "A=")) == NULL)
        return 0;
    p += 2;
    *target_a = atoi(p);

    // 解析 B=...
    if ((p = strstr(p, "B=")) == NULL)
        return 0;
    p += 2;
    *target_b = atoi(p);

    // 解析 C=...
    if ((p = strstr(p, "C=")) == NULL)
        return 0;
    p += 2;
    *target_c = atoi(p);

    return 1;
}

/**
 * @brief  TIM6 定时器中断服务函数 - 1ms周期控制函数
 * @note   每1ms执行一次，完成：
 *         1. 读取编码器变化量并累计位置
 *         2. 执行PID控制更新PWM输出
 *         3. 红外滴速扫描
 */
void TIM6_DAC_IRQHandler(void)
{
    if (TIM_GetITStatus(TIM6, TIM_IT_Update) != RESET)
    {
        // --- 电机A PID控制：读取编码器变化量、累计位置、PID计算、输出PWM ---
        speed_a = TIM2_Encoder_Get();      // 读取电机A编码器变化量
        location_a += speed_a;             // 累计电机A位置（带方向）
        Motor_A.Current = location_a;      // 设置PID当前值
        Update_Motor_PWM(&Motor_A);        // 执行PID计算并输出PWM

        // --- 电机B PID控制 ---
        speed_b = TIM3_Encoder_Get();      // 读取电机B编码器变化量
        location_b += speed_b;             // 累计电机B位置
        Motor_B.Current = location_b;      // 设置PID当前值
        Update_Motor_PWM(&Motor_B);        // 执行PID计算并输出PWM

        // --- 电机C PID控制 ---
        speed_c = TIM4_Encoder_Get();      // 读取电机C编码器变化量
        location_c += speed_c;             // 累计电机C位置
        Motor_C.Current = location_c;      // 设置PID当前值
        Update_Motor_PWM(&Motor_C);        // 执行PID计算并输出PWM

		IR_Drip_Scan_1ms();                 // 红外滴速检测（1ms周期）
		
        TIM_ClearITPendingBit(TIM6, TIM_IT_Update); // 清除中断标志位，准备下一次中断
    }
}


/**
 * @brief  系统主函数
 * @note   初始化流程：
 *         1. 使能FPU浮点运算
 *         2. 初始化各硬件模块（称重、红外、定时器、串口、PWM等）
 *         3. 初始化MAX30102心率血氧模块
 *         4. 进行称重校准，获取稳定去皮值
 *         5. 进入主循环
 *         6. 主循环处理串口屏指令、输液监测、K230通信、心率检测、USART6远程指令
 */
int main(void)
{ 
	// 开启FPU浮点运算支持，使能CP10/CP11协处理器
    SCB->CPACR |= ((3UL << 10*2) | (3UL << 11*2)); // 使能FPU
	
	/* ---------------- MAX30102 局部变量 ---------------- */
	uint16_t cache_counter = 0;          // PPG数据缓存计数器
	float max30102_data[2], fir_output[2]; // 原始数据和滤波后数据
	float hr_avg = 0;                    // 心率平均值
	float spo2_avg = 0;                  // 血氧平均值
	
	/* ---------------- 硬件初始化 ---------------- */
	Init_HX711pin();       // 初始化HX711称重模块引脚
	sigDWT_Init(168000000);// 初始化DWT定时器，168MHz系统时钟，提供us级延时
	IR_Drip_Init();        // 初始化红外滴速检测（PE2引脚，外部输入）
	TIM6_Int_Init();       // 初始化TIM6定时器中断，1ms周期，PID控制定时器
	TIM5_Int_Init(1000,8400); // 初始化TIM5定时器中断，100ms周期，输液数据刷新
	TIM2_Encoder_Init();   // 初始化TIM2编码器模式，电机A位置反馈
	TIM3_Encoder_Init();   // 初始化TIM3编码器模式，电机B位置反馈
	TIM4_Encoder_Init();   // 初始化TIM4编码器模式，电机C位置反馈
	
	/* ---------------- 串口初始化 ---------------- */
	uart3_init(115200);    // 初始化USART3，串口屏通信（PB10/PB11）
	uart2_init(115200);    // 初始化USART2，原WiFi模块ESP8266（已禁用）
	uart3_dma_init();      // 初始化USART3 DMA发送（串口屏数据通过DMA发送）
	uart2_dma_init();      // 初始化USART2 DMA（WiFi模块，已禁用）
	uart_init(115200);     // 初始化USART1，调试串口（PA9/PA10，连接USB转TTL）
	uart4_init(115200);    // 初始化UART4，K230视觉模块通信（PC10/PC11）
	uart6_init(115200);    // 初始化USART6，上传移动/护理床数据（PC6/PC7）
	
	GPIO_SD_Init();        // 初始化GPIO（蜂鸣器、指示灯等）
	
	/* ---------------- 传感器初始化 ---------------- */
	max30102_init();       // 初始化MAX30102心率血氧传感器（I2C1，PB8/PB9）
	max30102_fir_init();   // 初始化FIR数字滤波器，对PPG信号滤波
	
	/* ---------------- 称重校准 ---------------- */
	Get_Maopi();           // 第一次获取称重模块零点（去皮）
	sigDWT_Delay_ms(1000); // 延时1秒等待传感器稳定

	Get_Maopi();           // 第二次获取零点（确保校准准确）
	
	/* ---------------- PWM初始化 ---------------- */
	TIM1_Complementary_PWM_Init(1049, 15); // 初始化TIM1互补PWM，10kHz频率，驱动电机
	
	// WiFi功能已禁用，原ESP8266相关代码已注释掉
	// lcd_send_string_dma ("t8.txt", "WIFI 连接中");
    // while(esp8266_connect_sever() != 0)
    // {
    //     lcd_send_string_dma ("t8.txt", "连接失败，2秒后重试...");
    //     sigDWT_Delay_ms(2000);
    // }
    // lcd_send_string_dma ("t8.txt", "WIFI 已连接");
	
	lcd_send_string_dma ("t8.txt", "系统就绪");
	
//    Esp_Data_sent(sensor_temp, sensor_data1, sensor_data2);
	
	while(1)
	{
		// 1. 串口屏指令处理（最高优先级）
		if (frame_received == END_FRAME_FLAG) {
			switch (command) {
				case '1': // 选择电机
				if (i == 1) {
					moto_set++;
					if (moto_set % 3 == 1) {
						lcd_send_string_dma("t0.txt", "Motor A");
					} else if (moto_set % 3 == 2) {
						lcd_send_string_dma("t0.txt", "Motor B");
					} else if (moto_set % 3 == 0) {
						lcd_send_string_dma("t0.txt", "Motor C");
					}
				}
				break;

				case '2': // 顺时针/正转（+5度）
		{
			int send_a = 0, send_b = 0, send_c = 0;
			int moved = 0;
			if (cloud_cmd_flag)
			{
				// 云端/K230 指令：固定控制 B 电机 +3700（约 +5度）
				if (motor2_angle < 30)
				{
					Motor_B.Target += MOTOR_B_STEP;
					motor2_angle += 5;
					send_b = motor2_angle;
					moved = 1;
				}
				cloud_cmd_flag = 0;
			}
			else if (i == 1)
			{
				// 本地串口屏指令：根据当前选中的电机更新目标值
				if (moto_set % 3 == 1)
				{
					if (motor1_angle < 30)
					{
						Motor_A.Target += MOTOR_A_STEP;
						motor1_angle += 5;
						send_a = motor1_angle;
						moved = 1;
					}
				}
				else if (moto_set % 3 == 2)
				{
					if (motor2_angle < 30)
					{
						Motor_B.Target += MOTOR_B_STEP;
						motor2_angle += 5;
						send_b = motor2_angle;
						moved = 1;
					}
				}
				else if (moto_set % 3 == 0)
				{
					if (motor3_angle < 30)
					{
						Motor_C.Target += MOTOR_C_STEP;
						motor3_angle += 5;
						send_c = motor3_angle;
						moved = 1;
					}
				}
			}
			if (moved)
			{
				Usart6_Printf("MOTOR_TARGETS:A=%d,B=%d,C=%d\r\n", send_a, send_b, send_c);
			}
		}
		break;

		case '3': // 逆时针/反转（-5度）
		{
			int send_a = 0, send_b = 0, send_c = 0;
			int moved = 0;
			if (cloud_cmd_flag)
			{
				// 云端/K230 指令：固定控制 B 电机 -3700（约 -5度）
				if (motor2_angle > 0)
				{
					Motor_B.Target -= MOTOR_B_STEP;
					motor2_angle -= 5;
					send_b = motor2_angle;
					moved = 1;
				}
				cloud_cmd_flag = 0;
			}
			else if (i == 1)
			{
				// 本地串口屏指令：根据当前选中的电机更新目标值
				if (moto_set % 3 == 1)
				{
					if (motor1_angle > 0)
					{
						Motor_A.Target -= MOTOR_A_STEP;
						motor1_angle -= 5;
						send_a = motor1_angle;
						moved = 1;
					}
				}
				else if (moto_set % 3 == 2)
				{
					if (motor2_angle > 0)
					{
						Motor_B.Target -= MOTOR_B_STEP;
						motor2_angle -= 5;
						send_b = motor2_angle;
						moved = 1;
					}
				}
				else if (moto_set % 3 == 0)
				{
					if (motor3_angle > 0)
					{
						Motor_C.Target -= MOTOR_C_STEP;
						motor3_angle -= 5;
						send_c = motor3_angle;
						moved = 1;
					}
				}
			}
			if (moved)
			{
				Usart6_Printf("MOTOR_TARGETS:A=%d,B=%d,C=%d\r\n", send_a, send_b, send_c);
			}
		}
		break;

			case '5': // 切换系统模式（手动模式 i=1 / 输液模式 i=0）
				if (i == 0) {
					i = 1;               // 切换到手动电机控制模式
					flag.is_running = 0; // 强制停止输液逻辑，防止冲突
					lcd_send_string_dma ("t14.txt", "MANUAL");
				} else {
					i = 0;               // 切换到输液准备模式
					lcd_send_string_dma ("t14.txt", "RUNNING");
				}
				break;

			case '6': // 开始输液
				// 仅在输液模式(i == 0)下，重新开始才有效
					if (i == 0) {
							flag.is_running = 1;
							
//							
//							float temp_total = 0;
//							for(int k=0; k<10; k++) { // 连续取10次取平均，确保初始值准确
//								Get_Weight();
//								temp_total += Weight_Shiwu; 
//								
//							}
							
							// 快速采样50次并延时，让称重读数稳定
							for(int k=0; k<50; k++) { Get_Weight(); sigDWT_Delay_ms(1); } 

							// 初始液体重量 = 当前50次稳定称重值 - 空袋皮重
							MyInfusion.initial_liquid_weight = Weight_Shiwu - Weight_Bag;
					


							max_percentage_float = 0; 
							timecount = 0;
							lcd_send_string_dma("t8.txt", "Starting");
					}
					break;

				case '7': // 停止输液
					// 仅在输液模式(i == 0)下有效
					if (i == 0) {
						flag.is_running = 0;
						flag.update_data = 0;
						lcd_send_string_dma("t8.txt", "STOP");
						
						Get_Maopi();                // 重新获取去皮值
						sigDWT_Delay_ms(1000);      // 等待稳定
						Get_Maopi();                // 再次获取去皮值
						Send_stop_LCD();
					}
					break;

				default:
				break;
		}
		frame_received = 0; // 指令处理完毕，清除标志位
		
	}


		// 2. 输液数据刷新：TIM5每100ms设置一次 flag.update_data=1
		// 仅在输液模式 (i == 0) 且已经开始输液 (flag.is_running == 1) 时执行
		if (i == 0 && flag.is_running == 1)
		{
			// (A) 实时刷新称重数据、滴频等，由TIM5定时器触发
			if (flag.update_data == 1) {
				Get_Weight(); // 读取HX711称重模块原始数据到 Weight_Shiwu

				// 计算当前液体重量 = 称重值 - 空袋皮重
				if (Weight_Shiwu > Weight_Bag) {
					current_liquid = Weight_Shiwu - Weight_Bag;
				} else {
					current_liquid = 0; // 防止称重值小于皮重时显示负值，直接归零
				}

				// 更新输液状态，计算百分比和滴速
				Update_Infusion_Status(Weight_Shiwu);
				
				// 发送输液数据到串口屏显示（液体重量、滴速、百分比）
				Send_Infusion_Data_To_LCD(current_liquid, MyInfusion.drip_rate_ir, MyInfusion.percentage);
				flag.update_data = 0; // 清除标志，等待下一次定时器
			}

			// (B) 通过USART6上传输液百分比到移动/护理床端，每3秒上报一次
			// TIM5每100ms中断一次，30 * 100ms = 3s
			if (timecount >= 30) {
				Usart6_Printf("SENSOR:value=%d\r\n", MyInfusion.percentage);
				timecount = 0; // 清零计数器，重新开始3秒计时
			}
		}

		// 3. K230 UART4通信 - 检测电机A运动状态并通知K230视觉模块
		{
			static uint8_t motorA_sent = 0; // 发送标志，防止重复发送
			
			// 电机A正在运动且未发送过通知时，向K230发送"motorA"指令
			if (speed_a != 0 && !motorA_sent) {
				uart4_send_string((uint8_t*)"motorA\n", 7);
				motorA_sent = 1;
			}
			
			// 电机A停止后清除标志，下次运动再次发送
			if (speed_a == 0) {
				motorA_sent = 0;
			}
		}

		// 4. 处理K230视觉模块通过UART4发来的消息
		if (uart4_msg_ready) {
			uart4_msg_ready = 0; // 清除接收标志
			UsartPrintf(USART1, "K230:%s\r\n", uart4_rx_buf); // 转发到USART1调试串口
		}

		// 4.5 处理USART6云端/K230发来的 MOTOR_TARGETS 绝对角度指令
		// 支持格式：MOTOR_TARGETS:A=5,B=0,C=0\r\n
		// 内部记忆当前角度，比较上一次角度自动判断升降方向
		if (usart6_rx_ready)
		{
			int target_a = 0, target_b = 0, target_c = 0;
			if (Parse_Motor_Targets((char *)usart6_rx_buf, &target_a, &target_b, &target_c))
			{
				int moved = 0;

				// A电机：移动到目标角度（0~30，5的倍数）
				if (target_a >= 0 && target_a <= 30 && (target_a % 5) == 0)
				{
					int delta_a = target_a - motor1_angle;
					if (delta_a != 0)
					{
						Motor_A.Target += (delta_a / 5) * MOTOR_A_STEP;
						motor1_angle = target_a;
						moved = 1;
					}
				}

				// B电机：移动到目标角度（0~30，5的倍数）
				if (target_b >= 0 && target_b <= 30 && (target_b % 5) == 0)
				{
					int delta_b = target_b - motor2_angle;
					if (delta_b != 0)
					{
						Motor_B.Target += (delta_b / 5) * MOTOR_B_STEP;
						motor2_angle = target_b;
						moved = 1;
					}
				}

				// C电机：移动到目标角度（0~30，5的倍数）
				if (target_c >= 0 && target_c <= 30 && (target_c % 5) == 0)
				{
					int delta_c = target_c - motor3_angle;
					if (delta_c != 0)
					{
						Motor_C.Target += (delta_c / 5) * MOTOR_C_STEP;
						motor3_angle = target_c;
						moved = 1;
					}
				}

				// 只要有有效动作，通过USART6回传当前绝对角度
				if (moved)
				{
					Usart6_Printf("MOTOR_TARGETS:A=%d,B=%d,C=%d\r\n", motor1_angle, motor2_angle, motor3_angle);
				}
			}
			usart6_rx_ready = 0;
			usart6_rx_len = 0;
		}

		// 5. MAX30102 心率血氧检测处理（与参考工程完全一致）
		if (max30102_int_flag)
		{
			uint8_t int_st;
			max30102_int_flag = 0;
			max30102_fifo_read(max30102_data);   /* 读取FIFO数据，同时清除PPG_RDY中断 */
			/* 清除所有中断状态（包括ALC_OVF），确保INT引脚释放 */
			max30102_i2c_read(INTERRUPT_STATUS1, &int_st, 1);
			max30102_i2c_read(INTERRUPT_STATUS2, &int_st, 1);

			ir_max30102_fir(&max30102_data[0], &fir_output[0]);
			red_max30102_fir(&max30102_data[1], &fir_output[1]);

			if ((max30102_data[0] > PPG_DATA_THRESHOLD) && (max30102_data[1] > PPG_DATA_THRESHOLD))
			{
				ppg_data_cache_IR[cache_counter] = fir_output[0];
				ppg_data_cache_RED[cache_counter] = fir_output[1];
				cache_counter++;
				finger_detected = 1;
			}
			else
			{
				cache_counter = 0;
				finger_detected = 0;
				clear_history();
			}

			if (cache_counter >= CACHE_NUMS)
			{
				uint16_t hr = max30102_getHeartRate(ppg_data_cache_IR, CACHE_NUMS);
				float spo2 = max30102_getSpO2(ppg_data_cache_IR, ppg_data_cache_RED, CACHE_NUMS);

				/* 数据有效性校验 */
				if (finger_detected && hr >= HR_MIN_VALID && hr <= HR_MAX_VALID && spo2 >= SPO2_MIN_VALID && spo2 <= SPO2_MAX_VALID)
				{
					/* 心率滑动平均 */
					if (hr_history_count == 0)
					{
						hr_history[hr_history_index] = (float)hr;
						hr_history_index = (hr_history_index + 1) % HR_SMOOTH_SIZE;
						if (hr_history_count < HR_SMOOTH_SIZE)
							hr_history_count++;
						hr_avg = (float)hr;
					}
					else
					{
						hr_avg = smooth_average(hr_history, hr_history_count, HR_SMOOTH_SIZE);
						if (hr_avg > 0 && fabs((float)hr - hr_avg) > HR_JUMP_LIMIT)
						{
							hr = (uint16_t)hr_avg;
						}
						hr_history[hr_history_index] = (float)hr;
						hr_history_index = (hr_history_index + 1) % HR_SMOOTH_SIZE;
						if (hr_history_count < HR_SMOOTH_SIZE)
							hr_history_count++;
						hr_avg = smooth_average(hr_history, hr_history_count, HR_SMOOTH_SIZE);
					}

					/* 血氧滑动平均 */
					if (spo2_history_count == 0)
					{
						spo2_history[spo2_history_index] = spo2;
						spo2_history_index = (spo2_history_index + 1) % SPO2_SMOOTH_SIZE;
						if (spo2_history_count < SPO2_SMOOTH_SIZE)
							spo2_history_count++;
						spo2_avg = spo2;
					}
					else
					{
						spo2_avg = smooth_average(spo2_history, spo2_history_count, SPO2_SMOOTH_SIZE);
						if (spo2_avg > 0 && fabs(spo2 - spo2_avg) > 5.0f)
						{
							spo2 = spo2_avg;
						}
						spo2_history[spo2_history_index] = spo2;
						spo2_history_index = (spo2_history_index + 1) % SPO2_SMOOTH_SIZE;
						if (spo2_history_count < SPO2_SMOOTH_SIZE)
							spo2_history_count++;
						spo2_avg = smooth_average(spo2_history, spo2_history_count, SPO2_SMOOTH_SIZE);
					}

					Usart6_Printf("HR: %d bpm  ", (uint16_t)hr_avg);
					Usart6_Printf("SpO2: %.2f %%\r\n", spo2_avg);
				}
				else
				{
					Usart6_Printf("HR: 0 bpm  SpO2: 0.00 %%\r\n");
					clear_history();
				}
				cache_counter = 0;
			}
		}

	} // end while(1)
} // end main

 



