
#include "pid.h"
// 初始化电机 A 的 PID 参数（你可以根据实际负载调整 Kp, Ki, Kd）
MotorPID_TypeDef Motor_A = {1.5f, 0.0f, 1.2f, 0, 0, 0, 0, 0, 1};
MotorPID_TypeDef Motor_B = {1.5f, 0.0f, 1.2f, 0, 0, 0, 0, 0, 2};
MotorPID_TypeDef Motor_C = {1.5f, 0.0f, 1.2f, 0, 0, 0, 0, 0, 3};
void Update_Motor_PWM(MotorPID_TypeDef *pid) {
    pid->Error = (float)(pid->Target - pid->Current);
    
    // --- 死区判断：误差小于15个脉冲直接关断 ---
    if (pid->Error < 15 && pid->Error > -15) {
        if (pid->Channel == 1) GPIO_ResetBits(GPIOF, GPIO_Pin_0| GPIO_Pin_1); //ir2104失能引脚
        else if (pid->Channel == 2) GPIO_ResetBits(GPIOF, GPIO_Pin_2| GPIO_Pin_3);
        else if (pid->Channel == 3) GPIO_ResetBits(GPIOF, GPIO_Pin_6| GPIO_Pin_7);
		
		if (pid->Channel == 1)      TIM_SetCompare1(TIM1, 525);
        else if (pid->Channel == 2) TIM_SetCompare2(TIM1, 525);
        else if (pid->Channel == 3) TIM_SetCompare3(TIM1, 525);
		
		
        pid->Integral = 0;   // 清空积分，防止下次启动过冲
        pid->LastError = 0;  // 清空上一次误差
        return;
    }

    // --- 启动输出 ---
    if (pid->Channel == 1) GPIO_SetBits(GPIOF, GPIO_Pin_0| GPIO_Pin_1);
    else if (pid->Channel == 2)GPIO_SetBits(GPIOF, GPIO_Pin_2| GPIO_Pin_3) ;
    else if (pid->Channel == 3) GPIO_SetBits(GPIOF, GPIO_Pin_6| GPIO_Pin_7);
	
    // --- PID 计算 ---
    pid->Integral += pid->Error;
    // 积分限幅
    if (pid->Integral > 1000) pid->Integral = 1000;
    if (pid->Integral < -1000) pid->Integral = -1000;

    float output = (pid->Kp * pid->Error) + (pid->Ki * pid->Integral) + (pid->Kd * (pid->Error - pid->LastError));
    pid->LastError = pid->Error;

    // --- 输出限幅与映射 ---
    if (output > 300)  output = 300;
    if (output < -300) output = -300;
    
    u16 ccr_val = (u16)(525 + output); // 525 为 50% 占空比中点

    switch(pid->Channel) {
        case 1: TIM_SetCompare1(TIM1, ccr_val); break;
        case 2: TIM_SetCompare2(TIM1, ccr_val); break;
        case 3: TIM_SetCompare3(TIM1, ccr_val); break;
        default: break;
	}
}


