#ifndef __PID_H
#define __PID_H
#include "stm32f4xx.h"

typedef struct {
    float Kp, Ki, Kd;
    long  Target;       // 目标位置（由 main 修改）
    long  Current;      // 当前位置（（由 TIM6 读取））
    float Error, LastError, Integral;
    u16   Channel;      // 对应 TIM1 的通道 (1, 2, 或 3)
} MotorPID_TypeDef;

extern MotorPID_TypeDef Motor_A;
extern MotorPID_TypeDef Motor_B;
extern MotorPID_TypeDef Motor_C;
void Update_Motor_PWM(MotorPID_TypeDef *pid);


#endif
