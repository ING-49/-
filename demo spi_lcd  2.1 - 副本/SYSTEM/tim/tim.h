#ifndef _TIMER_H
#define _TIMER_H
#include "sys.h"	

void TIM5_Int_Init(u16 arr,u16 psc);

void TIM2_Encoder_Init(void);
void TIM3_Encoder_Init(void);
void TIM4_Encoder_Init(void);

int32_t TIM2_Encoder_Get(void);
int32_t TIM3_Encoder_Get(void);
int32_t TIM4_Encoder_Get(void);

void TIM1_Complementary_PWM_Init(u16 arr, u16 psc);

void TIM6_Int_Init(void);

extern int  timecount;
#endif
