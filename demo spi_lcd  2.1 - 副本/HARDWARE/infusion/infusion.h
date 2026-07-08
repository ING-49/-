#ifndef __INFUSION_H

#define __INFUSION_H



#include "stm32f4xx.h" // 包含标准库头文件、





typedef struct {

    float initial_liquid_weight; // 初始药液净重

    float current_weight;        // 当前药液净重

  

    int drip_rate_ir;      // 红外算的滴速 (滴/min)

    uint32_t total_drips;  // 总滴数

    int percentage;

    int remaining_minutes;

} Infusion_Typedef;

typedef struct  

{

    /* data */

    int update_data;//

	uint8_t is_running;     // 输液测量开启标志：0-停止，1-运行

    



}FLAG_Typedef;

void IR_Drip_Init(void);
void IR_Drip_Scan_1ms(void);
void Update_Infusion_Status(float new_weight);
void Calculate_Infusion_Stats(void);
void Send_Infusion_Data_To_LCD(float a,int b,int c);
void Send_stop_LCD(void);
extern volatile Infusion_Typedef MyInfusion;
extern volatile FLAG_Typedef flag;







extern float max_percentage_float;



void lcd_send_string_dma_raw_frame(char *str) ;



void IR_Drip_Init(void);



#endif





