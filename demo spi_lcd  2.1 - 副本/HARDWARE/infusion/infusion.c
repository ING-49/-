
#include "infusion.h"
#include "stdio.h"
#include "usart.h"
#include <string.h>
#include "hx711.h"
volatile Infusion_Typedef MyInfusion = {0};
volatile FLAG_Typedef flag = {0};

// 红外滴速扫描变量
static uint32_t drip_interval_ms = 0; // 滴液之间时间累加
static uint16_t low_level_count = 0;  // 低电平计数（用于防抖）
// static uint32_t last_drip_timestamp = 0; // 上一次滴液时间戳

float max_percentage_float = 0.0f; // 记录历史最高百分比，防止回退
extern float Weight_Bag; // 外部 HX711 存储的袋子/皮重


// 初始化红外滴液检测 (PE2)
void IR_Drip_Init(void) {
    GPIO_InitTypeDef GPIO_InitStructure;
    RCC_AHB1PeriphClockCmd(RCC_AHB1Periph_GPIOE, ENABLE);

    GPIO_InitStructure.GPIO_Pin = GPIO_Pin_2;
    GPIO_InitStructure.GPIO_Mode = GPIO_Mode_IN;
    GPIO_InitStructure.GPIO_PuPd = GPIO_PuPd_UP; // 上拉输入
    GPIO_InitStructure.GPIO_Speed = GPIO_Speed_50MHz;
    GPIO_Init(GPIOE, &GPIO_InitStructure);
}


// 输液状态更新，由 TIM5 定时器每 1000ms 调用一次
void Update_Infusion_Status(float total_weight_from_hx711) {
    if (flag.is_running == 0) return;

    // 1. 计算当前液体重量
    float net_liquid = total_weight_from_hx711 - Weight_Bag;
    if (net_liquid < 0) net_liquid = 0;
    MyInfusion.current_weight = net_liquid;

    // 2. 计算百分比进度
    if (MyInfusion.initial_liquid_weight > 2.0f) { // 初始液体要足够才计算
        // 已消耗 = 初始重量 - 当前重量
        float consumed = MyInfusion.initial_liquid_weight - MyInfusion.current_weight;
        if (consumed < 0) consumed = 0;
        
        float current_p = (consumed / MyInfusion.initial_liquid_weight) * 100.0f;
        
        // 防止回退
        if (current_p > max_percentage_float) {
            max_percentage_float = current_p;
        }
        MyInfusion.percentage = (int)max_percentage_float;
        
        if (MyInfusion.percentage > 100) MyInfusion.percentage = 100;
    }
}

// 滴液红外扫描：检测低电平计数超过阈值=15判定为一滴
void IR_Drip_Scan_1ms(void) {
    if (flag.is_running == 0) {
        drip_interval_ms = 0;
        low_level_count = 0;
        return;
    }

    drip_interval_ms++; // 每1ms调用时累加

    // 1. 判断高电平（有滴液时挡住红外，输出=1）
    if (GPIO_ReadInputDataBit(GPIOE, GPIO_Pin_2) == 1) { 
        low_level_count++; 
    } else {
        // 信号从1降为0：液滴离开光路
        // 之前持续高电平超过15ms，确认为真实液滴，防止抖动
        if (low_level_count >= 15) { 
            MyInfusion.total_drips++; // 总滴数+1
            
            // 2. 计算速率：只有间隔大于300ms时才更新，避免频繁变化
            if (drip_interval_ms > 300) { 
                float instant_rate = 60000.0f / drip_interval_ms;
                // 滑动平均滤波，防止速率跳动太大
                MyInfusion.drip_rate_ir = (int)(instant_rate * 0.5f + (float)MyInfusion.drip_rate_ir * 0.5f);
            }
            drip_interval_ms = 0; // 清零间隔，准备下一次计时
        }
        low_level_count = 0; // 信号复位，开始新一轮检测
    }

    // 3. 超时处理：超过10秒无液体滴落则归零
    if (drip_interval_ms > 10000) {
        MyInfusion.drip_rate_ir = 0;
    }
}


void Send_Infusion_Data_To_LCD(float a,int b,int c)
{
    static char total_buf[200]; 
    // 拼接三条指令，每条指令以 0xFF 0xFF 0xFF 结尾
    sprintf(total_buf, 
        "t5.txt=\"%.1f g\"\xFF\xFF\xFF"
        "t6.txt=\"%d \"\xFF\xFF\xFF"
        "t7.txt=\"%d%%\"\xFF\xFF\xFF",
        
        a , 
        b, 
        c);
    
    // 使用 DMA 发送，只需调用一次函数
    uart3_send_dma(total_buf);
}
void Send_stop_LCD(void)
{
    // 停止时也用 DMA 发送，保持统一
    uart3_send_dma("t5.txt=\"0g\"\xFF\xFF\xFF"
                   "t6.txt=\"0\"\xFF\xFF\xFF"
                   "t7.txt=\"0%\"\xFF\xFF\xFF"
                   );
}



// 兼容 raw 发送格式，不自动添加 0xFF结尾，需调用者自行拼接完整帧
void lcd_send_string_dma_raw_frame(char *str) {
    while (DMA_GetCmdStatus(DMA1_Stream3) != DISABLE);
    uint16_t len = strlen(str);
    memcpy(uart3_tx_buf, str, len);
    DMA_ClearFlag(DMA1_Stream3, DMA_FLAG_TCIF3);
    DMA_SetCurrDataCounter(DMA1_Stream3, len);
    DMA_Cmd(DMA1_Stream3, ENABLE);
}















