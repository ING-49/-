#include "HX711.h"
#include "delay.h"
#include "mydwt.h"
#include "infusion.h"
#include "usart.h"
#include "stm32f4xx.h"
u32 HX711_Buffer;
u32 Weight_Maopi;
float Weight_Shiwu;
u8 Flag_Error = 0;

// 校准系数
// 因为不同的传感器特性参数不是完全一致，所以，每一个传感器都需要校准后才能获得准确值
// 当测试物比标准物偏重时，调大此值
// 当测试物比标准物偏轻时，调小此值
// 正值表示为千克
#define GapValue 430.0f


void Init_HX711pin(void){
        GPIO_InitTypeDef GPIO_InitStructure;
        RCC_AHB1PeriphClockCmd(RCC_AHB1Periph_GPIOE, ENABLE);         

        // HX711_SCK 时钟引脚配置
        GPIO_InitStructure.GPIO_Pin = GPIO_Pin_8;                                 // PE8端口
         GPIO_InitStructure.GPIO_Mode = GPIO_Mode_OUT;                             // 普通输出模式
        GPIO_InitStructure.GPIO_OType = GPIO_OType_PP;                            // 推挽输出
		GPIO_InitStructure.GPIO_PuPd = GPIO_PuPd_UP;                                // 上拉
        GPIO_InitStructure.GPIO_Speed = GPIO_Speed_50MHz;                           // IO口速度为50MHz
        GPIO_Init(GPIOE, &GPIO_InitStructure);                                      // 根据设定参数初始化GPIOE

        // HX711_DOUT 数据引脚配置
		GPIO_InitStructure.GPIO_Pin = GPIO_Pin_9;
	    GPIO_InitStructure.GPIO_Mode = GPIO_Mode_IN;                                // 普通输入模式
	    GPIO_InitStructure.GPIO_PuPd = GPIO_PuPd_UP;                                // 上拉
		GPIO_Init(GPIOE, &GPIO_InitStructure);  
}
/****************************************************
 * 读取HX711 AD转换值
 ****************************************************/
u32 HX711_Read(void)        // 增益128
{
        unsigned long count; 
        unsigned char i; 

          HX711_SCK=0; 
          count=0; 
          sigDWT_Delay_us(1);
          while(HX711_DOUT); 
          for(i=0;i<24;i++)
        { 
                  HX711_SCK=1; 
                  count=count<<1; 
                sigDWT_Delay_us(1);
                HX711_SCK=0; 
                  if(HX711_DOUT)
                        count++; 
                sigDWT_Delay_us(1);
        } 
         HX711_SCK=1; 
        count=count^0x800000;// 第25个脉冲下降沿来时转换数据
        sigDWT_Delay_us(1);
        HX711_SCK=0;  
        return(count);
}

/****************************************************
 * 读取毛皮重量（零点校准）
 ****************************************************/
void Get_Maopi(void)
{
	Weight_Maopi = HX711_Read();
	Weight_Shiwu=0;
} 

/****************************************************
 * 称重并计算实际重量（带滑动平均滤波）
 ****************************************************/
void Get_Weight(void)
{
	float current_raw;
	long ad_diff; // 使用有符号长整型存储差值，更安全
	HX711_Buffer = HX711_Read();
	if(HX711_Buffer > Weight_Maopi)			
	{
		
		ad_diff = HX711_Buffer - Weight_Maopi;				// 获取实际的AD采样数值差
	
		current_raw=(float)ad_diff/GapValue; 	// 计算实际的实物重量
																							
		Weight_Shiwu = (current_raw * 0.1f) + (Weight_Shiwu * 0.9f);
		UsartPrintf(USART1, ":Weight_Shiwu:%.1f\r\n current_raw: %.1f\r\n",Weight_Shiwu,current_raw);
	
    }

    
}













