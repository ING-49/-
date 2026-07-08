#ifndef __HX711_H
#define __HX711_H

#include "sys.h"

#define HX711_SCK PEout(8)// PE8
#define HX711_DOUT PEin(9)// PE9

extern u32 HX711_Read_Average(u8 times);
extern void Init_HX711pin(void);
extern u32 HX711_Read(void);
extern void Get_Maopi(void);
extern void Get_Weight(void);

extern u32 HX711_Buffer;
extern u32 Weight_Maopi;
extern float Weight_Shiwu;
extern u8 Flag_Error;
extern volatile float current_flow_rate;

#endif

