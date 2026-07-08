#ifndef __ESP8266_H
#define __ESP8266_H

#include "stm32f4xx.h"

// 连网宏定义
#define SSID     "abc"
#define PASS     "abc123456"
#define ClientID "mytext"
#define Username "541CMQwsAT"
#define Password "version=2018-10-31&res=products%2F541CMQwsAT%2Fdevices%2Fmytext&et=2121932624&method=md5&sign=8XSoOYExDLFByCdSZncF6Q%3D%3D"
#define Host     "mqtts.heclouds.com"

#define Post_Topic "$sys/541CMQwsAT/mytext/thing/property/post"
#define Set_Topic  "$sys/541CMQwsAT/mytext/thing/property/set"
extern unsigned char esp8266_buf[512];
// 函数声明
void ESP8266_Init(void);
unsigned char esp8266_connect_sever(void);
void Esp_Data_sent(float val_a, int val_b, int val_c);
void publish_message(void);
void ESP8266_Clear(void);

#endif






