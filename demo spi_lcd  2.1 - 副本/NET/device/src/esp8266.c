#include "esp8266.h"
#include "usart.h"
#include "mydwt.h"
#include <string.h>
#include <stdio.h>
#include <stdlib.h>
unsigned char esp8266_buf[512];
void ESP8266_Clear(void) {
    memset(Usart2_Receive_Buff, 0, Usart2_Receive_size);
    memset(esp8266_buf, 0, 512); // 清空ESP8266接收缓冲区
    Usart2_Receive_ok = 0;
}

// 发送AT指令并等待指定应答
unsigned char esp8266_send_cmd(char *cmd, int wait, char *ack) {
    ESP8266_Clear();
    uart2_send_dma(cmd);
    while(wait--) {
        if(strstr((char *)Usart2_Receive_Buff, ack)) return 0;
        sigDWT_Delay_ms(100);
    }
    return 1;
}

// ESP8266连接服务器（参考正点原子逻辑）
unsigned char esp8266_connect_sever(void) {
    connect = 0; 
    
    // 1. 测试AT指令
    UsartPrintf(USART1, "1. AT测试...\r\n");
//	lcd_send_string_dma ("t8.txt", "1. AT测试...");
    if(esp8266_send_cmd("AT\r\n", 40, "OK")) return 1;
    
    esp8266_send_cmd("ATE0\r\n", 10, "OK");
    esp8266_send_cmd("AT+CWMODE=1\r\n", 20, "OK");
    
    // 2. 连接WiFi
    UsartPrintf(USART1, "2. 连接WiFi...\r\n");
//    lcd_send_string_dma ("t8.txt", "2. 连接WiFi...");
    char cmd[256];
    sprintf(cmd, "AT+CWJAP=\"%s\",\"%s\"\r\n", SSID, PASS);
    if(esp8266_send_cmd(cmd, 150, "GOT IP")) return 2;
    
    // 3. 配置MQTT信息（关键：缓冲区必须够大）
    UsartPrintf(USART1, "3. 配置MQTT信息...\r\n");
//    lcd_send_string_dma ("t8.txt", "3. 配置MQTT信息...");
    // A. 清理之前残留的连接状态，防止配置冲突
    esp8266_send_cmd("AT+MQTTCLEAN=0\r\n", 20, "OK"); 

    // B. 定义长指令（使用 const 指针防止栈溢出）
    const char *cfg = "AT+MQTTUSERCFG=0,1,\"mytext\",\"541CMQwsAT\",\"version=2018-10-31&res=products%2F541CMQwsAT%2Fdevices%2Fmytext&et=2121932624&method=md5&sign=8XSoOYExDLFByCdSZncF6Q%3D%3D\",0,0,\"\"\r\n";
    
    // C. 强制清空接收缓冲区，确保指令响应空间
    ESP8266_Clear(); 
    
    // D. 发送超长指令（确保 esp8266_send_cmd 内部直接调用 uart2_send_dma）
    if(esp8266_send_cmd((char *)cfg, 80, "OK")) {
        // 如果失败了，把模块返回的报错信息打印出来排查
        UsartPrintf(USART1, "Config failed, module response: %s\r\n", Usart2_Receive_Buff);
        return 3;
    }
    
    // 4. 连接OneNET平台
//	lcd_send_string_dma ("t8.txt", "4. 连接OneNET");
    UsartPrintf(USART1, "4. 连接OneNET平台...\r\n");
    sprintf(cmd, "AT+MQTTCONN=0,\"%s\",1883,1\r\n", Host);
    if(esp8266_send_cmd(cmd, 80, "OK")) return 4;
    
    // 5. 订阅Topic
   // B. 定义长指令（使用 const 指针防止栈溢出）
    const char *afg = "AT+MQTTSUB=0,\"$sys/541CMQwsAT/mytext/thing/property/post/reply\",0\r\n";
    
    // C. 强制清空接收缓冲区，确保指令响应空间
    ESP8266_Clear(); 
    
    // D. 发送超长指令（确保 esp8266_send_cmd 内部直接调用 uart2_send_dma）
    if(esp8266_send_cmd((char *)afg, 60, "OK")) {
        // 如果失败了，把模块返回的报错信息打印出来排查
        UsartPrintf(USART1, "Subscribe failed, module response: %s\r\n", Usart2_Receive_Buff);
        return 4;
    }
    connect = 1; // 连接成功，切换到业务模式
    UsartPrintf(USART1, "MQTT连接成功!\r\n");
//	lcd_send_string_dma ("t8.txt", "MQTT连接成功!");
    return 0;
}

void Esp_Data_sent(float val_a, int val_b, int val_c) {
    char json_buf[256];
    char cmd_buf[128];
    unsigned short json_len = 0;

    // 1. 组装 JSON 数据（严格遵循平台格式：ID 123456，带 version）
    // 注意：%.1f 会自动做浮点转字符串转换
    json_len = sprintf(json_buf, "{\"id\":\"123456\",\"params\":{\"a\":{\"value\":%.1f},\"b\":{\"value\":%d},\"c\":{\"value\":%d}}}", 
                       val_a, val_b, val_c);

    if(json_len > 0) {
        // 2. 准备 RAW 指令
        sprintf(cmd_buf, "AT+MQTTPUBRAW=0,\"" Post_Topic "\",%d,0,0\r\n", json_len);
		
        ESP8266_Clear(); // 清空前一次残留的缓冲区数据

        // 3. 使用串口发送指令（参考正点原子的 Usart_SendString）
        // 但这里不直接调用 Usart_SendString，因为在有 DMA 时可能冲突
//        Usart_SendString(USART2, (unsigned char *)cmd_buf, strlen(cmd_buf));
        uart2_send_dma((char *)cmd_buf);
        // 4. 等待 ">" 响应
        sigDWT_Delay_ms(200); 

        if(strstr((const char *)esp8266_buf, ">")) {
            // 5. 重点来了：收到 ">" 提示后立刻发送纯 JSON 数据包
            // 注意：此时不能加 \r\n，直接发送 json_buf
//            Usart_SendString(USART2, (unsigned char *)json_buf, json_len);
            uart2_send_dma((char *)json_buf);
        } else {
            UsartPrintf(USART1, ">>> send no '>' prompt, ignored: %s\r\n", esp8266_buf);
        }
    }
}
// 解析服务器下发的远程控制指令（参考正点原子逻辑）
void Parse_server_data(void) {
    char *star_sp, *end_sp;
    char identifier[50];
    int data;
    
    if(strstr((char *)WIFI_RxDataOutPtr, "MQTTSUBRECV")) {
        star_sp = strstr((char *)WIFI_RxDataOutPtr, "params");
        if(star_sp != NULL) {
            end_sp = strstr(star_sp + 10, "\":");
            if(end_sp) {
                uint8_t len = end_sp - (star_sp + 10);
                memcpy(identifier, star_sp + 10, len);
                identifier[len] = '\0';
                
                // 读取属性名/开关值
                if(*(end_sp+2) >= '0' && *(end_sp+2) <= '9') data = atoi(end_sp + 2);
                else if(*(end_sp+2) == 't') data = 1; 
                else if(*(end_sp+2) == 'f') data = 0;
                
                UsartPrintf(USART1, "云端控制: %s = %d\r\n", identifier, data);
            }
        }
    }
}

// 环形队列业务查询
void publish_message(void) {
    if(WIFI_RxDataOutPtr != WIFI_RxDataInPtr) {
        Parse_server_data();
        memset(WIFI_RxDataOutPtr, 0, RBUFF_UNIT);
        WIFI_RxDataOutPtr += RBUFF_UNIT;
        if(WIFI_RxDataOutPtr == WIFI_RxDataEndPtr) 
            WIFI_RxDataOutPtr = WIFI_RxDataBuf[0];
    }
}


