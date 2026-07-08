#ifndef __USART_H
#define __USART_H
#include "stdio.h"	
#include "stm32f4xx_conf.h"
#include "sys.h" 

#define USART_REC_LEN  			200  	// 定义最大接收字节数 200
#define EN_USART1_RX 			1		// 使能(1)/禁止(0)串口1接收
#define UART3_TX_BUF_SIZE 256
#define UART3_RX_BUF_SIZE 256

extern u8  USART_RX_BUF[USART_REC_LEN]; // 接收缓冲，最大USART_REC_LEN字节，末字节为换行符
extern u16 USART_RX_STA;         		// 接收状态标记	
// 如果使用串口中断接收，请不要注释以下宏定义

void uart_init(u32 bound);
void uart2_init(u32 bound);
void uart3_init(u32 bound);

void Serial_SendByte(uint8_t Byte);
void Serial_SendArray(uint8_t *Array, uint16_t Length);
void Serial_SendString(char *String);
uint32_t Serial_Pow(uint32_t X, uint32_t Y);
void Serial_SendNumber(uint32_t Number, uint8_t Length);
void lcd_send_num(char* name, int showdata);
void lcd_send_floatnum(char* name, float showdata);
void lcd_send_string(char* name, char* showdata);
void uart3_dma_init(void);
void lcd_send_string_raw(char *str);
void uart3_send_dma(char *str) ;
void uart2_send_dma(char *str) ;
void uart2_dma_init(void);

void lcd_send_string_dma(char* name, char* showdata) ;
#define END_FRAME_FLAG 0x01

extern volatile uint8_t frame_received;
extern uint8_t command;

extern uint8_t uart3_tx_buf[UART3_TX_BUF_SIZE];
extern uint8_t uart3_rx_buf[UART3_RX_BUF_SIZE];


// WiFi 模块相关定义

// UART2 缓冲区大小定义
#define UART2_TX_BUF_SIZE    512   // 发送缓冲区，用于组装 MQTT 指令
#define Usart2_Receive_size   500   // 串口2接收缓冲区大小
#define R_NUM                4     // 接收队列包数
#define RBUFF_UNIT           500   // 每个包最大长度

#define USART_DEBUG		USART1		// 调试打印使用的串口

void UsartPrintf(USART_TypeDef *USARTx, char *fmt,...);

void Usart_SendString(USART_TypeDef *USARTx, unsigned char *str, unsigned short len);


// 外部全局变量声明
extern uint8_t uart2_tx_buf[UART2_TX_BUF_SIZE];
extern uint8_t Usart2_Receive_Buff[Usart2_Receive_size];
extern uint8_t Usart2_Receive_ok;
extern char connect; // 0:AT指令模式, 1:MQTT业务模式

// 环形队列指针
extern unsigned char  WIFI_RxDataBuf[R_NUM][RBUFF_UNIT];
extern unsigned char *WIFI_RxDataInPtr;
extern unsigned char *WIFI_RxDataOutPtr;
extern unsigned char *WIFI_RxDataEndPtr;

// 串口2函数声明
void uart2_init(uint32_t bound);
void uart2_dma_init(void);
void uart2_send_dma(char *str);

// UART4 for K230 - 字符串帧协议
#define UART4_RX_BUF_SIZE 256
extern char uart4_rx_buf[UART4_RX_BUF_SIZE];
extern volatile uint16_t uart4_rx_index;
extern volatile uint8_t uart4_msg_ready;
void uart4_init(uint32_t bound);
void uart4_send_byte(uint8_t data);
void uart4_send_string(uint8_t *str, uint16_t len);

// USART6 - 串口上传 (PC6-TX, PC7-RX) 用于云端数据上报和远程控制
#define USART6_RX_BUF_SIZE  128
extern uint8_t usart6_rx_buf[USART6_RX_BUF_SIZE];
extern volatile uint16_t usart6_rx_len;
extern volatile uint8_t usart6_rx_ready;
extern volatile uint8_t cloud_cmd_flag; // 云端/K230 单字符命令标志

void uart6_init(uint32_t bound);
void Usart6_Printf(char *fmt,...);


#endif

