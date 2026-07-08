#include "sys.h"
#include "usart.h"	
#include <stdarg.h>
#include <string.h>
#include <stdio.h>
#include <esp8266.h>

////////////////////////////////////////////////////////////////////////////////// 	 
//如果使用ucos,则需要包含相关头文件.
#if SYSTEM_SUPPORT_OS
#include "includes.h"					// ucos 使用
#endif


 // --- 关闭半主机模式，避免 L6915E 错误 ---
#pragma import(__use_no_semihosting)             

struct __FILE { 
    int handle; 
}; 

FILE __stdout;       

void _ttywrch(int ch) {
    ch = ch; 
}

void _sys_exit(int x) { 
    x = x; 
}
#if EN_USART1_RX   //如果使能了接收
//串口1中断服务程序
//注意,读取USARTx->SR能避免莫名其妙的错误   	
u8 USART_RX_BUF[USART_REC_LEN];     //接收缓冲,最大USART_REC_LEN字节.
//接收状态
//bit15:	接收完成标志
//bit14:	接收到0x0d
//bit13~0:	接收到的有效字节数目

u16 USART_RX_STA=0;       //接收状态标记	


uint8_t command = 0;
volatile uint8_t frame_received = 0;
volatile uint8_t cloud_cmd_flag = 0; // 云端/K230 单字符命令标志：1=来自USART6


uint8_t uart3_tx_buf[UART3_TX_BUF_SIZE];
uint8_t uart3_rx_buf[UART3_RX_BUF_SIZE];
// WiFi缓冲区
uint8_t uart2_tx_buf[UART2_TX_BUF_SIZE];
uint8_t Usart2_Receive_Buff[Usart2_Receive_size];
uint8_t Usart2_Buff[Usart2_Receive_size]; // DMA接收数据中转
uint8_t Usart2_Receive_ok = 0;
char connect = 0; 

unsigned char  WIFI_RxDataBuf[R_NUM][RBUFF_UNIT];
unsigned char *WIFI_RxDataInPtr;
unsigned char *WIFI_RxDataOutPtr;
unsigned char *WIFI_RxDataEndPtr;



// 初始化IO 串口1
// bound:波特率
void uart_init(u32 bound){
   // GPIO端口设置
    GPIO_InitTypeDef GPIO_InitStructure;
	USART_InitTypeDef USART_InitStructure;
	NVIC_InitTypeDef NVIC_InitStructure;
	
	RCC_AHB1PeriphClockCmd(RCC_AHB1Periph_GPIOA,ENABLE); //使能GPIOA时钟
	RCC_APB2PeriphClockCmd(RCC_APB2Periph_USART1,ENABLE);//使能USART1时钟
 
	//串口对应引脚复用映射
	GPIO_PinAFConfig(GPIOA,GPIO_PinSource9,GPIO_AF_USART1); //GPIOA9复用为USART1
	GPIO_PinAFConfig(GPIOA,GPIO_PinSource10,GPIO_AF_USART1); //GPIOA10复用为USART1
	
	//USART1端口配置
    GPIO_InitStructure.GPIO_Pin = GPIO_Pin_9 | GPIO_Pin_10; //GPIOA9和GPIOA10
	GPIO_InitStructure.GPIO_Mode = GPIO_Mode_AF;//复用功能
	GPIO_InitStructure.GPIO_Speed = GPIO_Speed_50MHz;	//速度50MHz
	GPIO_InitStructure.GPIO_OType = GPIO_OType_PP; //推挽输出
	GPIO_InitStructure.GPIO_PuPd = GPIO_PuPd_UP; //上拉
	GPIO_Init(GPIOA,&GPIO_InitStructure); //初始化PA9和PA10

   //USART1 初始化设置
	USART_InitStructure.USART_BaudRate = bound;//串口波特率
	USART_InitStructure.USART_WordLength = USART_WordLength_8b;//字长为8位数据格式
	USART_InitStructure.USART_StopBits = USART_StopBits_1;//一个停止位
	USART_InitStructure.USART_Parity = USART_Parity_No;//无奇偶校验位
	USART_InitStructure.USART_HardwareFlowControl = USART_HardwareFlowControl_None;//无硬件数据流控制
	USART_InitStructure.USART_Mode = USART_Mode_Rx | USART_Mode_Tx;	//收发模式
    USART_Init(USART1, &USART_InitStructure); //初始化串口1
	
    USART_Cmd(USART1, ENABLE);  //使能串口1 
	
	//USART_ClearFlag(USART1, USART_FLAG_TC);
	
#if EN_USART1_RX	
	USART_ITConfig(USART1, USART_IT_RXNE, ENABLE);//开启接收中断

	//Usart1 NVIC 配置
  NVIC_InitStructure.NVIC_IRQChannel = USART1_IRQn;//串口1中断通道
	NVIC_InitStructure.NVIC_IRQChannelPreemptionPriority=3;//抢占优先级3
	NVIC_InitStructure.NVIC_IRQChannelSubPriority =3;		//子优先级3
	NVIC_InitStructure.NVIC_IRQChannelCmd = ENABLE;			//IRQ通道使能
	NVIC_Init(&NVIC_InitStructure);	//根据指定的参数初始化VIC寄存器

#endif
	
}
// 串口2初始化 (PA2-TX, PA3-RX) - WiFi模块ESP8266
void uart2_init(uint32_t bound){
    GPIO_InitTypeDef GPIO_InitStructure;
    USART_InitTypeDef USART_InitStructure;
    NVIC_InitTypeDef NVIC_InitStructure;
    
    RCC_AHB1PeriphClockCmd(RCC_AHB1Periph_GPIOA, ENABLE); 
    RCC_APB1PeriphClockCmd(RCC_APB1Periph_USART2, ENABLE);

    GPIO_PinAFConfig(GPIOA, GPIO_PinSource2, GPIO_AF_USART2); 
    GPIO_PinAFConfig(GPIOA, GPIO_PinSource3, GPIO_AF_USART2);
    
    GPIO_InitStructure.GPIO_Pin = GPIO_Pin_2 | GPIO_Pin_3; 
    GPIO_InitStructure.GPIO_Mode = GPIO_Mode_AF;
    GPIO_InitStructure.GPIO_Speed = GPIO_Speed_50MHz;
    GPIO_InitStructure.GPIO_OType = GPIO_OType_PP; 
    GPIO_InitStructure.GPIO_PuPd = GPIO_PuPd_UP; 
    GPIO_Init(GPIOA, &GPIO_InitStructure); 

    USART_InitStructure.USART_BaudRate = bound;
    USART_InitStructure.USART_WordLength = USART_WordLength_8b;
    USART_InitStructure.USART_StopBits = USART_StopBits_1;
    USART_InitStructure.USART_Parity = USART_Parity_No;
    USART_InitStructure.USART_HardwareFlowControl = USART_HardwareFlowControl_None;
    USART_InitStructure.USART_Mode = USART_Mode_Rx | USART_Mode_Tx;
    USART_Init(USART2, &USART_InitStructure); 
    
    USART_ITConfig(USART2, USART_IT_IDLE, ENABLE); // 使能空闲中断（检测一帧数据接收完成）
    USART_Cmd(USART2, ENABLE);  

    NVIC_InitStructure.NVIC_IRQChannel = USART2_IRQn;
    NVIC_InitStructure.NVIC_IRQChannelPreemptionPriority = 2;
    NVIC_InitStructure.NVIC_IRQChannelSubPriority = 2;
    NVIC_InitStructure.NVIC_IRQChannelCmd = ENABLE;
    NVIC_Init(&NVIC_InitStructure);

    // 初始化WiFi数据接收指针
    WIFI_RxDataInPtr = WIFI_RxDataBuf[0];
    WIFI_RxDataOutPtr = WIFI_RxDataInPtr;
    WIFI_RxDataEndPtr = WIFI_RxDataBuf[R_NUM - 1];
}
// 串口2 DMA初始化 (TX: Stream 6, RX: Stream 5)
void uart2_dma_init(void) {
    DMA_InitTypeDef DMA_InitStructure;
    RCC_AHB1PeriphClockCmd(RCC_AHB1Periph_DMA1, ENABLE);
    DMA_StructInit(&DMA_InitStructure); 

    // TX: DMA1_Stream6_Channel4
    DMA_DeInit(DMA1_Stream6);
    DMA_InitStructure.DMA_Channel = DMA_Channel_4;
    DMA_InitStructure.DMA_PeripheralBaseAddr = (uint32_t)&USART2->DR;
    DMA_InitStructure.DMA_Memory0BaseAddr = (uint32_t)uart2_tx_buf;
    DMA_InitStructure.DMA_DIR = DMA_DIR_MemoryToPeripheral;
    DMA_InitStructure.DMA_BufferSize = 0; 
    DMA_InitStructure.DMA_MemoryInc = DMA_MemoryInc_Enable;
    DMA_InitStructure.DMA_PeripheralDataSize = DMA_PeripheralDataSize_Byte;
    DMA_InitStructure.DMA_MemoryDataSize = DMA_MemoryDataSize_Byte;
    DMA_InitStructure.DMA_Mode = DMA_Mode_Normal; 
    DMA_Init(DMA1_Stream6, &DMA_InitStructure); 

    // RX: DMA1_Stream5_Channel4
    DMA_DeInit(DMA1_Stream5);
    DMA_InitStructure.DMA_Channel = DMA_Channel_4;
    DMA_InitStructure.DMA_PeripheralBaseAddr = (uint32_t)&USART2->DR;
    DMA_InitStructure.DMA_Memory0BaseAddr = (uint32_t)Usart2_Buff; 
    DMA_InitStructure.DMA_DIR = DMA_DIR_PeripheralToMemory;
    DMA_InitStructure.DMA_BufferSize = Usart2_Receive_size;
    DMA_InitStructure.DMA_MemoryInc = DMA_MemoryInc_Enable;
    DMA_InitStructure.DMA_Mode = DMA_Mode_Normal; 
    DMA_InitStructure.DMA_Priority = DMA_Priority_High;
    DMA_Init(DMA1_Stream5, &DMA_InitStructure);

    USART_DMACmd(USART2, USART_DMAReq_Tx | USART_DMAReq_Rx, ENABLE);
    DMA_Cmd(DMA1_Stream5, ENABLE);
}
// 串口3初始化 (PB10-TX, PB11-RX) - 串口屏通信
void uart3_init(u32 bound){
   // GPIO端口设置
    GPIO_InitTypeDef GPIO_InitStructure;
	USART_InitTypeDef USART_InitStructure;
	NVIC_InitTypeDef NVIC_InitStructure;
	
	RCC_AHB1PeriphClockCmd(RCC_AHB1Periph_GPIOB,ENABLE); // 使能GPIOB时钟
	RCC_APB1PeriphClockCmd(RCC_APB1Periph_USART3,ENABLE);// 使能USART3时钟
 
	// 串口对应引脚复用映射
	GPIO_PinAFConfig(GPIOB,GPIO_PinSource10,GPIO_AF_USART3); // GPIOB10复用为USART3_TX
	GPIO_PinAFConfig(GPIOB,GPIO_PinSource11,GPIO_AF_USART3); // GPIOB11复用为USART3_RX
	
	// USART3端口配置
    GPIO_InitStructure.GPIO_Pin = GPIO_Pin_11 | GPIO_Pin_10; // GPIOB11和GPIOB10
	GPIO_InitStructure.GPIO_Mode = GPIO_Mode_AF;             // 复用功能
	GPIO_InitStructure.GPIO_Speed = GPIO_Speed_50MHz;	     // 速度50MHz
	GPIO_InitStructure.GPIO_OType = GPIO_OType_PP;           // 推挽输出
	GPIO_InitStructure.GPIO_PuPd = GPIO_PuPd_UP;             // 上拉
	GPIO_Init(GPIOB,&GPIO_InitStructure);                    // 初始化PB11和PB10

   // USART3 初始化设置
	USART_InitStructure.USART_BaudRate = bound;                         // 串口波特率
	USART_InitStructure.USART_WordLength = USART_WordLength_8b;         // 字长为8位数据格式
	USART_InitStructure.USART_StopBits = USART_StopBits_1;              // 一个停止位
	USART_InitStructure.USART_Parity = USART_Parity_No;                 // 无奇偶校验位
	USART_InitStructure.USART_HardwareFlowControl = USART_HardwareFlowControl_None;// 无硬件数据流控制
	USART_InitStructure.USART_Mode = USART_Mode_Rx | USART_Mode_Tx;	// 收发模式
    USART_Init(USART3, &USART_InitStructure); // 初始化串口3
	
    USART_Cmd(USART3, ENABLE);  // 使能串口3
	
	
	
	
	// USART3 NVIC配置
    NVIC_InitStructure.NVIC_IRQChannel = USART3_IRQn;       // 串口3中断通道
	NVIC_InitStructure.NVIC_IRQChannelPreemptionPriority=1; // 抢占优先级1
	NVIC_InitStructure.NVIC_IRQChannelSubPriority =0;		  // 子优先级0
	NVIC_InitStructure.NVIC_IRQChannelCmd = ENABLE;			  // IRQ通道使能
	NVIC_Init(&NVIC_InitStructure);	// 根据指定的参数初始化NVIC寄存器


	
}
// 串口3 DMA初始化
void uart3_dma_init(void)
{
    DMA_InitTypeDef DMA_InitStructure;

    // 1. 使能 DMA1 时钟
    RCC_AHB1PeriphClockCmd(RCC_AHB1Periph_DMA1, ENABLE);

    // 注意：先调用DMA_StructInit重置结构体，防止残留值导致DMA配置错误
    DMA_StructInit(&DMA_InitStructure); 

    // --- TX DMA 配置 (DMA1, Stream 3, Channel 4) ---
    DMA_DeInit(DMA1_Stream3);
    DMA_InitStructure.DMA_Channel = DMA_Channel_4;
    DMA_InitStructure.DMA_PeripheralBaseAddr = (uint32_t)&USART3->DR;
    DMA_InitStructure.DMA_Memory0BaseAddr = (uint32_t)uart3_tx_buf;
    DMA_InitStructure.DMA_DIR = DMA_DIR_MemoryToPeripheral;
    DMA_InitStructure.DMA_BufferSize = 0; 
    DMA_InitStructure.DMA_PeripheralInc = DMA_PeripheralInc_Disable;
    DMA_InitStructure.DMA_MemoryInc = DMA_MemoryInc_Enable;
    DMA_InitStructure.DMA_PeripheralDataSize = DMA_PeripheralDataSize_Byte;
    DMA_InitStructure.DMA_MemoryDataSize = DMA_MemoryDataSize_Byte;
    DMA_InitStructure.DMA_Mode = DMA_Mode_Normal; 
    DMA_InitStructure.DMA_Priority = DMA_Priority_Medium;
    DMA_InitStructure.DMA_FIFOMode = DMA_FIFOMode_Disable;
    DMA_Init(DMA1_Stream3, &DMA_InitStructure);

    // --- RX DMA 配置 (DMA1, Stream 1, Channel 4) ---
    DMA_DeInit(DMA1_Stream1);
    DMA_InitStructure.DMA_Channel = DMA_Channel_4;
    DMA_InitStructure.DMA_PeripheralBaseAddr = (uint32_t)&USART3->DR;
    DMA_InitStructure.DMA_Memory0BaseAddr = (uint32_t)uart3_rx_buf;
    DMA_InitStructure.DMA_DIR = DMA_DIR_PeripheralToMemory;
    DMA_InitStructure.DMA_BufferSize = UART3_RX_BUF_SIZE;
    DMA_InitStructure.DMA_Mode = DMA_Mode_Circular; 
    DMA_InitStructure.DMA_Priority = DMA_Priority_High; 
    DMA_Init(DMA1_Stream1, &DMA_InitStructure);

    // 2. 使能串口 DMA 发送和接收请求
    USART_DMACmd(USART3, USART_DMAReq_Tx, ENABLE);
    USART_DMACmd(USART3, USART_DMAReq_Rx, ENABLE);

    // 3. 使能 IDLE 空闲中断
    USART_ITConfig(USART3, USART_IT_IDLE, ENABLE);

    // 4. 启动接收 DMA
    DMA_Cmd(DMA1_Stream1, ENABLE);
}
// 串口3发送一个字节（阻塞方式）
void Serial_SendByte(uint8_t Byte)
{
	while (USART_GetFlagStatus(USART3, USART_FLAG_TXE) == RESET)
    ;	// 等待发送数据寄存器为空
  USART_SendData(USART3, Byte);
}
/**
  * @brief  串口3发送一个数组
  * @param  *Array 要发送的数组
  * @param  Length 要发送的数组长度
  * @retval 无
  */
void Serial_SendArray(uint8_t *Array, uint16_t Length)
{
	uint16_t i;
	for (i = 0; i < Length; i ++)
	{
		Serial_SendByte(Array[i]);
	}
}
/**
  * @brief  串口3发送字符串
  * @param  *String 要发送的字符串
  * @retval 无
  */
void Serial_SendString(char *String)
{
	uint8_t i;
	for (i = 0; String[i] != '\0'; i ++)	// '\0'是字符串结束标志，一直for循环到字符串末尾
	{
		Serial_SendByte(String[i]);
	}
}
/**
  * @brief  次方计算
  * @retval 返回值：X的Y次方
  */
uint32_t Serial_Pow(uint32_t X, uint32_t Y)
{
	uint32_t Result = 1;
	while (Y --)
	{
		Result *= X;
	}
	return Result;
}

/**
  * @brief  串口3发送数字
  * @param  Number 要发送的数字
  * @param  Length 要发送的数字的长度
  * @retval 无
  */
void Serial_SendNumber(uint32_t Number, uint8_t Length)
{
	uint8_t i;
	for (i = 0; i < Length; i ++)
	{
		Serial_SendByte(Number / Serial_Pow(10, Length - i - 1) % 10 + '0');
	}
}



void lcd_send_num(char* name, int showdata)
{
    Serial_SendString(name);

    Serial_SendString("=");
     Serial_SendNumber(showdata,5);
    // Serial_SendString(showdata);
    Serial_SendByte(0xFF);Serial_SendByte(0xFF);Serial_SendByte(0xFF);
}
void lcd_send_floatnum(char* name, float showdata)
{
    Serial_SendString(name);

    Serial_SendString("=");
     Serial_SendNumber((int)(showdata*100),5);
    
    Serial_SendByte(0xFF);Serial_SendByte(0xFF);Serial_SendByte(0xFF);
}
// 串口屏发送字符串指令（带控件名和结束符0xFF）
void lcd_send_string(char* name, char* showdata)
{
    // 发送控件名称
    Serial_SendString(name);
    // 发送等号和左引号
    Serial_SendString("=\"");
    // 发送要显示的字符串内容
    Serial_SendString(showdata);
    // 发送右引号和结束符（串口屏协议：以三个0xFF结尾）
    Serial_SendString("\"");
    Serial_SendByte(0xFF);
    Serial_SendByte(0xFF);
    Serial_SendByte(0xFF);
}

// USART1 中断服务函数 - 调试串口接收处理
void USART1_IRQHandler(void)
{
	u8 Res;
#if SYSTEM_SUPPORT_OS 		// 如果SYSTEM_SUPPORT_OS为真，则需要支持OS
	OSIntEnter();    
#endif
	if(USART_GetITStatus(USART1, USART_IT_RXNE) != RESET)  // 接收中断（接收到的数据必须以0x0d 0x0a结尾）
	{
		Res = USART_ReceiveData(USART1); // 读取接收到的数据
		
		if((USART_RX_STA&0x8000)==0) // 接收未完成
		{
			if(USART_RX_STA&0x4000) // 接收到了0x0d
			{
				if(Res!=0x0a) USART_RX_STA=0; // 接收错误，重新开始
				else USART_RX_STA|=0x8000;	// 接收完成了 
			}
			else // 还没收到0X0D
			{	
				if(Res==0x0d) USART_RX_STA|=0x4000;
				else
				{
					USART_RX_BUF[USART_RX_STA&0X3FFF]=Res ;
					USART_RX_STA++;
					if(USART_RX_STA>(USART_REC_LEN-1)) USART_RX_STA=0; // 接收数据错误，重新开始接收	  
				}		 
			}
		}   		 
  } 
#if SYSTEM_SUPPORT_OS 	// 如果SYSTEM_SUPPORT_OS为真，则需要支持OS
	OSIntExit();  											 
#endif
} 
#endif	

 
 
/*********************************************************************
 * @fn      USART3_IRQHandler
 *
 * @brief   This function handles USART1 global interrupt request.
 *
 * @return  none
 */
void USART3_IRQHandler(void)
{
    if (USART_GetITStatus(USART3, USART_IT_IDLE) != RESET)
    {
        uint16_t rx_len;
        volatile uint8_t temp;
        
        // 清除 IDLE 空闲标志（必须先读SR再读DR才能清除）
        temp = USART3->SR;
        temp = USART3->DR;

        // 先关闭 RX DMA，等待关闭成功
        DMA_Cmd(DMA1_Stream1, DISABLE);
        while(DMA_GetCmdStatus(DMA1_Stream1) != DISABLE);

        // 计算实际接收到的字节数
        rx_len = UART3_RX_BUF_SIZE - DMA_GetCurrDataCounter(DMA1_Stream1);

        if (rx_len >= 3 && uart3_rx_buf[rx_len-2] == 0x0D && uart3_rx_buf[rx_len-1] == 0x0A)
        {
            command = uart3_rx_buf[0]; 
            frame_received = END_FRAME_FLAG;
        }

        // 清除 Stream 1 传输完成标志位
        DMA_ClearFlag(DMA1_Stream1, DMA_FLAG_TCIF1 | DMA_FLAG_TEIF1 | DMA_FLAG_FEIF1 | DMA_FLAG_DMEIF1);
        
        // 重置缓冲区指针并重新启动 DMA 接收
        DMA_SetCurrDataCounter(DMA1_Stream1, UART3_RX_BUF_SIZE);
        DMA_Cmd(DMA1_Stream1, ENABLE);
    }
}
// 向串口屏发送纯字符串（不添加控件名和引号），结尾自动追加 0xFF 0xFF 0xFF
void lcd_send_string_raw(char *str)
{
    while(*str)
    {
        USART_SendData(USART3, *str++); 
        while(USART_GetFlagStatus(USART3, USART_FLAG_TXE) == RESET);
    }
    // 发送 3 个 0xFF 结束符（串口屏指令结束标志）
    for(int j=0; j<3; j++)
    {
        USART_SendData(USART3, 0xFF);
        while(USART_GetFlagStatus(USART3, USART_FLAG_TXE) == RESET);
    }
}
void uart3_send_dma(char *str) {

    DMA_Cmd(DMA1_Stream3, DISABLE);
    while (DMA_GetCmdStatus(DMA1_Stream3) != DISABLE); 
    
    uint16_t len = strlen(str);
    if(len > UART3_TX_BUF_SIZE) len = UART3_TX_BUF_SIZE;
    
    // 复制数据到 DMA 发送缓冲区
    memcpy(uart3_tx_buf, str, len);
    
    // 清除 Stream 3 传输完成标志位
    DMA_ClearFlag(DMA1_Stream3, DMA_FLAG_TCIF3 | DMA_FLAG_TEIF3 | DMA_FLAG_FEIF3 | DMA_FLAG_DMEIF3);
    
    // 设置 DMA 传输长度并启动发送
    DMA_SetCurrDataCounter(DMA1_Stream3, len);
    DMA_Cmd(DMA1_Stream3, ENABLE);
}
void uart2_send_dma(char *str) {
    uint16_t len = strlen(str);
    while (DMA_GetCmdStatus(DMA1_Stream6) != DISABLE);
    memcpy(uart2_tx_buf, str, len);
    DMA_ClearFlag(DMA1_Stream6, DMA_FLAG_TCIF6 | DMA_FLAG_TEIF6);
    DMA_SetCurrDataCounter(DMA1_Stream6, len);
    DMA_Cmd(DMA1_Stream6, ENABLE);
}


void lcd_send_string_dma(char* name, char* showdata) {
    char temp[64];
    sprintf(temp, "%s=\"%s\"\xFF\xFF\xFF", name, showdata);
    uart3_send_dma(temp);
}




void USART2_IRQHandler(void) {
    uint8_t temp;
    uint16_t rx_cnt;

    if(USART_GetITStatus(USART2, USART_IT_IDLE) != RESET) {
        temp = USART2->SR; temp = USART2->DR; (void)temp; // 清除空闲标志

        DMA_Cmd(DMA1_Stream5, DISABLE); 
        while(DMA_GetCmdStatus(DMA1_Stream5) != DISABLE);
        rx_cnt = Usart2_Receive_size - DMA_GetCurrDataCounter(DMA1_Stream5);
        
        if(rx_cnt > 0) {
            /** 数据长度小于512时，拷贝到 ESP8266 缓冲区 **/
            // 当 connect 从 0 变为 1 时，上报数据给服务器
            if(rx_cnt < 512) {
                memcpy(esp8266_buf, Usart2_Buff, rx_cnt);
                esp8266_buf[rx_cnt] = '\0'; // 加字符串结束符，防止 strstr 越界
            }

            // --- 根据连接状态分发数据 ---
            if(!connect) { 
                memcpy(Usart2_Receive_Buff, Usart2_Buff, rx_cnt);
                Usart2_Receive_Buff[rx_cnt] = '\0'; 
                Usart2_Receive_ok = 1;
            } else { 
                // 已连接：数据存入环形缓冲区（移动写入指针）
                memcpy(WIFI_RxDataInPtr, Usart2_Buff, rx_cnt);
                WIFI_RxDataInPtr += RBUFF_UNIT;
                if(WIFI_RxDataInPtr == WIFI_RxDataEndPtr) 
                    WIFI_RxDataInPtr = WIFI_RxDataBuf[0];
            }
        }

        DMA_ClearFlag(DMA1_Stream5, DMA_FLAG_TCIF5 | DMA_FLAG_HTIF5 | DMA_FLAG_TEIF5 | DMA_FLAG_DMEIF5 | DMA_FLAG_FEIF5);
        memset(Usart2_Buff, 0, Usart2_Receive_size); 
        DMA_SetCurrDataCounter(DMA1_Stream5, Usart2_Receive_size); 
        DMA_Cmd(DMA1_Stream5, ENABLE); 
    }
}




//     WIFI
void UsartPrintf(USART_TypeDef *USARTx, char *fmt,...)
{

	unsigned char UsartPrintfBuf[296];
	va_list ap;
	unsigned char *pStr = UsartPrintfBuf;
	
	va_start(ap, fmt);
	vsnprintf((char *)UsartPrintfBuf, sizeof(UsartPrintfBuf), fmt, ap);							// 格式化字符串
	va_end(ap);
	
	while(*pStr != 0)
	{
		USART_SendData(USARTx, *pStr++);
		while(USART_GetFlagStatus(USARTx, USART_FLAG_TC) == RESET);
	}

}
/************************************************************
*	函数名称：	Usart_SendString
*
*	函数功能：	通用串口数据发送
*
*	入口参数：	USARTx：串口号
*				str：要发送的数据
*				len：数据长度
*
*	返回参数：	无
*
*	说明：		
************************************************************/
void Usart_SendString(USART_TypeDef *USARTx, unsigned char *str, unsigned short len)
{

	unsigned short count = 0;
	
	for(; count < len; count++)
	{
		USART_SendData(USARTx, *str++);								// 发送数据
		while(USART_GetFlagStatus(USARTx, USART_FLAG_TC) == RESET);		// 等待发送完成
	}

}

// UART4 for K230 communication - 字符串帧协议
char uart4_rx_buf[UART4_RX_BUF_SIZE];
volatile uint16_t uart4_rx_index = 0;
volatile uint8_t uart4_msg_ready = 0;

// UART4 init (PC10-TX, PC11-RX)
void uart4_init(uint32_t bound)
{
    GPIO_InitTypeDef GPIO_InitStructure;
    USART_InitTypeDef USART_InitStructure;
    NVIC_InitTypeDef NVIC_InitStructure;
    
    // Enable clocks
    RCC_AHB1PeriphClockCmd(RCC_AHB1Periph_GPIOC, ENABLE);
    RCC_APB1PeriphClockCmd(RCC_APB1Periph_UART4, ENABLE);
    
    // Pin remap
    GPIO_PinAFConfig(GPIOC, GPIO_PinSource10, GPIO_AF_UART4);
    GPIO_PinAFConfig(GPIOC, GPIO_PinSource11, GPIO_AF_UART4);
    
    // GPIO config
    GPIO_InitStructure.GPIO_Pin = GPIO_Pin_10 | GPIO_Pin_11;
    GPIO_InitStructure.GPIO_Mode = GPIO_Mode_AF;
    GPIO_InitStructure.GPIO_Speed = GPIO_Speed_50MHz;
    GPIO_InitStructure.GPIO_OType = GPIO_OType_PP;
    GPIO_InitStructure.GPIO_PuPd = GPIO_PuPd_UP;
    GPIO_Init(GPIOC, &GPIO_InitStructure);
    
    // UART config
    USART_InitStructure.USART_BaudRate = bound;
    USART_InitStructure.USART_WordLength = USART_WordLength_8b;
    USART_InitStructure.USART_StopBits = USART_StopBits_1;
    USART_InitStructure.USART_Parity = USART_Parity_No;
    USART_InitStructure.USART_HardwareFlowControl = USART_HardwareFlowControl_None;
    USART_InitStructure.USART_Mode = USART_Mode_Rx | USART_Mode_Tx;
    USART_Init(UART4, &USART_InitStructure);
    
    // Enable RX interrupt
    USART_ITConfig(UART4, USART_IT_RXNE, ENABLE);
    
    // Enable UART
    USART_Cmd(UART4, ENABLE);
    
    // NVIC config
    NVIC_InitStructure.NVIC_IRQChannel = UART4_IRQn;
    NVIC_InitStructure.NVIC_IRQChannelPreemptionPriority = 2;
    NVIC_InitStructure.NVIC_IRQChannelSubPriority = 2;
    NVIC_InitStructure.NVIC_IRQChannelCmd = ENABLE;
    NVIC_Init(&NVIC_InitStructure);
}

// UART4 发送单个字节（直接操作寄存器方式）
void uart4_send_byte(uint8_t data)
{
    while((UART4->SR & 0x80) == 0);  // 等待发送寄存器空 TXE位
    UART4->DR = data;                // 直接写DR寄存器
}

// Send string via UART4
void uart4_send_string(uint8_t *str, uint16_t len)
{
    uint16_t i;
    for(i = 0; i < len; i++)
    {
        uart4_send_byte(str[i]);
    }
}

// UART4 中断服务函数 - 字符串帧协议（以换行符分隔）
void UART4_IRQHandler(void)
{
    if(UART4->SR & (1 << 5))  // RXNE接收非空标志位
    {
        char ch = UART4->DR;  // 直接读DR寄存器
        
        if(ch == '\n')  // 收到换行符，一帧结束
        {
            uart4_rx_buf[uart4_rx_index] = '\0';
            uart4_msg_ready = 1;
            uart4_rx_index = 0;
        }
        else
        {
            if(uart4_rx_index < UART4_RX_BUF_SIZE - 1)
            {
                uart4_rx_buf[uart4_rx_index++] = ch;
            }
        }
    }
}

// USART6 init (PC6-TX, PC7-RX) - 上传云端，用于数据上报和远程控制
void uart6_init(uint32_t bound)
{
    GPIO_InitTypeDef GPIO_InitStructure;
    USART_InitTypeDef USART_InitStructure;
    NVIC_InitTypeDef NVIC_InitStructure;
    
    // Enable clocks - APB2挂载，与USART1同组
    RCC_AHB1PeriphClockCmd(RCC_AHB1Periph_GPIOC, ENABLE);
    RCC_APB2PeriphClockCmd(RCC_APB2Periph_USART6, ENABLE);
    
    // Pin remap - PC6, PC7
    GPIO_PinAFConfig(GPIOC, GPIO_PinSource6, GPIO_AF_USART6);
    GPIO_PinAFConfig(GPIOC, GPIO_PinSource7, GPIO_AF_USART6);
    
    // GPIO config
    GPIO_InitStructure.GPIO_Pin = GPIO_Pin_6 | GPIO_Pin_7;
    GPIO_InitStructure.GPIO_Mode = GPIO_Mode_AF;
    GPIO_InitStructure.GPIO_Speed = GPIO_Speed_50MHz;
    GPIO_InitStructure.GPIO_OType = GPIO_OType_PP;
    GPIO_InitStructure.GPIO_PuPd = GPIO_PuPd_UP;
    GPIO_Init(GPIOC, &GPIO_InitStructure);
    
    // USART config - 同USART1设置
    USART_InitStructure.USART_BaudRate = bound;
    USART_InitStructure.USART_WordLength = USART_WordLength_8b;
    USART_InitStructure.USART_StopBits = USART_StopBits_1;
    USART_InitStructure.USART_Parity = USART_Parity_No;
    USART_InitStructure.USART_HardwareFlowControl = USART_HardwareFlowControl_None;
    USART_InitStructure.USART_Mode = USART_Mode_Rx | USART_Mode_Tx;
    USART_Init(USART6, &USART_InitStructure);
    
    // Enable RXNE interrupt
    USART_ITConfig(USART6, USART_IT_RXNE, ENABLE);
    
    // NVIC config
    NVIC_InitStructure.NVIC_IRQChannel = USART6_IRQn;
    NVIC_InitStructure.NVIC_IRQChannelPreemptionPriority = 2;
    NVIC_InitStructure.NVIC_IRQChannelSubPriority = 0;
    NVIC_InitStructure.NVIC_IRQChannelCmd = ENABLE;
    NVIC_Init(&NVIC_InitStructure);
    
    // Enable USART6
    USART_Cmd(USART6, ENABLE);
}

// USART6 中断服务函数 - 接收云端/K230 控制指令
// 支持两种指令：
// 1. 单字符指令：'2' -> B电机目标值 +3700（约+5度）
//                 '3' -> B电机目标值 -3700（约-5度）
// 2. 字符串指令：以 \r\n 结尾的帧，如 "motor1=10,motor2=20,motor3=30\r\n"
void USART6_IRQHandler(void)
{
    uint8_t data;
    if (USART_GetITStatus(USART6, USART_IT_RXNE) != RESET)
    {
        data = (uint8_t)USART_ReceiveData(USART6);

        // 云端/K230 单字符快速控制命令
        if (data == '2' || data == '3')
        {
            command = data;
            cloud_cmd_flag = 1;
            frame_received = END_FRAME_FLAG;
        }
        else
        {
            // 其他字符按字符串协议缓存，以 \r\n 作为帧结束
            if (usart6_rx_len < USART6_RX_BUF_SIZE - 1)
            {
                usart6_rx_buf[usart6_rx_len++] = data;
                if (usart6_rx_len >= 2 &&
                    usart6_rx_buf[usart6_rx_len - 2] == '\r' &&
                    usart6_rx_buf[usart6_rx_len - 1] == '\n')
                {
                    usart6_rx_buf[usart6_rx_len] = '\0';
                    usart6_rx_ready = 1;
                    usart6_rx_len = 0;
                }
            }
            else
            {
                usart6_rx_len = 0; // 缓冲区溢出，重置
            }
        }
    }
}

// USART6 printf - 格式化数据上传到云端/串口助手
void Usart6_Printf(char *fmt,...)
{
	unsigned char UsartPrintfBuf[296];
	va_list ap;
	unsigned char *pStr = UsartPrintfBuf;
	
	va_start(ap, fmt);
	vsnprintf((char *)UsartPrintfBuf, sizeof(UsartPrintfBuf), fmt, ap);
	va_end(ap);
	
	while(*pStr != 0)
	{
		// 使用寄存器直接发送，与USART1 UsartPrintf一样
		while((USART6->SR & 0x80) == 0);  // 等待TXE
		USART6->DR = *pStr++;
	}
}








