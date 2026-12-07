#include "hmi.h"
#include "buzzer.h"
#include <stdio.h>
#include <string.h>
#include <stdlib.h>

// 实例化 HMI 数据结构体
HMI_Data_t hmi = {
    .mode = MODE_IDLE,    // 默认开机处于待机状态
    .target_len = 50.0f,  // 默认长度
    .target_angle = 0.0f, // 默认角度
    .target_radius = 20.0f// 默认半径
};

// DMA 接收缓冲区
#define HMI_RX_BUFFER_SIZE  64  
uint8_t hmi_rx_buffer[HMI_RX_BUFFER_SIZE];

/**
  * @brief  HMI 串口3 (PB10, PB11) 及 DMA 初始化
  * (保持原样，没有任何修改)
  */
void HMI_Init(void)
{
    GPIO_InitTypeDef GPIO_InitStructure;
    USART_InitTypeDef USART_InitStructure;
    NVIC_InitTypeDef NVIC_InitStructure;
    DMA_InitTypeDef DMA_InitStructure;

    RCC_APB2PeriphClockCmd(RCC_APB2Periph_GPIOB | RCC_APB2Periph_AFIO, ENABLE);
    RCC_APB1PeriphClockCmd(RCC_APB1Periph_USART3, ENABLE);
    RCC_AHBPeriphClockCmd(RCC_AHBPeriph_DMA1, ENABLE);

    GPIO_InitStructure.GPIO_Pin = GPIO_Pin_10;
    GPIO_InitStructure.GPIO_Speed = GPIO_Speed_50MHz;
    GPIO_InitStructure.GPIO_Mode = GPIO_Mode_AF_PP; 
    GPIO_Init(GPIOB, &GPIO_InitStructure);

    GPIO_InitStructure.GPIO_Pin = GPIO_Pin_11;
    GPIO_InitStructure.GPIO_Mode = GPIO_Mode_IN_FLOATING; 
    GPIO_Init(GPIOB, &GPIO_InitStructure);

    USART_InitStructure.USART_BaudRate = 9600; 
    USART_InitStructure.USART_WordLength = USART_WordLength_8b;
    USART_InitStructure.USART_StopBits = USART_StopBits_1;
    USART_InitStructure.USART_Parity = USART_Parity_No;
    USART_InitStructure.USART_HardwareFlowControl = USART_HardwareFlowControl_None;
    USART_InitStructure.USART_Mode = USART_Mode_Rx | USART_Mode_Tx;
    USART_Init(USART3, &USART_InitStructure);

    DMA_DeInit(DMA1_Channel3);
    DMA_InitStructure.DMA_PeripheralBaseAddr = (uint32_t)&USART3->DR;
    DMA_InitStructure.DMA_MemoryBaseAddr = (uint32_t)hmi_rx_buffer;
    DMA_InitStructure.DMA_DIR = DMA_DIR_PeripheralSRC;
    DMA_InitStructure.DMA_BufferSize = HMI_RX_BUFFER_SIZE;
    DMA_InitStructure.DMA_PeripheralInc = DMA_PeripheralInc_Disable;
    DMA_InitStructure.DMA_MemoryInc = DMA_MemoryInc_Enable;
    DMA_InitStructure.DMA_PeripheralDataSize = DMA_PeripheralDataSize_Byte;
    DMA_InitStructure.DMA_MemoryDataSize = DMA_MemoryDataSize_Byte;
    DMA_InitStructure.DMA_Mode = DMA_Mode_Normal; 
    DMA_InitStructure.DMA_Priority = DMA_Priority_Medium;
    DMA_InitStructure.DMA_M2M = DMA_M2M_Disable;
    DMA_Init(DMA1_Channel3, &DMA_InitStructure);

    NVIC_InitStructure.NVIC_IRQChannel = USART3_IRQn;
    NVIC_InitStructure.NVIC_IRQChannelPreemptionPriority = 2; 
    NVIC_InitStructure.NVIC_IRQChannelSubPriority = 1;
    NVIC_InitStructure.NVIC_IRQChannelCmd = ENABLE;
    NVIC_Init(&NVIC_InitStructure);

    USART_ITConfig(USART3, USART_IT_IDLE, ENABLE); 
    USART_DMACmd(USART3, USART_DMAReq_Rx, ENABLE); 
    DMA_Cmd(DMA1_Channel3, ENABLE);                
    USART_Cmd(USART3, ENABLE);                     
}

// =========================================================================
// 向屏幕发送指令的底层函数 (保持原样)
// =========================================================================
void HMI_Send_Command(char *cmd)
{
    while (*cmd)
    {
        while(USART_GetFlagStatus(USART3, USART_FLAG_TXE) == RESET);
        USART_SendData(USART3, *cmd++);
    }
    
    while(USART_GetFlagStatus(USART3, USART_FLAG_TXE) == RESET);
    USART_SendData(USART3, 0xFF);
    while(USART_GetFlagStatus(USART3, USART_FLAG_TXE) == RESET);
    USART_SendData(USART3, 0xFF);
    while(USART_GetFlagStatus(USART3, USART_FLAG_TXE) == RESET);
    USART_SendData(USART3, 0xFF);
}

void HMI_Set_Number(char *obj_name, int32_t value)
{
    char buf[32];
    sprintf(buf, "%s.val=%ld", obj_name, value);
    HMI_Send_Command(buf);
}

// =========================================================================
// ?? 核心修改区：纯字符串解析，安全防死机版本
// =========================================================================
void HMI_Parse_Data(uint8_t *data, uint16_t len)
{
    // 空数据保护
    if (len == 0) return;
    
//    // 听诊器：证明通信活着
//    Buzzer_Beep_Test();
    
    // ?? 1. 安全封口：强制将接收到的数据变成标准 C 语言字符串
    // 防止串口屏发来乱码导致后续 strstr / atof 函数跑飞死机
    if (len < HMI_RX_BUFFER_SIZE) {
        data[len] = '\0'; 
    } else {
        data[HMI_RX_BUFFER_SIZE - 1] = '\0';
    }

    char *str_data = (char *)data;

    // ?? 2. 解析模式切换指令 (支持 M1~M6, STOP)
    if      (strstr(str_data, "M1") != NULL) hmi.mode = 1;
    else if (strstr(str_data, "M2") != NULL) hmi.mode = 2;
    else if (strstr(str_data, "M3") != NULL) hmi.mode = 3;
    else if (strstr(str_data, "M4") != NULL) hmi.mode = 4;
    else if (strstr(str_data, "M5") != NULL) hmi.mode = 5;
    else if (strstr(str_data, "M6") != NULL) hmi.mode = 6;
    else if (strstr(str_data, "STOP") != NULL) hmi.mode = MODE_IDLE;
    else if (strstr(str_data, "ZERO") != NULL) hmi.mode = MODE_99;

    // ?? 3. 解析键盘输入的参数 (读取字母后面的数字)
    char *ptr = NULL;
    
    // 找 'L' (长度)，例如屏幕发来 "L55"
    ptr = strchr(str_data, 'L');
    if (ptr != NULL) {
        hmi.target_len = atof(ptr + 1); // atof 会自动把 "55" 提取成数字 55.0
        if(hmi.target_len < 30.0f) hmi.target_len = 30.0f;
        if(hmi.target_len > 60.0f) hmi.target_len = 60.0f;
    }

    // 找 'A' (角度)，例如屏幕发来 "A45"
    ptr = strchr(str_data, 'A');
    if (ptr != NULL) {
        hmi.target_angle = atof(ptr + 1);
    }

    // 找 'R' (半径)，例如屏幕发来 "R25"
    ptr = strchr(str_data, 'R');
    if (ptr != NULL) {
        hmi.target_radius = atof(ptr + 1);
        if(hmi.target_radius < 15.0f) hmi.target_radius = 15.0f;
        if(hmi.target_radius > 35.0f) hmi.target_radius = 35.0f;
    }
}

/**
  * @brief  USART3 中断服务函数 (保持原样)
  */
void USART3_IRQHandler(void)
{
    uint16_t clear_flag = 0;
    uint16_t rx_len = 0;

    if (USART_GetITStatus(USART3, USART_IT_IDLE) != RESET)
    {
        clear_flag = USART3->SR;
        clear_flag = USART3->DR; 
        (void)clear_flag;  
        
        DMA_Cmd(DMA1_Channel3, DISABLE); 
        
        rx_len = HMI_RX_BUFFER_SIZE - DMA_GetCurrDataCounter(DMA1_Channel3);
        
        if (rx_len > 0) {
            HMI_Parse_Data(hmi_rx_buffer, rx_len);
        }
        
        DMA_SetCurrDataCounter(DMA1_Channel3, HMI_RX_BUFFER_SIZE);
        DMA_Cmd(DMA1_Channel3, ENABLE); 
    }
}
