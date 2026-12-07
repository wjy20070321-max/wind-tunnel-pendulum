#include "vofa.h"

#include "vofa.h"

// 专门为 VOFA+ 准备的串口2初始化函数
void VOFA_Init(uint32_t baudrate)
{
    GPIO_InitTypeDef GPIO_InitStructure;
    USART_InitTypeDef USART_InitStructure;

    // 1. 开启 USART2 和 GPIOA 的时钟
    RCC_APB2PeriphClockCmd(RCC_APB2Periph_GPIOA, ENABLE);
    RCC_APB1PeriphClockCmd(RCC_APB1Periph_USART2, ENABLE);

    // 2. 配置 PA2 作为 TX (推挽复用输出)
    GPIO_InitStructure.GPIO_Pin = GPIO_Pin_2;
    GPIO_InitStructure.GPIO_Speed = GPIO_Speed_50MHz;
    GPIO_InitStructure.GPIO_Mode = GPIO_Mode_AF_PP;
    GPIO_Init(GPIOA, &GPIO_InitStructure);

    // 3. 配置 PA3 作为 RX (浮空输入，虽然现在只发不收，但也配上以防万一)
    GPIO_InitStructure.GPIO_Pin = GPIO_Pin_3;
    GPIO_InitStructure.GPIO_Mode = GPIO_Mode_IN_FLOATING;
    GPIO_Init(GPIOA, &GPIO_InitStructure);

    // 4. 配置串口参数
    USART_InitStructure.USART_BaudRate = baudrate;
    USART_InitStructure.USART_WordLength = USART_WordLength_8b;
    USART_InitStructure.USART_StopBits = USART_StopBits_1;
    USART_InitStructure.USART_Parity = USART_Parity_No;
    USART_InitStructure.USART_HardwareFlowControl = USART_HardwareFlowControl_None;
    USART_InitStructure.USART_Mode = USART_Mode_Tx | USART_Mode_Rx;
    USART_Init(USART2, &USART_InitStructure);

    // 5. 激活串口！
    USART_Cmd(USART2, ENABLE);
}

void VOFA_JustFloat_Send(float d0, float d1, float d2, float d3, float d4, float d5, float d6, float d7)
{
    // 1. 把 8 个数据装进浮点数组
    float fdata[8];
    fdata[0] = d0; fdata[1] = d1; fdata[2] = d2; fdata[3] = d3;
    fdata[4] = d4; fdata[5] = d5; fdata[6] = d6; fdata[7] = d7;

    // 2. JustFloat 帧尾不变
    uint8_t tail[4] = {0x00, 0x00, 0x80, 0x7F};

    uint8_t *p = (uint8_t *)fdata;

    // 3. 发送 8 个 float (8 * 4 = 32 个字节)
    for(uint8_t i = 0; i < 32; i++)
    {
        USART_SendData(VOFA_USART, p[i]);
        while(USART_GetFlagStatus(VOFA_USART, USART_FLAG_TC) == RESET);
    }

    // 4. 发送帧尾
    for(uint8_t i = 0; i < 4; i++)
    {
        USART_SendData(VOFA_USART, tail[i]);
        while(USART_GetFlagStatus(VOFA_USART, USART_FLAG_TC) == RESET);
    }
}
