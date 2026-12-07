#ifndef __VOFA_H
#define __VOFA_H

#include "stm32f10x.h"

#define VOFA_USART  USART2 

// 新增这一行声明！！！
void VOFA_Init(uint32_t baudrate);

// 原来的发送函数声明
void VOFA_JustFloat_Send(float d0, float d1, float d2, float d3, float d4, float d5, float d6, float d7);

#endif
