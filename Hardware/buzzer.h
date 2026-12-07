#ifndef __BUZZER_H
#define __BUZZER_H

#include "stm32f10x.h"

// 函数声明
void Buzzer_Init(void);
void Buzzer_On(void);
void Buzzer_Off(void);

// 简易的阻塞式短促鸣叫测试函数
void Buzzer_Beep_Test(void);

#endif
