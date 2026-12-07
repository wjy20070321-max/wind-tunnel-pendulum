#ifndef __MOTOR_H
#define __MOTOR_H

#include "stm32f10x.h"

// 定义 PWM 的最大值 (根据定时器 ARR 寄存器配置决定)
// 我们设置 ARR = 7199，所以 PWM 最大值为 7200
#define PWM_MAX  3600   

// ========================================================
// 硬件接线指南 (单线 MOS 管驱动)：
// MOTOR_X1 (A电机) -> 接 PA0 
// MOTOR_X2 (D电机) -> 接 PA1 
// MOTOR_Y1 (C电机) -> 接 PA6 
// MOTOR_Y2 (B电机) -> 接 PA7 
// ========================================================

#define MOTOR_X1  1   // A电机 (TIM2_CH1 -> PA0)
#define MOTOR_X2  2   // D电机 (TIM2_CH2 -> PA1)
#define MOTOR_Y1  3   // C电机 (TIM3_CH1 -> PA6)
#define MOTOR_Y2  4   // B电机 (TIM3_CH2 -> PA7)

// 初始化电机PWM引脚和定时器
void Motor_Init(void);

// 设置指定电机的PWM占空比
void Set_Motor_PWM(uint8_t motor_id, uint16_t pwm_value);

// 紧急停止所有电机 (安全保护)
void Motor_Stop_All(void);

#endif
