#ifndef __CONFIG_H
#define __CONFIG_H

#include "stm32f10x.h" // 包含STM32标准库头文件

// --- 全局变量声明 ---
// **任务时间：倒计时总时间（秒）。验收时只需改变此变量。**
extern volatile uint32_t task_time; 

// 计时器变量，用于在定时器中断中减1
extern volatile uint32_t current_countdown; 

// 任务状态枚举
typedef enum {
    TASK_STATE_COUNTDOWN,   // 倒计时阶段 (静止)
    TASK_STATE_FORWARD,     // 循迹前进阶段 (随机轨迹)
    TASK_STATE_RETURN       // 返回起点阶段 (稳定轨迹)
} TaskState_t;

extern TaskState_t current_state;


// --- 硬件引脚定义（基于STM32F103C8T6示例） ---

// SysTick 定义 (在 system.c 中实现)
void delay_ms(uint32_t ms);


// OLED I2C引脚 (假设使用软件I2C)
#define OLED_I2C_PORT   GPIOB
#define OLED_SCL_PIN    GPIO_Pin_8
#define OLED_SDA_PIN    GPIO_Pin_9

// 电机控制引脚 (假设使用TIM4 PWM控制速度，GPIO控制方向)
// 左轮
#define MOTOR_L_PORT    GPIOB
#define MOTOR_L_PWM_PIN GPIO_Pin_6  // TIM4_CH1
#define MOTOR_L_IN1_PIN GPIO_Pin_12 
#define MOTOR_L_IN2_PIN GPIO_Pin_13 
// 右轮
#define MOTOR_R_PORT    GPIOB
#define MOTOR_R_PWM_PIN GPIO_Pin_7  // TIM4_CH2
#define MOTOR_R_IN3_PIN GPIO_Pin_14
#define MOTOR_R_IN4_PIN GPIO_Pin_15


// 循迹传感器引脚 (假设使用5路灰度，PC0-PC4)
#define TR_PORT         GPIOC
#define TR_LEFT_E_PIN   GPIO_Pin_0 // 极左 (Bit 0)
#define TR_LEFT_PIN     GPIO_Pin_1 // 左 (Bit 1)
#define TR_CENTER_PIN   GPIO_Pin_2 // 中 (Bit 2)
#define TR_RIGHT_PIN    GPIO_Pin_3 // 右 (Bit 3)
#define TR_RIGHT_E_PIN  GPIO_Pin_4 // 极右 (Bit 4)


#endif /* __CONFIG_H */
