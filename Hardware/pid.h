#ifndef __PID_H
#define __PID_H

#include "stm32f10x.h"

// 定义 PID 结构体
typedef struct {
    float Kp;           // 比例系数
    float Ki;           // 积分系数
    float Kd;           // 微分系数

    float target;       // 目标值
    float current;      // 当前测量值

    float error;        // 当前误差
    float last_error;   // 上一次误差
    float integral;     // 误差积分值

    float out_max;      // 输出限幅 (防止推力过大或溢出)
    float int_max;      // 积分限幅 (防止积分饱和，即抗风饱和)

    float output;       // PID 最终计算输出值
} PID_TypeDef;

// 外部声明4个PID控制器，方便其他模块（如调参或主程序）访问
extern PID_TypeDef pid_angle_x; // X轴角度环 (外环)
extern PID_TypeDef pid_rate_x;  // X轴角速度环 (内环)
extern PID_TypeDef pid_angle_y; // Y轴角度环 (外环)
extern PID_TypeDef pid_rate_y;  // Y轴角速度环 (内环)

// 函数声明
void PID_Init(void);

// 基础 PID 计算函数
float PID_Calc(PID_TypeDef *pid, float target, float current);

// 清除 PID 历史状态 (在切换模式时调用，防止历史积分影响新动作)
void PID_Clear(PID_TypeDef *pid);

// 串级 PID 计算 (X轴和Y轴)
float Cascade_PID_Calc_X(float target_angle, float current_angle, float current_rate);
float Cascade_PID_Calc_Y(float target_angle, float current_angle, float current_rate);

#endif
