#ifndef __TRAJECTORY_H
#define __TRAJECTORY_H

#include "stm32f10x.h"

// 轨迹模块对外输出的目标角度
typedef struct {
    float target_x;  // X轴期望角度
    float target_y;  // Y轴期望角度
	float display_time;
} Trajectory_Data_t;

extern Trajectory_Data_t traj;

// 初始化
void Trajectory_Init(void);

// 核心更新函数 (需要在 5ms 的定时器中断中周期性调用)
void Trajectory_Update(void);

#endif
