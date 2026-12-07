#ifndef __MIXER_H
#define __MIXER_H

#include "stm32f10x.h"

// 动力分配计算函数
// 参数 thrust_x: X轴 PID 计算出的目标推力 (可正可负)
// 参数 thrust_y: Y轴 PID 计算出的目标推力 (可正可负)
void Mixer_Process(float thrust_x, float thrust_y);

#endif
