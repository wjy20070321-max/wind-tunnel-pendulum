#ifndef __JY61P_H
#define __JY61P_H

#include "stm32f10x.h"

// 定义 JY61P 数据结构体
typedef struct {
    float roll;     // 横滚角 (X轴角度)
    float pitch;    // 俯仰角 (Y轴角度)
    float yaw;      // 偏航角 (Z轴角度)
    
    float wx;       // X轴角速度 (用于PID内环)
    float wy;       // Y轴角速度 (用于PID内环)
    float wz;       // Z轴角速度
	
	// ======== 新增：软件零点偏置 ========
    float roll_offset;  
    float pitch_offset;
} JY61P_Data_t;

// 外部声明，方便其他文件(如 main.c, pid.c)调用
extern JY61P_Data_t jy61p;

// 初始化函数
void JY61P_Init(void);

// 数据解析函数 (主要供中断调用，也可外部调用)
void JY61P_Parse_Data(uint8_t *data, uint16_t len);

void JY61P_Set_Zero(void);

#endif
