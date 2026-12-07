#ifndef __HMI_H
#define __HMI_H

#include "stm32f10x.h"

// 定义系统工作模式宏
#define MODE_IDLE   0  // 待机停止模式
#define MODE_1      1  // 模式一：自由摆画直线 (>=50cm)
#define MODE_2      2  // 模式二：设定长度画直线 (30~60cm)
#define MODE_3      3  // 模式三：设定角度画直线
#define MODE_4      4  // 模式四：阻尼制动 (5s内静止)
#define MODE_5      5  // 模式五：画圆及抗干扰 (半径15~35cm)
#define MODE_6      6  // 模式六：发挥部分画多边形
#define MODE_99     99 // 校准归零模式

// 定义 HMI 数据结构体，用于存储屏幕下发的指令
typedef struct {
    uint8_t mode;       // 当前运行模式 (MODE_IDLE ~ MODE_6)
    float target_len;   // 设定的画线长度 (单位: cm)
    float target_angle; // 设定的摆动角度 (单位: 度)
    float target_radius;// 设定的画圆半径 (单位: cm)
} HMI_Data_t;

// 外部声明，方便 main.c 或算法层调用
extern HMI_Data_t hmi;

// ================= 函数声明 =================
void HMI_Init(void);
void HMI_Parse_Data(uint8_t *data, uint16_t len);

// --- 新增：向屏幕发送数据的函数 ---
void HMI_Send_Command(char *cmd);
void HMI_Set_Number(char *obj_name, int32_t value);

#endif
