#include "pid.h"

// 实例化4个PID控制器
PID_TypeDef pid_angle_x; 
PID_TypeDef pid_rate_x;  
PID_TypeDef pid_angle_y; 
PID_TypeDef pid_rate_y;  

/**
  * @brief  初始化单个 PID 参数的内部辅助函数
  */
static void PID_Param_Init(PID_TypeDef *pid, float p, float i, float d, float out_max, float int_max)
{
    pid->Kp = p;
    pid->Ki = i;
    pid->Kd = d;
    pid->out_max = out_max;
    pid->int_max = int_max;
    
    // 清空历史数据
    pid->target = 0;
    pid->current = 0;
    pid->error = 0;
    pid->last_error = 0;
    pid->integral = 0;
    pid->output = 0;
}

/**
  * @brief  初始化所有 PID 控制器
  * @note   这里的 Kp, Ki, Kd 参数只是我给出的【初始经验值】，
  * 上机后需要根据你的风机推力、摆杆重量进行严格调参！
  */
void PID_Init(void)
{
    // 1. X 轴 PID 初始化
    // 参数顺序：&pid, Kp, Ki, Kd, out_max, int_max
    PID_Param_Init(&pid_angle_x, 0.0f, 0.0f, 0.0f, 300.0f, 0.0f);
    PID_Param_Init(&pid_rate_x,  0.0f, 0.0f, 0.0f, 3600.0f, 2000.0f);

    // 2. Y 轴 PID 初始化 
    PID_Param_Init(&pid_angle_y, 0.0f, 0.0f, 0.0f, 300.0f, 0.0f);
    PID_Param_Init(&pid_rate_y,  0.0f, 0.0f, 0.0f, 3600.0f, 2000.0f);
}

/**
  * @brief  清空 PID 历史状态（积分和微分）
  * @param  pid: 目标 PID 结构体指针
  * @note   当系统从“模式一”切换到“模式四刹车”时，必须调用此函数清空积分，
  * 否则以前积累的积分会导致刹车不及时。
  */
void PID_Clear(PID_TypeDef *pid)
{
    pid->error = 0;
    pid->last_error = 0;
    pid->integral = 0;
    pid->output = 0;
}

/**
  * @brief  位置式 PID 核心计算函数
  * @param  pid: PID 结构体指针
  * @param  target: 目标期望值
  * @param  current: 当前传感器反馈值
  * @retval 计算后的控制输出值
  */
float PID_Calc(PID_TypeDef *pid, float target, float current)
{
    float derivative;

    pid->target = target;
    pid->current = current;
    
    // 1. 计算当前误差
    pid->error = pid->target - pid->current;
	
	// ?? 新增：加入死区容忍度，过滤微小抖动
    // 如果误差在正负 0.5 度以内，我们就认为它已经在中心了，不要再让风机发力了！
    if(pid->error < 0.5f && pid->error > -0.5f) {
        pid->error = 0.0f; 
    }

    // 2. 积分项计算 (带有抗积分饱和机制)
    pid->integral += pid->error;
    if (pid->integral > pid->int_max) {
        pid->integral = pid->int_max;
    } else if (pid->integral < -pid->int_max) {
        pid->integral = -pid->int_max;
    }

    // 3. 微分项计算
    derivative = pid->error - pid->last_error;

    // 4. 计算 PID 输出总和
    pid->output = (pid->Kp * pid->error) + 
                  (pid->Ki * pid->integral) + 
                  (pid->Kd * derivative);

    // 5. 输出限幅 (防止给电机的指令爆表)
    if (pid->output > pid->out_max) {
        pid->output = pid->out_max;
    } else if (pid->output < -pid->out_max) {
        pid->output = -pid->out_max;
    }

    // 6. 更新上一次误差，为下一次计算做准备
    pid->last_error = pid->error;

    return pid->output;
}

/**
  * @brief  X轴 串级 PID 计算
  * @param  target_angle: 期望的角度
  * @param  current_angle: 陀螺仪读取的当前 X 轴角度 (Roll或Pitch)
  * @param  current_rate: 陀螺仪读取的当前 X 轴角速度 (wx或wy)
  * @retval 最终输出的推力值 (将传递给混控模块)
  */
float Cascade_PID_Calc_X(float target_angle, float current_angle, float current_rate)
{
    float target_rate;
    float output_thrust;

    // 1. 外环计算：输入角度偏差，输出目标角速度
    target_rate = PID_Calc(&pid_angle_x, target_angle, current_angle);

    // 2. 内环计算：输入角速度偏差，输出最终电机推力
    output_thrust = PID_Calc(&pid_rate_x, target_rate, current_rate);

    return output_thrust;
}

/**
  * @brief  Y轴 串级 PID 计算
  * @param  target_angle: 期望的角度
  * @param  current_angle: 陀螺仪读取的当前 Y 轴角度 
  * @param  current_rate: 陀螺仪读取的当前 Y 轴角速度
  * @retval 最终输出的推力值
  */
float Cascade_PID_Calc_Y(float target_angle, float current_angle, float current_rate)
{
    float target_rate;
    float output_thrust;

    target_rate = PID_Calc(&pid_angle_y, target_angle, current_angle);
    output_thrust = PID_Calc(&pid_rate_y, target_rate, current_rate);

    return output_thrust;
}
