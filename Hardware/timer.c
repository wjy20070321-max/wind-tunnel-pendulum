#include "timer.h"
#include "pid.h"
#include "mixer.h"
#include "trajectory.h"
#include "jy61p.h"
#include "hmi.h"
#include "motor.h"

// ================= 修复报错：引入你实际的 PID 变量名 =================
extern PID_TypeDef pid_angle_x; 
extern PID_TypeDef pid_angle_y;
extern PID_TypeDef pid_rate_x;  
extern PID_TypeDef pid_rate_y;  
// =====================================================================

uint16_t current_base_pwm = 0;

/**
  * @brief  TIM4 初始化，产生 5ms 的定时中断
  */
void Timer4_Init(void)
{
    TIM_TimeBaseInitTypeDef TIM_TimeBaseStructure;
    NVIC_InitTypeDef NVIC_InitStructure;

    RCC_APB1PeriphClockCmd(RCC_APB1Periph_TIM4, ENABLE);

    TIM_TimeBaseStructure.TIM_Period = 5000 - 1; 
    TIM_TimeBaseStructure.TIM_Prescaler = 72 - 1; 
    TIM_TimeBaseStructure.TIM_ClockDivision = TIM_CKD_DIV1;
    TIM_TimeBaseStructure.TIM_CounterMode = TIM_CounterMode_Up;
    TIM_TimeBaseInit(TIM4, &TIM_TimeBaseStructure);

    NVIC_InitStructure.NVIC_IRQChannel = TIM4_IRQn;
    NVIC_InitStructure.NVIC_IRQChannelPreemptionPriority = 1; 
    NVIC_InitStructure.NVIC_IRQChannelSubPriority = 0;
    NVIC_InitStructure.NVIC_IRQChannelCmd = ENABLE;
    NVIC_Init(&NVIC_InitStructure);

    TIM_ClearITPendingBit(TIM4, TIM_IT_Update);
    TIM_ITConfig(TIM4, TIM_IT_Update, ENABLE);
    TIM_Cmd(TIM4, ENABLE);
}

/**
  * @brief  TIM4 中断服务函数 (系统的绝对心脏)
  */
void TIM4_IRQHandler(void)
{
    float thrust_x = 0;
    float thrust_y = 0;
    
    // 建立静态变量，用于记录上一次的模式，初始化为 255 (不可能的模式)
    static uint8_t last_mode = 255; 

    // 检查是否是更新中断
    if (TIM_GetITStatus(TIM4, TIM_IT_Update) != RESET)
    {
        TIM_ClearITPendingBit(TIM4, TIM_IT_Update); // 清除标志位

        // ================= 核心：6个模式的独立 PID 动态切换 =================
        // 当检测到模式发生变化，且不是切入待机模式时，装载对应的 PID 参数
        if (hmi.mode != last_mode && hmi.mode != MODE_IDLE) 
        {
            switch (hmi.mode) 
            {
                case 1:
                    // 模式 1：我把你 pid.c 里面目前的参数搬到这里来了
                    pid_angle_x.Kp = 3.03f;  pid_angle_x.Ki = 0.00f;  pid_angle_x.Kd = 25.755f;
                    pid_rate_x.Kp  = 3.5f; pid_rate_x.Ki  = 0.00f; pid_rate_x.Kd  = 0.0f;
                    
                    pid_angle_y.Kp = 0.35f;  pid_angle_y.Ki = 0.00f;  pid_angle_y.Kd = 3.755f;
                    pid_rate_y.Kp  = 8.5f; pid_rate_y.Ki  = 0.00f; pid_rate_y.Kd  = 0.0f;
					current_base_pwm = 200;
                    break;
                case 2:
                    // 模式 2 参数 (目前填的也是默认值，你可以后续自己改)
                    pid_angle_x.Kp = 2.68f;  pid_angle_x.Ki = 0.00f;  pid_angle_x.Kd = 3.755f;
                    pid_rate_x.Kp  = 1.8f; pid_rate_x.Ki  = 0.00f; pid_rate_x.Kd  = 0.0f;
                    
                    pid_angle_y.Kp = 0.35f;  pid_angle_y.Ki = 0.00f;  pid_angle_y.Kd = 3.755f;
                    pid_rate_y.Kp  = 8.5f; pid_rate_y.Ki  = 0.00f; pid_rate_y.Kd  = 0.0f;
					current_base_pwm = 154;
                    break;
                case 3:
                    // 模式 3 参数
                    pid_angle_x.Kp = 1.25f;  pid_angle_x.Ki = 0.00f;  pid_angle_x.Kd = 3.755f;
                    pid_rate_x.Kp  = 2.8f; pid_rate_x.Ki  = 0.00f; pid_rate_x.Kd  = 0.0f;
                    
                    pid_angle_y.Kp = 3.05f;  pid_angle_y.Ki = 0.00f;  pid_angle_y.Kd = 10.755f;
                    pid_rate_y.Kp  = 3.8f; pid_rate_y.Ki  = 0.00f; pid_rate_y.Kd  = 0.0f;
					current_base_pwm = 124;
                    break;
                case 4:
                    // 模式 4 (发疯模式) 参数
                    pid_angle_x.Kp = 15.6f;  pid_angle_x.Ki = 0.03f;  pid_angle_x.Kd = 0.5f;
                    pid_rate_x.Kp  = 5.5f; pid_rate_x.Ki  = 0.003f; pid_rate_x.Kd  = 0.065f;
                    
                    pid_angle_y.Kp = 15.0f;  pid_angle_y.Ki = 0.05f;  pid_angle_y.Kd = 0.1f;
                    pid_rate_y.Kp  = 5.5f; pid_rate_y.Ki  = 0.003f; pid_rate_y.Kd  = 0.065f;
					current_base_pwm = 0;
                    break;
                case 5:
                    // 模式 5 参数
                    pid_angle_x.Kp = 2.85f;  pid_angle_x.Ki = 0.00f;  pid_angle_x.Kd = 2.55f;
                    pid_rate_x.Kp  = 3.8f; pid_rate_x.Ki  = 0.00f; pid_rate_x.Kd  = 0.0f;
                    
                    pid_angle_y.Kp = 3.35f;  pid_angle_y.Ki = 0.00f;  pid_angle_y.Kd = 3.55f;
                    pid_rate_y.Kp  = 4.0f; pid_rate_y.Ki  = 0.00f; pid_rate_y.Kd  = 0.0f;
					current_base_pwm = 124;
                    break;
                case 6:
                    // 模式 6 参数
                    pid_angle_x.Kp = 2.33f;  pid_angle_x.Ki = 0.00f;  pid_angle_x.Kd = 5.755f;
                    pid_rate_x.Kp  = 1.5f; pid_rate_x.Ki  = 0.00f; pid_rate_x.Kd  = 0.05f;
                    
                    pid_angle_y.Kp = 1.35f;  pid_angle_y.Ki = 0.00f;  pid_angle_y.Kd = 5.755f;
                    pid_rate_y.Kp  = 1.5f; pid_rate_y.Ki  = 0.00f; pid_rate_y.Kd  = 0.025f;
					current_base_pwm = 244;
                    break;
                default:
                    break;
            }
            // 更新记录，保证这些赋值代码在切换后只执行一次
            last_mode = hmi.mode; 
        }
        // ====================================================================

        // ================= 核心控制逻辑开始 =================
        if (hmi.mode == MODE_IDLE) 
        {
            Motor_Stop_All();
        }
        else 
        {
            Trajectory_Update(); 

            thrust_x = Cascade_PID_Calc_X(traj.target_x, jy61p.roll, jy61p.wx);
            thrust_y = Cascade_PID_Calc_Y(traj.target_y, jy61p.pitch, jy61p.wy);

            // ================= 完美保留：模式四正反馈反转 =================
            if (hmi.mode == 4) 
            {
                thrust_x = -thrust_x;
                thrust_y = -thrust_y;
            }
            // ============================================================

            Mixer_Process(thrust_x, thrust_y);
        }
        // ================= 核心控制逻辑结束 =================
    }
}
