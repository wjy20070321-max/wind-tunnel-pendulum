#include "stm32f10x.h"
#include "motor.h"
#include "jy61p.h"
#include "hmi.h"
#include "buzzer.h"
#include "pid.h"
#include "trajectory.h"
#include "timer.h"
#include "laser.h"
#include "vofa.h"

// ========================================================================
#define MODE_RELEASE      0   
#define MODE_TEST_MOTOR   1   

#define CURRENT_SYS_MODE  MODE_RELEASE   
// ========================================================================

uint8_t system_state = MODE_IDLE; 

// ==================== 全局变量定义区 ====================

// 1. 定义期望的 PWM 变量 (PID/Mixer 算出的原始值，可能是负数或超范围)
int target_pwm_x1 = 0;
int target_pwm_x2 = 0;
int target_pwm_y1 = 0;
int target_pwm_y2 = 0;

// 2. 定义实际输出的 PWM 变量 (经过限幅后，发给电机的真实值 0~7200)
uint16_t pwm_x1 = 0;
uint16_t pwm_x2 = 0;
uint16_t pwm_y1 = 0;
uint16_t pwm_y2 = 0;

int main(void)
{
    // ==================== 1. 系统级初始化 ====================
    NVIC_PriorityGroupConfig(NVIC_PriorityGroup_2);

    // ==================== 2. 各大模块硬件初始化 ====================
    Buzzer_Init();      
    Motor_Init();       
    JY61P_Init();       
    HMI_Init();         
    Laser_Init();       
    
    // ==================== 3. 算法与系统节拍初始化 ====================
    PID_Init();         
    Trajectory_Init();  
    
    VOFA_Init(115200);
    
    // 在 while 外面统一定义刷新计时器
    static uint32_t screen_refresh_tick = 0; 
    static uint32_t vofa_refresh_tick = 0; 

#if CURRENT_SYS_MODE == MODE_RELEASE
    Timer4_Init();      
#endif

    Buzzer_Beep_Test(); 

#if CURRENT_SYS_MODE == MODE_TEST_MOTOR
    uint16_t test_pwm = 2500; 
    volatile uint32_t delay_count; 
#endif

    // ==================== 4. 主循环 ====================
    while (1)
    {
#if CURRENT_SYS_MODE == MODE_RELEASE
        
        // 模式切换检测与系统重置
        if (hmi.mode != system_state)
        {
            if (hmi.mode == MODE_99) 
            {
                JY61P_Set_Zero();    
                Buzzer_Beep_Test();  
                hmi.mode = system_state; 
            }
            else 
            {
                if (hmi.mode != MODE_IDLE) {
                    Buzzer_Beep_Test(); 
                }
                PID_Clear(&pid_angle_x);
                PID_Clear(&pid_rate_x);
                PID_Clear(&pid_angle_y);
                PID_Clear(&pid_rate_y);
                
                system_state = hmi.mode; 
                // 注意：这里删掉了旧的 run_time_100ms 和 is_stable 清零逻辑，
                // 因为它们已经在 trajectory.c 里面被完美处理了！
            }
        }
        
        // =========================================================
        // VOFA+ 8通道 波形实时发送
        // =========================================================
        vofa_refresh_tick++;
        if (vofa_refresh_tick >= 20000)  
        {
            vofa_refresh_tick = 0;
            
            // 重新分配了 8 个通道，让你同时观测角度和 PWM 的期望与实际
            VOFA_JustFloat_Send(
                traj.target_x,         // d0: X轴目标角度 (完美正弦波)
                jy61p.roll,            // d1: X轴实际角度 (跟随情况)
                (float)target_pwm_x1,  // d2: X1 电机【期望 PWM】
                (float)pwm_x1,         // d3: X1 电机【实际 PWM】 (看是否被限幅截断)
                
                traj.target_y,         // d4: Y轴目标角度 
                jy61p.pitch,           // d5: Y轴实际角度 
                (float)target_pwm_y1,  // d6: Y1 电机【期望 PWM】
                (float)pwm_y1          // d7: Y1 电机【实际 PWM】 
            );
        } 

        // =========================================================
        // 淘晶驰屏幕实时数据刷新 
        // =========================================================
        screen_refresh_tick++;
        if (screen_refresh_tick >= 50000)  
        {
            screen_refresh_tick = 0;

            HMI_Set_Number("n3", (int32_t)hmi.target_radius);
            HMI_Set_Number("n4", (int32_t)jy61p.roll);
            
            // 【核心修改点】发送底层算出来的完美显示时间！
            // 乘以 10 是为了配合屏幕控件（假设你想显示 1 位小数，比如 34 代表 3.4 秒）
            HMI_Set_Number("n1", (int32_t)(traj.display_time * 10.0f)); 
            
            HMI_Set_Number("n0", (int32_t)hmi.target_len);
        }

// ---------------------------------------------------------
// 电机独立测试模式 
// ---------------------------------------------------------
#elif CURRENT_SYS_MODE == MODE_TEST_MOTOR

        Set_Motor_PWM(MOTOR_X1, test_pwm);
        for(delay_count = 0; delay_count < 8000000; delay_count++); 
        Motor_Stop_All();
        for(delay_count = 0; delay_count < 4000000; delay_count++); 

        Set_Motor_PWM(MOTOR_X2, test_pwm);
        for(delay_count = 0; delay_count < 8000000; delay_count++);
        Motor_Stop_All();
        for(delay_count = 0; delay_count < 4000000; delay_count++);

        Set_Motor_PWM(MOTOR_Y1, test_pwm);
        for(delay_count = 0; delay_count < 8000000; delay_count++);
        Motor_Stop_All();
        for(delay_count = 0; delay_count < 4000000; delay_count++);

        Set_Motor_PWM(MOTOR_Y2, test_pwm);
        for(delay_count = 0; delay_count < 8000000; delay_count++);
        Motor_Stop_All();
        for(delay_count = 0; delay_count < 8000000; delay_count++);

#endif
    } // while(1) 结束
} // main 结束
