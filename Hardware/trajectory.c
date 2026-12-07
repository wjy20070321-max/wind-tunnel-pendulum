#include "trajectory.h"
#include "hmi.h"    
#include <math.h>   
#include "buzzer.h"  

#define PI 3.14159265f
#define PENDULUM_L  72.0f 
#define DT 0.005f  
#define NATURAL_T  1.50332f 
#define OMEGA      (2.0f * PI / NATURAL_T)

Trajectory_Data_t traj;

static float run_time = 0.0f; 

// 状态机追踪变量
static uint8_t last_mode = 0;       
static uint8_t is_stable = 0;       
static uint16_t beep_countdown = 0; 

// 将设定的长度(cm)转换为对应的角度(度)
static float Length_To_Angle(float length_cm)
{
    float angle_rad = asinf((length_cm / 2.0f) / PENDULUM_L);
    return angle_rad * (180.0f / PI);
}

void Trajectory_Init(void)
{
    traj.target_x = 0.0f;
    traj.target_y = 0.0f;
    traj.display_time = 0.0f; 
    run_time = 0.0f;
}

void Trajectory_Update(void)
{
    float target_amplitude_final = 0.0f; 

    float Amplitude_X = 0.0f; // X轴最终振幅
    float Amplitude_Y = 0.0f; // Y轴最终振幅
    float Phase_Diff = 0.0f;  // X与Y的相位差
    
    float angle_rad = 0.0f;  
    
    // ==========================================
    // 模式切换瞬间，重置所有状态
    // ==========================================
    if (hmi.mode != last_mode) {
        last_mode = hmi.mode;
        is_stable = 0;              
        traj.display_time = 0.0f;   
        beep_countdown = 0;         
        Buzzer_Off();               
        run_time = 0.0f; 
    } 

    // 底层物理时间必须永远在跑
    run_time += DT;

    // ==========================================
    // 目标振幅与相位计算
    // ==========================================
    switch (hmi.mode)
    {
        case MODE_IDLE:
        case MODE_4: 
            run_time = 0.0f;
            break;

        case MODE_1: // 直线 50cm
            target_amplitude_final = Length_To_Angle(55.0f); 
            Phase_Diff = 0.0f; 
            Amplitude_X = target_amplitude_final; 
            Amplitude_Y = 0.0f;
            break;

        case MODE_2: // 任意长度直线
            target_amplitude_final = Length_To_Angle(hmi.target_len);
            Phase_Diff = 0.0f; 
            Amplitude_X = target_amplitude_final; 
            Amplitude_Y = 0.0f;
            break;

        case MODE_3: // 指定方向和长度直线
			target_amplitude_final = Length_To_Angle(hmi.target_len)* 0.85f;
            angle_rad = -hmi.target_angle * (PI / 180.0f);

            // ==========================================
            // ? 核心补偿点：振幅硬件微调 ?
            // ==========================================
            // 因为线偏向 Y 轴，所以我们给 X 轴加倍数，把线“拉”回来。
            // 现在的 1.2f 是我给的初始估算值 (也就是让 X 轴发力 120%)。
            float X_Scale = 1.4f; 
            float Y_Scale = 1.0f; 
            
            Amplitude_X = target_amplitude_final * cosf(angle_rad) * X_Scale; 
            Amplitude_Y = target_amplitude_final * sinf(angle_rad) * Y_Scale;
            // ? 核心补偿点：手动给 Y 轴加偏置
            // 如果椭圆是逆时针/顺时针，就在这里调正负号和大小
            Phase_Diff = -0.025; 

            break;

		case MODE_5: // 画圆
            // 1. 整体大小缩放（建议和模式三保持一致，比如乘个 0.8f）
            target_amplitude_final = Length_To_Angle(hmi.target_radius * 2.0f) * 0.95f; 
            
            // ==========================================
            // ? 核心修改：引入你在模式三调好的物理补偿 ?
            // ==========================================
            // ?? 务必把 1.6f 换成你在模式三里能画出完美 45度斜线的那个数值！
            float Circle_X_Scale = 1.3f; 
            float Circle_Y_Scale = 1.1f; 
            
            Amplitude_X = target_amplitude_final * Circle_X_Scale;
            Amplitude_Y = target_amplitude_final * Circle_Y_Scale;

            // 2. 相位补偿：在标准 90 度 (PI / 2.0f) 的基础上，加上你的补偿值
            // ?? 务必把 -0.15f 换成你在模式三里把椭圆压成直线的那个数值！
            Phase_Diff = (PI / 2.0f) -0.025f; 
            break;

        case MODE_6: // 椭圆
            target_amplitude_final = Length_To_Angle(30.0f); 
            Phase_Diff = PI / 2.0f; 
            Amplitude_X = target_amplitude_final;
            Amplitude_Y = target_amplitude_final * 0.5f; 
            break;

        default:
            break;
    }

    // ==========================================
    // 瞬间稳定与蜂鸣器逻辑
    // ==========================================
    if (hmi.mode != MODE_IDLE && hmi.mode != MODE_4)
    {
        if (is_stable == 0 && target_amplitude_final > 0) {
            is_stable = 1;        
            beep_countdown = 100; 
        }
    }
    
    if (beep_countdown > 0) {
        beep_countdown--;
        Buzzer_On();   
    } else {
        Buzzer_Off();  
    }

    // ==========================================
    // 统一的李萨如目标方程
    // ==========================================
    float Alpha = OMEGA * run_time; 

    traj.target_x = Amplitude_X * sinf(Alpha);
    traj.target_y = Amplitude_Y * sinf(Alpha + Phase_Diff);
}
