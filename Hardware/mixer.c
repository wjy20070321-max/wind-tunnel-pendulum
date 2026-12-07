#include "mixer.h"
#include "motor.h"  // 需要调用底层电机驱动

/* =======================================================
 * 引入 main.c 中定义的全局变量，用于记录状态并在 VOFA+ 观察
 * ======================================================= */
extern int target_pwm_x1;
extern int target_pwm_x2;
extern int target_pwm_y1;
extern int target_pwm_y2;

extern uint16_t pwm_x1;
extern uint16_t pwm_x2;
extern uint16_t pwm_y1;
extern uint16_t pwm_y2;

// ================= 新增：引入 timer.c 里的动态初始 PWM =================
extern uint16_t current_base_pwm; 
// =======================================================================

// (原先这里的 #define MOTOR_DEADZONE 0 已经被光荣地删除了！)

/** * @brief  动力混控与分配函数
  * @param  thrust_x: X轴 PID 输出的推力
  * @param  thrust_y: Y轴 PID 输出的推力
  */
void Mixer_Process(float thrust_x, float thrust_y)
{
    // ================= 1. X 轴动力分配 =================
    // 加入一个微小的启动门限(比如 5.0)，只有 PID 算出的推力大于这个值，才真正启动电机。
    // 这样可以完美过滤掉传感器在 0 度附近的微小抖动噪声，防止电机高频抽搐。
    if (thrust_x > 0.5f) 
    {
        // 计算期望 PWM (算上动态基础 PWM 补偿)
        target_pwm_x1 = (int)thrust_x + current_base_pwm;
        target_pwm_x2 = 0;

        // 计算实际 PWM 并进行最高限幅保护
        pwm_x1 = target_pwm_x1;
        if(pwm_x1 > 3600) pwm_x1 = 3600; 
        pwm_x2 = 0;
    }
    else if (thrust_x < -0.5f)
    {
        target_pwm_x1 = 0;
        target_pwm_x2 = (int)(-thrust_x) + current_base_pwm;

        pwm_x1 = 0;
        pwm_x2 = target_pwm_x2;
        if(pwm_x2 > 3600) pwm_x2 = 3600; 
    }
    else
    {
        // 期望推力在 [-5.0 ~ 5.0] 之间，或者为 0：电机彻底断电，让摆杆自然下垂
        target_pwm_x1 = 0;
        target_pwm_x2 = 0;
        pwm_x1 = 0;
        pwm_x2 = 0;
    }

    // ================= 2. Y 轴动力分配 =================
    if (thrust_y > 0.5f)
    {
        target_pwm_y1 = (int)thrust_y + current_base_pwm;
        target_pwm_y2 = 0;

        pwm_y1 = target_pwm_y1;
        if(pwm_y1 > 3600) pwm_y1 = 3600; 
        pwm_y2 = 0;
    }
    else if (thrust_y < -0.5f)
    {
        target_pwm_y1 = 0;
        target_pwm_y2 = (int)(-thrust_y) + current_base_pwm;

        pwm_y1 = 0;
        pwm_y2 = target_pwm_y2;
        if(pwm_y2 > 3600) pwm_y2 = 3600; 
    }
    else
    {
        target_pwm_y1 = 0;
        target_pwm_y2 = 0;
        pwm_y1 = 0;
        pwm_y2 = 0;
    }

    // ================= 3. 最终输出 =================
    // 调用底层硬件驱动，把算好的 PWM 值真正发给定时器
    // 保留了你针对硬件接线做出的特殊通道映射
    
    // X 轴的力，分配给 A 电机 (PA0) 和 C 电机 (PA6)
    Set_Motor_PWM(MOTOR_Y1, pwm_x1); // A电机: PA0 (此时 pwm_x1 控制前推力)
    Set_Motor_PWM(MOTOR_Y2, pwm_x2); // C电机: PA6 (注意！这里把 pwm_x2 给到了 Y1 这个引脚！)

    // Y 轴的力，分配给 D 电机 (PA1) 和 B 电机 (PA7)
    Set_Motor_PWM(MOTOR_X1, pwm_y1); // D电机: PA1 (把 pwm_y1 给到了 X2 这个引脚)
    Set_Motor_PWM(MOTOR_X2, pwm_y2); // B电机: PA7
}
