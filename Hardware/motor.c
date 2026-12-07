#include "motor.h"

/**
  * @brief  电机 PWM 输出初始化 (MOS管驱动版)
  * 引脚：PA0(TIM2_CH1), PA1(TIM2_CH2), PA6(TIM3_CH1), PA7(TIM3_CH2)
  * 频率：20kHz (超声波频段，消除电机滋滋尖叫声)
  */
void Motor_Init(void)
{
    GPIO_InitTypeDef GPIO_InitStructure;
    TIM_TimeBaseInitTypeDef TIM_TimeBaseStructure;
    TIM_OCInitTypeDef TIM_OCInitStructure;

    // 1. 使能时钟
    RCC_APB2PeriphClockCmd(RCC_APB2Periph_GPIOA | RCC_APB2Periph_AFIO, ENABLE);
    RCC_APB1PeriphClockCmd(RCC_APB1Periph_TIM2 | RCC_APB1Periph_TIM3, ENABLE);

    // 2. 配置 GPIO 引脚
    GPIO_InitStructure.GPIO_Pin = GPIO_Pin_0 | GPIO_Pin_1 | GPIO_Pin_6 | GPIO_Pin_7;
    GPIO_InitStructure.GPIO_Mode = GPIO_Mode_AF_PP;  // 复用推挽输出
    GPIO_InitStructure.GPIO_Speed = GPIO_Speed_50MHz;
    GPIO_Init(GPIOA, &GPIO_InitStructure);

    // 3. 配置 TIM2 和 TIM3 定时器基础参数 (决定 PWM 频率)
    // ?? 核心修改：频率 = 72,000,000 / (0 + 1) / (3599 + 1) = 20,000 Hz = 20 kHz
    TIM_TimeBaseStructure.TIM_Period = 3599;        // 自动重装载值 (ARR) 从 7199 改为 3599
    TIM_TimeBaseStructure.TIM_Prescaler = 0;        // 预分频器 (PSC) 保持 0
    TIM_TimeBaseStructure.TIM_ClockDivision = 0;    
    TIM_TimeBaseStructure.TIM_CounterMode = TIM_CounterMode_Up; 
    
    // 初始化 TIM2 和 TIM3
    TIM_TimeBaseInit(TIM2, &TIM_TimeBaseStructure);
    TIM_TimeBaseInit(TIM3, &TIM_TimeBaseStructure);

    // 4. 配置 PWM 输出通道参数
    TIM_OCInitStructure.TIM_OCMode = TIM_OCMode_PWM1;           
    TIM_OCInitStructure.TIM_OutputState = TIM_OutputState_Enable; 
    TIM_OCInitStructure.TIM_OCPolarity = TIM_OCPolarity_High;   
    TIM_OCInitStructure.TIM_Pulse = 0; // 初始占空比设为 0，防止上电乱转
    
    // ========== 初始化 TIM2 的通道 (PA0, PA1) ==========
    TIM_OC1Init(TIM2, &TIM_OCInitStructure); // PA0 -> TIM2_CH1
    TIM_OC1PreloadConfig(TIM2, TIM_OCPreload_Enable);

    TIM_OC2Init(TIM2, &TIM_OCInitStructure); // PA1 -> TIM2_CH2
    TIM_OC2PreloadConfig(TIM2, TIM_OCPreload_Enable);

    // ========== 初始化 TIM3 的通道 (PA6, PA7) ==========
    TIM_OC1Init(TIM3, &TIM_OCInitStructure); // PA6 -> TIM3_CH1
    TIM_OC1PreloadConfig(TIM3, TIM_OCPreload_Enable);

    TIM_OC2Init(TIM3, &TIM_OCInitStructure); // PA7 -> TIM3_CH2
    TIM_OC2PreloadConfig(TIM3, TIM_OCPreload_Enable);

    // 5. 使能定时器
    TIM_Cmd(TIM2, ENABLE);
    TIM_Cmd(TIM3, ENABLE);
}

/**
  * @brief  设置指定电机的 PWM 输出值
  * @param  motor_id: 电机ID 
  * @param  pwm_value: PWM占空比计数值 (0 ~ PWM_MAX)
  */
void Set_Motor_PWM(uint8_t motor_id, uint16_t pwm_value)
{
    // 安全限幅：防止传入的 PWM 值超过最大范围导致溢出错误
    if (pwm_value > PWM_MAX) {
        pwm_value = PWM_MAX;
    }

    // 根据电机 ID 修改对应通道的 CCR (比较寄存器) 的值
    switch (motor_id)
    {
        case MOTOR_X1:
            TIM_SetCompare1(TIM2, pwm_value); // PA0
            break;
        case MOTOR_X2:
            TIM_SetCompare2(TIM2, pwm_value); // PA1
            break;
        case MOTOR_Y1:
            TIM_SetCompare1(TIM3, pwm_value); // PA6
            break;
        case MOTOR_Y2:
            TIM_SetCompare2(TIM3, pwm_value); // PA7
            break;
        default:
            break;
    }
}

/**
  * @brief  紧急停止所有电机
  */
void Motor_Stop_All(void)
{
    TIM_SetCompare1(TIM2, 0); // PA0
    TIM_SetCompare2(TIM2, 0); // PA1
    
    TIM_SetCompare1(TIM3, 0); // PA6
    TIM_SetCompare2(TIM3, 0); // PA7
}
