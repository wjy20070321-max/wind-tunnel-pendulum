#include "system.h"

// 延时计数器，在SysTick中断中递减
volatile uint32_t TimingDelay = 0;

//


/**
  * @brief  毫秒级延时函数
  * @param  ms: 延时时间，单位ms
  * @retval None
  */
void delay_ms(uint32_t ms)
{
    TimingDelay = ms;
    // 等待 TimingDelay 减到 0
    while (TimingDelay != 0);
}

/**
  * @brief  系统初始化：配置时钟、NVIC和SysTick
  * @param  None
  * @retval None
  */
void System_Init(void)
{
    // 1. 设置系统时钟为 72MHz (外部高速晶振 HSE)
    // 这是标准库项目的基础配置，通常在 system_stm32f10x.c 中完成。
    // 在这里，我们只确保SysTick配置能正常工作。
    
    // 2. 配置 SysTick 为 1ms (1000Hz)
    // 注意：SysTick_Config 应该在主函数中配置，以确保全局变量和中断逻辑正确。
    // 这里只进行基础配置。

    // 使能所有需要的 GPIO 时钟
    RCC_APB2PeriphClockCmd(RCC_APB2Periph_GPIOA | RCC_APB2Periph_GPIOB | RCC_APB2Periph_GPIOC, ENABLE);
    
    // 使能 TIM4 时钟 (用于电机PWM)
    RCC_APB1PeriphClockCmd(RCC_APB1Periph_TIM4, ENABLE);
}
