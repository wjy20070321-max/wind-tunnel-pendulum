#include "buzzer.h"

/**
  * @brief  蜂鸣器引脚初始化 (PB8)
  */
void Buzzer_Init(void)
{
    GPIO_InitTypeDef GPIO_InitStructure;

    // 1. 使能 GPIOB 时钟
    RCC_APB2PeriphClockCmd(RCC_APB2Periph_GPIOB, ENABLE);

    // 2. 配置 PB13 为推挽输出
    GPIO_InitStructure.GPIO_Pin = GPIO_Pin_8;
    GPIO_InitStructure.GPIO_Mode = GPIO_Mode_Out_PP;  // 通用推挽输出
    GPIO_InitStructure.GPIO_Speed = GPIO_Speed_50MHz;
    GPIO_Init(GPIOB, &GPIO_InitStructure);

    // 3. 初始化默认关闭蜂鸣器
    Buzzer_Off();
}

/**
  * @brief  打开蜂鸣器
  * @note   注意：市面上的传感器模块有高电平触发和低电平触发两种。
  * 这里默认高电平触发。如果你的模块是低电平触发(给0才响)，
  * 请将下面的 SetBits 改为 ResetBits。
  */
void Buzzer_On(void)
{
    GPIO_ResetBits(GPIOB, GPIO_Pin_8);
}

/**
  * @brief  关闭蜂鸣器
  */
void Buzzer_Off(void)
{
    GPIO_SetBits(GPIOB, GPIO_Pin_8);
}

/**
  * @brief  短促鸣叫一声 (阻塞式延时，仅供测试或模式切换瞬间使用)
  */
void Buzzer_Beep_Test(void)
{
    uint32_t i;
    
    Buzzer_On();
    // 粗略的软件延时，大约几十毫秒
    for(i = 0; i < 500000; i++); 
    Buzzer_Off();
}
