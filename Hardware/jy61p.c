#include "jy61p.h"

// 实例化数据结构体
JY61P_Data_t jy61p;

// DMA 接收缓冲区 (JY61P 每帧 11 字节，一次可能发 3 帧：加速度、角速度、角度)
// 缓冲区稍微设大一点，防止溢出
#define RX_BUFFER_SIZE  100  
uint8_t jy61p_rx_buffer[RX_BUFFER_SIZE];

/**
  * @brief  JY61P 串口1(PA9, PA10)及DMA初始化
  * @param  None
  * @retval None
  */
void JY61P_Init(void)
{
    GPIO_InitTypeDef GPIO_InitStructure;
    USART_InitTypeDef USART_InitStructure;
    NVIC_InitTypeDef NVIC_InitStructure;
    DMA_InitTypeDef DMA_InitStructure;

    // 1. 使能时钟
    RCC_APB2PeriphClockCmd(RCC_APB2Periph_USART1 | RCC_APB2Periph_GPIOA, ENABLE);
    RCC_AHBPeriphClockCmd(RCC_AHBPeriph_DMA1, ENABLE);

    // 2. 配置 GPIO (PA9 TX, PA10 RX)
    GPIO_InitStructure.GPIO_Pin = GPIO_Pin_9;
    GPIO_InitStructure.GPIO_Speed = GPIO_Speed_50MHz;
    GPIO_InitStructure.GPIO_Mode = GPIO_Mode_AF_PP; // 推挽复用输出
    GPIO_Init(GPIOA, &GPIO_InitStructure);

    GPIO_InitStructure.GPIO_Pin = GPIO_Pin_10;
    GPIO_InitStructure.GPIO_Mode = GPIO_Mode_IN_FLOATING; // 浮空输入
    GPIO_Init(GPIOA, &GPIO_InitStructure);

    // 3. 配置 USART1 (JY61P 默认波特率通常为 115200 或 9600，请根据你的模块实际情况修改)
    USART_InitStructure.USART_BaudRate = 115200; 
    USART_InitStructure.USART_WordLength = USART_WordLength_8b;
    USART_InitStructure.USART_StopBits = USART_StopBits_1;
    USART_InitStructure.USART_Parity = USART_Parity_No;
    USART_InitStructure.USART_HardwareFlowControl = USART_HardwareFlowControl_None;
    USART_InitStructure.USART_Mode = USART_Mode_Rx | USART_Mode_Tx;
    USART_Init(USART1, &USART_InitStructure);

    // 4. 配置 DMA1_Channel5 (USART1_RX 对应的 DMA 通道)
    DMA_DeInit(DMA1_Channel5);
    DMA_InitStructure.DMA_PeripheralBaseAddr = (uint32_t)&USART1->DR;
    DMA_InitStructure.DMA_MemoryBaseAddr = (uint32_t)jy61p_rx_buffer;
    DMA_InitStructure.DMA_DIR = DMA_DIR_PeripheralSRC;
    DMA_InitStructure.DMA_BufferSize = RX_BUFFER_SIZE;
    DMA_InitStructure.DMA_PeripheralInc = DMA_PeripheralInc_Disable;
    DMA_InitStructure.DMA_MemoryInc = DMA_MemoryInc_Enable;
    DMA_InitStructure.DMA_PeripheralDataSize = DMA_PeripheralDataSize_Byte;
    DMA_InitStructure.DMA_MemoryDataSize = DMA_MemoryDataSize_Byte;
    DMA_InitStructure.DMA_Mode = DMA_Mode_Normal; // 正常模式，由空闲中断重启
    DMA_InitStructure.DMA_Priority = DMA_Priority_High;
    DMA_InitStructure.DMA_M2M = DMA_M2M_Disable;
    DMA_Init(DMA1_Channel5, &DMA_InitStructure);

    // 5. 配置串口空闲中断 (IDLE Interrupt)
    NVIC_InitStructure.NVIC_IRQChannel = USART1_IRQn;
    NVIC_InitStructure.NVIC_IRQChannelPreemptionPriority = 1;
    NVIC_InitStructure.NVIC_IRQChannelSubPriority = 1;
    NVIC_InitStructure.NVIC_IRQChannelCmd = ENABLE;
    NVIC_Init(&NVIC_InitStructure);

    // 6. 使能外设
    USART_ITConfig(USART1, USART_IT_IDLE, ENABLE); // 开启串口空闲中断
    USART_DMACmd(USART1, USART_DMAReq_Rx, ENABLE); // 开启串口 DMA 接收
    DMA_Cmd(DMA1_Channel5, ENABLE);                // 使能 DMA 通道
    USART_Cmd(USART1, ENABLE);                     // 使能串口
}

/**
  * @brief  JY61P 协议解析函数 (WitMotion 协议)
  * @param  data: 数据缓冲区指针
  * @param  len: 接收到的数据长度
  */
void JY61P_Parse_Data(uint8_t *data, uint16_t len)
{
    // 遍历接收到的数据寻找包头 0x55
    // 一帧数据固定 11 字节：0x55 类型 DataL DataH ... Sum
    for (int i = 0; i < len - 10; i++)
    {
        if (data[i] == 0x55) 
        {
            uint8_t sum = 0;
            // 计算校验和
            for (int j = 0; j < 10; j++) {
                sum += data[i + j];
            }
            
            // 校验和匹配
            if (sum == data[i + 10]) 
            {
                // 判断数据帧类型
                switch (data[i + 1])
                {
                    case 0x52: // 角速度输出
                        jy61p.wx = ((short)(data[i+3]<<8 | data[i+2])) / 32768.0f * 2000.0f;
                        jy61p.wy = ((short)(data[i+5]<<8 | data[i+4])) / 32768.0f * 2000.0f;
                        jy61p.wz = ((short)(data[i+7]<<8 | data[i+6])) / 32768.0f * 2000.0f;
                        break;
                        
                    case 0x53: // 角度输出 (=== 就是在这里修改，减去皮重 ===)
                    {
                        // 先算出传感器发来的原始角度
                        float raw_roll  = ((short)(data[i+3]<<8 | data[i+2])) / 32768.0f * 180.0f;
                        float raw_pitch = ((short)(data[i+5]<<8 | data[i+4])) / 32768.0f * 180.0f;
                        
                        // 扣除皮重，存入全局变量供 PID 使用！
                        jy61p.roll  = raw_roll - jy61p.roll_offset;
                        jy61p.pitch = raw_pitch - jy61p.pitch_offset;
                        
                        // Yaw角不需要去皮
                        jy61p.yaw   = ((short)(data[i+7]<<8 | data[i+6])) / 32768.0f * 180.0f;
                        break;
                    }
                }
                i += 10; // 跳过已解析的帧，加快遍历速度
            }
        }
    }
}

/**
  * @brief  USART1 中断服务函数
  * @note   如果你的工程里已经有 stm32f10x_it.c，请将此函数移至那里，
  * 或者确保本文件中没有重定义冲突。
  */
void USART1_IRQHandler(void)
{
    uint16_t clear_flag = 0;
    uint16_t rx_len = 0;

    // 判断是否为空闲中断 (接收完一波连续数据后总线空闲)
    if (USART_GetITStatus(USART1, USART_IT_IDLE) != RESET)
    {
        // 软件序列清除 IDLE 标志位 (先读 SR，再读 DR)
        clear_flag = USART1->SR;
        clear_flag = USART1->DR; 
		
		// 消除编译器变量未使用的警告
        (void)clear_flag; 
        
        // 停止 DMA 接收
        DMA_Cmd(DMA1_Channel5, DISABLE); 
        
        // 计算接收到的字节数
        rx_len = RX_BUFFER_SIZE - DMA_GetCurrDataCounter(DMA1_Channel5);
        
        // 调用解析函数，解析缓冲区里的数据
        if (rx_len > 0) {
            JY61P_Parse_Data(jy61p_rx_buffer, rx_len);
        }
        
        // 重置 DMA，准备下一次接收
        DMA_SetCurrDataCounter(DMA1_Channel5, RX_BUFFER_SIZE);
        DMA_Cmd(DMA1_Channel5, ENABLE); 
    }
}

/**
  * @brief  将当前静止时的角度设为系统的绝对 0 度（去皮）
  */
void JY61P_Set_Zero(void)
{
    // 把当前有误差的真实角度，累加到偏置值里
    jy61p.roll_offset += jy61p.roll;
    jy61p.pitch_offset += jy61p.pitch;
}
