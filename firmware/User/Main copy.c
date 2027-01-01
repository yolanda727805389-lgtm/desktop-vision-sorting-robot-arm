#include "debug.h"

/**
 * @brief  初始化 TIM4_CH4 (PB9) 输出 50Hz PWM 信号
 */
void Servo_PWM_Init(void)
{
    GPIO_InitTypeDef GPIO_InitStructure = {0};
    TIM_TimeBaseInitTypeDef TIM_TimeBaseStructure = {0};
    TIM_OCInitTypeDef TIM_OCInitStructure = {0};

    /* 1. 开启 GPIOB 和 TIM4 时钟 */
    RCC_APB2PeriphClockCmd(RCC_APB2Periph_GPIOB, ENABLE);
    RCC_APB1PeriphClockCmd(RCC_APB1Periph_TIM4, ENABLE);
    
    /* 2. 配置 PB9 为复用推挽输出 */
    GPIO_InitStructure.GPIO_Pin = GPIO_Pin_9;
    GPIO_InitStructure.GPIO_Mode = GPIO_Mode_AF_PP;
    GPIO_InitStructure.GPIO_Speed = GPIO_Speed_50MHz;
    GPIO_Init(GPIOB, &GPIO_InitStructure);

    /* 3. 配置 TIM4 时基单元：72MHz / 72 = 1MHz，周期 20000us = 20ms (50Hz) */
    TIM_TimeBaseStructure.TIM_Period = 20000 - 1;
    TIM_TimeBaseStructure.TIM_Prescaler = 72 - 1;
    TIM_TimeBaseStructure.TIM_ClockDivision = TIM_CKD_DIV1;
    TIM_TimeBaseStructure.TIM_CounterMode = TIM_CounterMode_Up;
    TIM_TimeBaseInit(TIM4, &TIM_TimeBaseStructure);

    /* 4. 配置 TIM4 通道 4 为 PWM1 模式 */
    TIM_OCInitStructure.TIM_OCMode = TIM_OCMode_PWM1;
    TIM_OCInitStructure.TIM_OutputState = TIM_OutputState_Enable;
    TIM_OCInitStructure.TIM_Pulse = 500;
    TIM_OCInitStructure.TIM_OCPolarity = TIM_OCPolarity_High;
    TIM_OC4Init(TIM4, &TIM_OCInitStructure);

    /* 5. 使能预装载寄存器并启动定时器 */
    TIM_OC4PreloadConfig(TIM4, TIM_OCPreload_Enable);
    TIM_ARRPreloadConfig(TIM4, ENABLE);
    TIM_Cmd(TIM4, ENABLE);
}
/**
 * @brief  设置舵机旋转角度 (0 ~ 180度)
 */
void Servo_SetAngle(float angle)
{
    uint16_t pulse;
    if (angle < 0.0f)   angle = 0.0f;
    if (angle > 180.0f) angle = 180.0f;
    pulse = (uint16_t)(500.0f + (angle / 180.0f) * 2000.0f);
    TIM_SetCompare4(TIM4, pulse); // 更新 TIM4 通道 4
}
int main(void)
{
    NVIC_PriorityGroupConfig(NVIC_PriorityGroup_2);
    SystemCoreClockUpdate();
    Delay_Init();

    Servo_PWM_Init();

    while (1)
    {
        Servo_SetAngle(0);
        Delay_Ms(1000);

        Servo_SetAngle(90);
        Delay_Ms(1000);

        Servo_SetAngle(180);
        Delay_Ms(1000);
    }
}
