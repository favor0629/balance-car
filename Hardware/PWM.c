#include "PWM.h"
#include "stm32f10x_conf.h"
#include "FreeRTOS.h"
#include "task.h"


/******************宏定义***********************/
/* PWM 采用 TIM2 */
#define PWM_TIM                 TIM2
#define PWM_TIM_RCC             RCC_APB1Periph_TIM2
#define PWM_PORT_RCC            RCC_APB2Periph_GPIOA
#define PWM_PINS                (GPIO_Pin_0 | GPIO_Pin_1)
#define PWM_PORT                GPIOA

/* PWM 周期设置：0~100 档 */
#define PWM_PERIOD              100U
#define PWM_MAX_COMPARE         PWM_PERIOD

/******************外部函数定义***********************/
void PWM_Init(void)
{
    // 开启时钟
    RCC_APB2PeriphClockCmd(PWM_PORT_RCC, ENABLE);
    RCC_APB1PeriphClockCmd(PWM_TIM_RCC, ENABLE);

    // 配置GPIO，PA0和PA1为复用推挽输出
    GPIO_InitTypeDef gpio_init_structure;
    gpio_init_structure.GPIO_Mode = GPIO_Mode_AF_PP; // 复用推挽输出
    gpio_init_structure.GPIO_Pin = PWM_PINS;
    gpio_init_structure.GPIO_Speed = GPIO_Speed_50MHz;
    GPIO_Init(PWM_PORT, &gpio_init_structure);

    // 配置TIM2未内部时钟
    TIM_InternalClockConfig(PWM_TIM);

    // 配置时基单元
    TIM_TimeBaseInitTypeDef tim_time_base_init_structure;
    TIM_TimeBaseStructInit(&tim_time_base_init_structure);
    tim_time_base_init_structure.TIM_ClockDivision = TIM_CKD_DIV1;
    tim_time_base_init_structure.TIM_CounterMode = TIM_CounterMode_Up;
    tim_time_base_init_structure.TIM_Period = PWM_PERIOD - 1; // 自动重装载值，计数到这个值时会产生更新事件
    tim_time_base_init_structure.TIM_Prescaler = 36 - 1;
    tim_time_base_init_structure.TIM_RepetitionCounter = 0;
    TIM_TimeBaseInit(PWM_TIM, &tim_time_base_init_structure);

    // 输出比较设置
    TIM_OCInitTypeDef tim_oc_init_structure;
    TIM_OCStructInit(&tim_oc_init_structure);
    tim_oc_init_structure.TIM_OCMode = TIM_OCMode_PWM1; // PWM模式1
    tim_oc_init_structure.TIM_OutputState = TIM_OutputState_Enable; // 使能输出
    tim_oc_init_structure.TIM_Pulse = 0; // 初始占空比为0
    tim_oc_init_structure.TIM_OCPolarity = TIM_OCPolarity_High; // 输出极性，高电平有效

    TIM_OC1Init(PWM_TIM, &tim_oc_init_structure); // 配置通道1
    TIM_OC2Init(PWM_TIM, &tim_oc_init_structure); // 配置通道2


    // 开启CCR寄存器预装载功能，使能自动重装载寄存器ARR的预装载
    TIM_OC1PreloadConfig(PWM_TIM, TIM_OCPreload_Enable);
    TIM_OC2PreloadConfig(PWM_TIM, TIM_OCPreload_Enable);
    TIM_ARRPreloadConfig(PWM_TIM, ENABLE); // 使能自动重装载寄存器ARR的预装载

    // 初始占空比为0
    TIM_SetCompare1(PWM_TIM, 0);
    TIM_SetCompare2(PWM_TIM, 0);


    // 启动定时器
    TIM_Cmd(PWM_TIM, ENABLE);

}


/**
  * @brief  PWM设置CCR1，对应PA0引脚
  * @param  compare 要写入的CCR1的值，范围建议 0~100
  * @retval 无
  * @note   这里做了范围裁剪，避免越界写入
  * @note   建议只在任务上下文调用，不要在ISR里直接调
  */
void PWM_SetCompare1(uint16_t compare)
{
	if (compare > PWM_MAX_COMPARE)
	{
		compare = PWM_MAX_COMPARE;
	}

	taskENTER_CRITICAL();
	TIM_SetCompare1(PWM_TIM, compare);
	taskEXIT_CRITICAL();
}



/**
  * @brief  PWM设置CCR2，对应PA1引脚
  * @param  compare 要写入的CCR2的值，范围建议 0~100
  * @retval 无
  * @note   这里做了范围裁剪，避免越界写入
  * @note   建议只在任务上下文调用，不要在ISR里直接调
  */
void PWM_SetCompare2(uint16_t compare)
{
	if (compare > PWM_MAX_COMPARE)
	{
		compare = PWM_MAX_COMPARE;
	}

	taskENTER_CRITICAL();
	TIM_SetCompare2(PWM_TIM, compare);
	taskEXIT_CRITICAL();
}