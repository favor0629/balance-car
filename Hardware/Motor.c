#include "Motor.h"
#include "PWM.h"
#include "Encoder.h"
#include "stm32f10x_conf.h"
#include "FreeRTOS.h"
#include "task.h"


/******************宏定义***********************/
#define MOTOR_PORT_RCC          RCC_APB2Periph_GPIOB
#define MOTOR_PORT              GPIOB
#define MOTOR_PIN_LEFT_1        GPIO_Pin_12
#define MOTOR_PIN_LEFT_2        GPIO_Pin_13
#define MOTOR_PIN_RIGHT_1       GPIO_Pin_14
#define MOTOR_PIN_RIGHT_2       GPIO_Pin_15
#define MOTOR_PINS              (GPIO_Pin_12 | GPIO_Pin_13 | GPIO_Pin_14 | GPIO_Pin_15)



/******************内部函数定义***********************/

/**
 * @brief 左电机方向控制
 */
static void Motor_Left_Forward(void)
{
    GPIO_SetBits(MOTOR_PORT, MOTOR_PIN_LEFT_1);
    GPIO_ResetBits(MOTOR_PORT, MOTOR_PIN_LEFT_2);
}


/**
 * @brief 左电机反转
 */
static void Motor_Left_Reverse(void)
{
    GPIO_ResetBits(MOTOR_PORT, MOTOR_PIN_LEFT_1);
    GPIO_SetBits(MOTOR_PORT, MOTOR_PIN_LEFT_2);
}

static void Motor_Left_Stop(void)
{
    GPIO_ResetBits(MOTOR_PORT, MOTOR_PIN_LEFT_1);
    GPIO_ResetBits(MOTOR_PORT, MOTOR_PIN_LEFT_2);
}


/* 内部辅助函数：右电机方向控制 */
static void Motor_Right_Forward(void)
{
	GPIO_ResetBits(MOTOR_PORT, MOTOR_PIN_RIGHT_1);
	GPIO_SetBits(MOTOR_PORT, MOTOR_PIN_RIGHT_2);
}

static void Motor_Right_Reverse(void)
{
	GPIO_SetBits(MOTOR_PORT, MOTOR_PIN_RIGHT_1);
	GPIO_ResetBits(MOTOR_PORT, MOTOR_PIN_RIGHT_2);
}

static void Motor_Right_Stop(void)
{
	GPIO_ResetBits(MOTOR_PORT, MOTOR_PIN_RIGHT_1);
	GPIO_ResetBits(MOTOR_PORT, MOTOR_PIN_RIGHT_2);
} 



/******************外部函数定义***********************/

// 初始化
void Motor_Init(void)
{
    // 开启时钟
    RCC_APB2PeriphClockCmd(MOTOR_PORT_RCC, ENABLE);

    // 电机方向引脚初始化为推挽输出
    GPIO_InitTypeDef gpio_init_structure;
    gpio_init_structure.GPIO_Mode = GPIO_Mode_Out_PP; // 推挽输出
    gpio_init_structure.GPIO_Pin = MOTOR_PINS;
    gpio_init_structure.GPIO_Speed = GPIO_Speed_50MHz;
    GPIO_Init(MOTOR_PORT, &gpio_init_structure);

    /**
     * 上电先进入安全状态
     * pwm占空比为0，电机不转
     * 电机方向引脚输出低电平，电机不转
     */
    GPIO_ResetBits(MOTOR_PORT, MOTOR_PINS); // 电机方向引脚输出低电平

    // 初始化PWM
    PWM_Init();

    // PWM输出为0
    PWM_SetCompare1(0); // 左电机占空比0
    PWM_SetCompare2(0); // 右电机占空比0
}

/**
  * @brief  直流电机设置 PWM
  * @param  n 指定左电机还是右电机，范围：1（左电机），2（右电机）
  * @param  PWM 要设置的 PWM 值，范围：-100~100（负数为反转）
  * @retval 无
  * @note   这个函数适合在 FreeRTOS 任务中调用
  * @note   不要在中断里直接调用
  * @note   内部采用“先停 PWM，再切方向，再恢复 PWM”的顺序，避免方向翻转时误导通
  */
void Motor_SetPWM(uint8_t n, int8_t PWM)
{
    int16_t pwm = PWM;

    // 范围裁剪，避免越界
    if(pwm > 100) pwm = 100;
    if(pwm < -100) pwm = -100;

    // 进入临界区
    taskENTER_CRITICAL();

    if(n == ENCODER_LEFT)
    {
        // 先停止PWM输出
        PWM_SetCompare1(0);

        if(pwm > 0) // 正转
        {
            Motor_Left_Forward();
            PWM_SetCompare1((uint16_t)pwm);
        }
        else if(pwm < 0) // 反转
        {
            Motor_Left_Reverse();
            PWM_SetCompare1((uint16_t)(-pwm));
        }
        else // 停止
        {
            Motor_Left_Stop();
        }
    }
    else if(n == ENCODER_RIGHT)
    {
        // 先停止PWM输出
        PWM_SetCompare2(0);

        if(pwm > 0)
        {
            Motor_Right_Forward();
            PWM_SetCompare2((uint16_t)pwm);
        }
        else if(pwm < 0)
        {
            Motor_Right_Reverse();
            PWM_SetCompare2((uint16_t)(-pwm));
        }
        else
        {
            Motor_Right_Stop();
        }
    }

    // 退出临界区
    taskEXIT_CRITICAL();
}
