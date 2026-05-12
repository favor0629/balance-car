#include "pid.h"

#define ERROR_RANGE   0.0001f

/**
  * @brief  PID初始化
  * @param  self PID结构体地址
  * @retval 无
  * @note   初始化过程加临界区，避免在任务切换时被读到半初始化状态
  */
void PID_Init(PID_t *self)
{
	if (self == NULL)
	{
		return;
	}

	taskENTER_CRITICAL();

	self->Target = 0.0f;
	self->Actual = 0.0f;
	self->Actual1 = 0.0f;
	self->Out = 0.0f;

	self->Kp = 0.0f;
	self->Ki = 0.0f;
	self->Kd = 0.0f;

	self->Error0 = 0.0f;
	self->Error1 = 0.0f;
	self->ErrorInt = 0.0f;

	self->ErrorIntMax = 0.0f;
	self->ErrorIntMin = 0.0f;

	self->OutMax = 0.0f;
	self->OutMin = 0.0f;

	self->OutOffset = 0.0f;
    /*把PID表示状态的参数清零，避免之前遗留的参数对本次启动造成影响*/
	// self->Target = 0;
	// self->Actual = 0;
	// self->Actual1 = 0;
	// self->Out = 0;
	// self->Error0 = 0;
	// self->Error1 = 0;
	// self->ErrorInt = 0;

	taskEXIT_CRITICAL();
}

/**
  * @brief  PID计算及结构体变量更新
  * @param  self PID结构体地址
  * @retval 无
  * @note   整个更新过程加临界区，保证同一个PID对象不会被并发破坏
  * @note   建议只由一个控制任务周期调用，不要多个任务同时调用同一PID对象
  */
void PID_Update(PID_t *self)
{
	if (self == NULL)
	{
		return;
	}

	taskENTER_CRITICAL();

	/* 误差更新 */
	self->Error1 = self->Error0;
	self->Error0 = self->Target - self->Actual;

	/* 积分项 */
	if (self->Ki > ERROR_RANGE)
	{
		self->ErrorInt += self->Error0;

		if (self->ErrorInt >= self->ErrorIntMax)
		{
			self->ErrorInt = self->ErrorIntMax;
		}
		if (self->ErrorInt <= self->ErrorIntMin)
		{
			self->ErrorInt = self->ErrorIntMin;
		}
	}
	else
	{
		/* Ki 为 0 或接近 0 时，不积累积分，避免积分饱和 */
		self->ErrorInt = 0.0f;
	}

	/* PID 计算 */
	self->Out = self->Kp * self->Error0
	          + self->Ki * self->ErrorInt
	          - self->Kd * (self->Actual - self->Actual1);

	/* 输出偏移 */
	if (self->Out > 0.0f)
	{
		self->Out += self->OutOffset;
	}
	else if (self->Out < 0.0f)
	{
		self->Out -= self->OutOffset;
	}

	/* 输出限幅 */
	if (self->Out >= self->OutMax)
	{
		self->Out = self->OutMax;
	}
	if (self->Out <= self->OutMin)
	{
		self->Out = self->OutMin;
	}

	/* 保存上一次实际值 */
	self->Actual1 = self->Actual;

	taskEXIT_CRITICAL();
}