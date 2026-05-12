#ifndef __PID_H
#define __PID_H

#include "stm32f10x.h"
#include "FreeRTOS.h"
#include "task.h"

typedef struct
{
	float Target;       /* 目标值 */
	float Actual;       /* 实际值 */
	float Actual1;      /* 上次实际值 */
	float Out;          /* 输出值 */

	float Kp;           /* 比例项 */
	float Ki;           /* 积分项 */
	float Kd;           /* 微分项 */

	float Error0;       /* 本次误差 */
	float Error1;       /* 上次误差 */
	float ErrorInt;     /* 误差积分 */

	float ErrorIntMax;   /* 积分上限 */
	float ErrorIntMin;   /* 积分下限 */

	float OutMax;        /* 输出上限 */
	float OutMin;        /* 输出下限 */

	float OutOffset;     /* 输出偏移 */
} PID_t;

void PID_Init(PID_t *p);
void PID_Update(PID_t *p);

#endif