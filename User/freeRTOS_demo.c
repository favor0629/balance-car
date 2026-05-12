#include "freeRTOS_demo.h"
/* FreeRTOS鐩稿叧鏂囦欢 */
#include "FreeRTOS.h"
#include "task.h"






/**************************************************************************/
/* freeRTOS任务配置 */

/***
* 任务创建任务配置
* 包括: 任务优先级 堆栈大小 任务句柄 创建任务函数
*/
#define START_PRIO      1                     /* 任务优先级 */
#define START_STK_SIZE  64                     /* 任务堆栈大小，字为单位，1字等于4字节 */
static TaskHandle_t StartTask_Handler=NULL;   /* 创建任务的句柄 */
static void StartTaskCreate(void* parameter); /* 创建任务的函数名 */

/***
* TASK1任务配置
* 包括: 任务优先级 堆栈大小 任务句柄 创建任务函数
*/
#define TASK1_PRIO      1              /* 任务优先级 */
#define TASK1_STK_SIZE  64             /* 任务堆栈大小，字为单位，1字等于4字节 */
static TaskHandle_t Task1_Handle=NULL; /* 任务1的句柄 */
static void Task1(void* parameter);    /* 任务1的函数名 */

/***
* TASK2任务配置
* 包括: 任务优先级 堆栈大小 任务句柄 创建任务函数
*/
#define TASK2_PRIO      2              /* 任务优先级 */
#define TASK2_STK_SIZE  64             /* 任务堆栈大小，字为单位，1字等于4字节 */
static TaskHandle_t Task2_Handle=NULL; /* 任务2的句柄 */
static void Task2(void* parameter);    /* 任务2的函数名 */

/***
* TASK3任务配置
* 包括: 任务优先级 堆栈大小 任务句柄 创建任务函数
*/
#define TASK3_PRIO      3              /* 任务优先级 */
#define TASK3_STK_SIZE  64             /* 任务堆栈大小，字为单位，1字等于4字节 */
static TaskHandle_t Task3_Handle=NULL; /* 任务3的句柄 */
static void Task3(void* parameter);    /* 任务3的函数名 */

/**************************************************************************/





/**********************************************************
* @funcName ：freeRTOS_demo
* @brief    ：freeRTOS实验函数
* @param    ：void
* @retval   ：void
* @details  ：
* @fn       ：
************************************************************/
void freeRTOS_demo(void)
{
    BaseType_t xReturn = pdPASS; /* 定义一个创建信息返回值 pdPASS：成功 */

   /* 动态创建创建任务的任务 */
    xReturn = xTaskCreate(
                         (TaskFunction_t )StartTaskCreate,    /* 任务函数 */
                         (const char*    )"StartTaskCreate",   /* 任务名称 */
                         (uint32_t       )START_STK_SIZE,      /* 任务堆栈大小 */
                         (void*          )NULL,                /* 传递给任务函数的参数 */
                         (UBaseType_t    )START_PRIO,          /* 任务优先级 */
                         (TaskHandle_t*  )&StartTask_Handler); /* 任务句柄 */

//    if(xReturn == pdPASS) printf("StartTaskCreate浠诲姟鍒涘缓鎴愬姛!\r\n");
//    else                  printf("StartTaskCreate浠诲姟鍒涘缓澶辫触!\r\n");
		
	if(xReturn == pdPASS)
	{
		usart_printf("start task create success!");
	}
	else 
	{
		usart_printf("start task create failed!");
	}
    vTaskStartScheduler(); /* 启动任务调度器 */
}



/**********************************************************
* @funcName ：StartTaskCreate
* @brief    ：用于创建任务的任务
* @param    ：void* parameter(传入参数,未用到)
* @retval   ：void
* @details  ：
* @fn       ：
*            这个任务创建函数是专门用来创建任务函数的，我
*        们会把它当任务创建，当它把其他任务创建完成后，我
*        们会我们会把该任务销毁。
************************************************************/
static void StartTaskCreate(void* parameter)
{
    BaseType_t xReturn = pdPASS;  /* 定义一个创建信息返回值 pdPASS：成功 */
	
		GPIO_SetBits(GPIOA, GPIO_Pin_0);
		vTaskDelay(pdMS_TO_TICKS(500));
		GPIO_ResetBits(GPIOA, GPIO_Pin_0);
		vTaskDelay(pdMS_TO_TICKS(500));

    taskENTER_CRITICAL();        /* 进入临界区，创建任务过程我们必须保证在临界区 */

       /* 动态创建Task1任务 */
    xReturn = xTaskCreate(
                         (TaskFunction_t )Task1,             /* 任务函数 */
                         (const char*    )"Task1",           /* 任务名称 */
                         (uint32_t       )TASK1_STK_SIZE,    /* 任务堆栈大小 */
                         (void*          )NULL,              /* 传递给任务函数的参数 */
                         (UBaseType_t    )TASK1_PRIO,        /* 任务优先级 */
                         (TaskHandle_t*  )&Task1_Handle);    /* 任务句柄 */

    if(xReturn == pdPASS)
    {
        //Key_SetTask1Handle(Task1_Handle);
    }

//    if(xReturn == pdPASS) printf("Task1浠诲姟鍒涘缓鎴愬姛!\r\n");
//    else                  printf("Task1浠诲姟鍒涘缓澶辫触!\r\n");

//     /* 动态创建Task2任务 */
//     xReturn = xTaskCreate(
//                          (TaskFunction_t )Task2,             /* 任务函数 */
//                          (const char*    )"Task2",           /* 任务名称 */
//                          (uint32_t       )TASK2_STK_SIZE,    /* 任务堆栈大小 */
//                          (void*          )NULL,              /* 传递给任务函数的参数 */
//                          (UBaseType_t    )TASK2_PRIO,        /* 任务优先级 */
//                          (TaskHandle_t*  )&Task2_Handle);    /* 任务句柄 */

// //    if(xReturn == pdPASS) printf("Task2浠诲姟鍒涘缓鎴愬姛!\r\n");
// //    else                  printf("Task2浠诲姟鍒涘缓澶辫触!\r\n");

//     /* 动态创建Task3任务 */
//     xReturn = xTaskCreate(
//                          (TaskFunction_t )Task3,             /* 任务函数 */
//                          (const char*    )"Task3",           /* 任务名称 */
//                          (uint32_t       )TASK3_STK_SIZE,    /* 任务堆栈大小 */
//                          (void*          )NULL,              /* 传递给任务函数的参数 */
//                          (UBaseType_t    )TASK3_PRIO,        /* 任务优先级 */
//                          (TaskHandle_t*  )&Task3_Handle);    /* 任务句柄 */

//    if(xReturn == pdPASS) printf("Task3浠诲姟鍒涘缓鎴愬姛!\r\n");
//    else                  printf("Task3浠诲姟鍒涘缓澶辫触!\r\n");

    vTaskDelete(StartTask_Handler); /* 删除开始任务 */
    taskEXIT_CRITICAL();            /* 退出临界区 */
   
}



/**********************************************************
* @funcName ：Task1
* @brief    ：任务1
* @param    ：void* parameter(传入参数,未用到)
* @retval   ：void
* @details  ：
* @fn       ：FreeRTOS中断管理控制定时器2中断
************************************************************/
// static void Task1(void* parameter)
// {
//     uint16_t count = 0;
//     while(1)
//     {

// 		GPIO_SetBits(GPIOA, GPIO_Pin_1);
// 		vTaskDelay(pdMS_TO_TICKS(500));
// 		GPIO_ResetBits(GPIOA, GPIO_Pin_1);
// 		vTaskDelay(pdMS_TO_TICKS(500));
//         usart_printf("task1 time, count: %d\r\n", count);
//         count++;
//     }
// }

static void Task1(void *paremeter)
{
    uint8_t task1_count = 0;
    while(1)
    {
        task1_count ++;
        if(task1_count == 5)
        {
            task1_count = 0;
            usart_printf("disable interrupt\r\n");
            taskENTER_CRITICAL();
            Delay_ms(5000);
            usart_printf("enable interrupt\r\n");
            taskEXIT_CRITICAL();
        }
    }
}


// /**********************************************************
// * @funcName ：Task2
// * @brief    ：任务2
// * @param    ：void* parameter(传入参数,未用到)
// * @retval   ：void
// * @details  ：
// * @fn       ：FreeRTOS中断管理控制定时器7中断
// ************************************************************/
// static void Task2(void* parameter)
// {
//     uint16_t count = 0;
//     while(1)
//     {
//         //printf("鍔ㄦ€佸垱寤轰换鍔�2\r\n");
//         //vTaskDelay(800);   /* 寤舵椂800涓猼ick */
// 		GPIO_SetBits(GPIOA, GPIO_Pin_2);
// 		vTaskDelay(pdMS_TO_TICKS(400));
// 		GPIO_ResetBits(GPIOA, GPIO_Pin_2);
// 		vTaskDelay(pdMS_TO_TICKS(400));
//         usart_printf("task2 time, count: %d\r\n", count);
//         count++;
//     }
// }



// /**********************************************************
// * @funcName ：Task3
// * @brief    ：任务3
// * @param    ：void* parameter(传入参数,未用到)
// * @retval   ：void
// * @details  ：
// * @fn       ：FreeRTOS中断管理控制定时器7中断
// ************************************************************/
// static void Task3(void* parameter)
// {
// //    while(1)
// //    {
// ////        //printf("鍔ㄦ€佸垱寤轰换鍔�3\r\n");
// ////        //vTaskDelay(800);   /* 寤舵椂800涓猼ick */
// ////		GPIO_SetBits(GPIOA, GPIO_Pin_3);
// ////		vTaskDelay(pdMS_TO_TICKS(1000));
// ////		GPIO_ResetBits(GPIOA, GPIO_Pin_3);
// ////		vTaskDelay(pdMS_TO_TICKS(1000));
// ////        usart_printf("task3 time\r\n");
// //    }
	
// 	while(1)
// 	{
// 		uint8_t key_number = Key_GetNum();
//         switch(key_number)
//         {
//             case 1:
//                 usart_printf("task1 suspended\r\n");
//                 vTaskSuspend(Task1_Handle);
//                 break;
//             case 2:
//                 usart_printf("task1 resumed\r\n");
//                 vTaskResume(Task1_Handle);
//                 break;
//             // case 3:
//             //     usart_printf("key3 is pressed\r\n");
//             //     break;
//             default:
//                 break;
//         }
//         vTaskDelay(pdMS_TO_TICKS(10));
// 	}
// }