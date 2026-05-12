#include "stm32f10x.h"

#include "FreeRTOS.h"
#include "task.h"

#include "OLED.h"
#include "LED.h"
#include "Key.h"
#include "MPU6050.h"
#include "Motor.h"
#include "Encoder.h"
//#include "Serial.h"
//#include "BuleSerial.h"
#include "usart.h"
#include "BlueSerial.h"
#include "PID.h"

#include <math.h>
#include <string.h>
#include <stdlib.h>

/*============================= 开关宏 =============================*/
#define USE_USART_PRINTF 1	/* 是否使用 usart_printf 进行调试输出，1使用，0不使用 */
#define BLUETOOTH_PLOT_ENABLE           0	/* 是否启用蓝牙数据绘图功能，1启用，0不启用 */


/* ========================= 任务周期定义 ========================= */
/* 默认假设 FreeRTOS tick = 1kHz */
#define IMU_TASK_PERIOD_MS              10U
#define CONTROL_TASK_PERIOD_MS          1U
#define BLUETOOTH_TASK_PERIOD_MS        20U
#define OLED_TASK_PERIOD_MS             100U

#define TIMEOUT_FOR_ANGLE_PID           10U
#define TIMEOUT_FOR_SPEED_TURN_PID      50U 	// 20U
#define SPEED_SAMPLE_PERIOD_SEC         (TIMEOUT_FOR_SPEED_TURN_PID / 1000.0f)

/* 平衡车可调控角度范围 */
#define BALANCE_RANGE                   50.0f

/* 离地保护阈值 */
#define OFF_GROUND_OUT_MAX              90.0f

/* 转向死区与恢复次数 */
#define TURN_DEAD_ZONE                  5
#define TURN_STOP_RECOVER_TIMES         4
#define SPEED_DEAD_ZONE                 5
#define SPEED_STOP_DEAD_ZONE            0.08f
#define JOYSTICK_SPEED_SCALE            35.0f
#define JOYSTICK_TURN_SCALE             25.0f
#define TURN_PWM_FEED_FORWARD_MAX       30
#define TURN_PWM_LIMIT                  70

#define BLUETOOTH_PLOT_PERIOD_MS        1000U

/* ========================= 全局变量 ========================= */

/* MPU 原始数据 */
static MPU_data_s mpu_datas;

/* 姿态相关 */
static volatile float alpha      = 0.01f;
static volatile float angle_acc  = 0.0f;
static volatile float angle_gyro = 0.0f;
static volatile float angle      = 0.0f;

/* 运行状态 */
static volatile uint8_t run_flag = 0;   /* 0停止，1运行，2离地恢复 */

/* 电机输出与速度 */
static volatile int16_t left_pwm  = 0;		// 左电机PWM输出
static volatile int16_t right_pwm = 0;		// 右电机PWM输出
static volatile int16_t ave_pwm   = 0;		// 平均PWM输出，ave_pwm = (left_pwm + right_pwm) / 2
static volatile int16_t dif_pwm   = 0;		// PWM差值，dif_pwm = left_pwm - right_pwm，正值表示左转，负值表示右转

static volatile float left_speed  = 0.0f;
static volatile float right_speed = 0.0f;
static volatile float ave_speed   = 0.0f;
static volatile float diff_speed  = 0.0f;

/* 转向恢复逻辑 */
static volatile uint8_t trun_cmd_active_last   = 0;	/* 上次控制周期转向命令是否有效，0无效，1有效 */
static volatile uint8_t trun_stop_recover_flag  = 0;		/* 转向控制停止标志位，0表示未停止，1表示已停止 */
static volatile uint8_t trun_stop_recover_count = 0;		/*转向控制停止计数，用于实现转向控制停止一段时间后恢复*/
static volatile int16_t turn_pwm_feed_forward   = 0;	/* 转向控制前馈PWM值，正值表示左转，负值表示右转 */

/* 运行时恢复用的状态 */
static uint8_t s_recover_speed_change_count = 0;
static uint8_t s_recover_last_direction     = 2; /* 0后退，1前进，2静止 */

/* ========================= PID 结构体 ========================= */
/*
 * 所以这里分成两步：
 * 1) 启动时先 PID_Init 清状态
 * 2) 再写入默认参数
 * 之后如果蓝牙调参，重启/恢复时只清运行状态，不清参数
 */
static PID_t angle_pid = {
    .Kp = 2.3f,
    .Ki = 0.1f,
    .Kd = 3.1f,

    .OutMax = 100.0f,
    .OutMin = -100.0f,

    .OutOffset = 3.0f,

    .ErrorIntMax = 650.0f,
    .ErrorIntMin = -650.0f,
};

static PID_t speed_pid = {
    .Kp = 2.4f,
    .Ki = 0.05f,
    .Kd = 0.0f,

    .OutMax = 20.0f,
    .OutMin = -20.0f,

    .ErrorIntMax = 150.0f,
    .ErrorIntMin = -150.0f,
};

static PID_t trun_pid = {
    .Kp = 4.0f,
    .Ki = 3.0f,
    .Kd = 0.0f,

    .OutMax = 40.0f,
    .OutMin = -40.0f,

    .ErrorIntMax = 20.0f,
    .ErrorIntMin = -20.0f,
};

/* ========================= 函数声明 ========================= */
static void Module_Init(void);
static void PID_ApplyDefaultParams(void);
static void PID_ClearRuntimeState(PID_t *pid);
static void Balance_ResetRuntimeState(void);
static void Balance_EnterOffGroundMode(void);
static void Balance_OffGroundProtectCheck(const PID_t *pid, float current_angle, uint16_t timer_count);
static void Balance_RecoveryCheck(void);
static void GetDirection(float speed, uint8_t *direction);
static void SetLedByRunFlag(uint8_t state);

static void IMU_Task(void *argument);
static void Control_Task(void *argument);
static void Bluetooth_Task(void *argument);
static void OLED_Task(void *argument);
static void copy_pid(PID_t *dst, const PID_t *src);

/* ========================= 主函数 ========================= */
int main(void)
{
    NVIC_PriorityGroupConfig(NVIC_PriorityGroup_4);	/* FreeRTOS 要求 NVIC 优先级分组为 4 */

	// 	// 运行时的pid
	// PID_t run_angle_pid;
	// PID_t run_speed_pid;
	// PID_t run_trun_pid;

	// copy_pid(&run_angle_pid, &angle_pid);
	// copy_pid(&run_speed_pid, &speed_pid);
	// copy_pid(&run_trun_pid, &trun_pid);

    Module_Init();



    xTaskCreate(IMU_Task,
                "IMU",
                384,
                NULL,
                5,
                NULL);

    xTaskCreate(Control_Task,
                "CTRL",
                512,
                NULL,
                4,
                NULL);

    xTaskCreate(Bluetooth_Task,
                "BT",
                512,
                NULL,
                3,
                NULL);

    xTaskCreate(OLED_Task,
                "OLED",
                384,
                NULL,
                1,
                NULL);


    xTaskCreate(Key_Task,
                "KEY",
                128,
                NULL,
                2,
                NULL);

    xTaskCreate(LED_Task,
                "LED",
                128,
                NULL,
                1,
                NULL);

    vTaskStartScheduler();

    /* 正常不会到这里 */
    while (1)
    {
    }
}

/* ========================= 初始化 ========================= */
static void Module_Init(void)
{
    OLED_Init();
    LED_Init();
    Key_Init();

    Encoder_Init();
    Motor_Init();

	#if (USE_USART_PRINTF == 1)
	USART1_Init(9600);
	#endif
	

    /* MPU6050 依赖你前面改过的 FreeRTOS 安全版 MyI2C */
    MPU6050_Init();

    
    BlueSerial_Init();

    /* 启动时，先清运行态，再恢复默认参数 */
    PID_Init(&angle_pid);
    PID_Init(&speed_pid);
    PID_Init(&trun_pid);
    PID_ApplyDefaultParams();

    Balance_ResetRuntimeState();
    run_flag = 0;
    SetLedByRunFlag(run_flag);
}

/* ========================= PID 默认参数恢复 ========================= */
/*
 * 只在系统启动时调用一次。
 * 如果你希望“离地恢复时保持蓝牙调过的参数”，就不要在恢复时调用这个函数。
 */
static void PID_ApplyDefaultParams(void)
{
    angle_pid.Kp = 2.3f;
    angle_pid.Ki = 0.1f;
    angle_pid.Kd = 3.1f;
    angle_pid.OutMax = 100.0f;
    angle_pid.OutMin = -100.0f;
    angle_pid.OutOffset = 3.0f;
    angle_pid.ErrorIntMax = 650.0f;
    angle_pid.ErrorIntMin = -650.0f;

    speed_pid.Kp = 2.4f;
    speed_pid.Ki = 0.05f;
    speed_pid.Kd = 0.0f;
    speed_pid.OutMax = 20.0f;
    speed_pid.OutMin = -20.0f;
    speed_pid.ErrorIntMax = 150.0f;
    speed_pid.ErrorIntMin = -150.0f;

    trun_pid.Kp = 4.0f;
    trun_pid.Ki = 3.0f;
    trun_pid.Kd = 0.0f;
    trun_pid.OutMax = 40.0f;
    trun_pid.OutMin = -40.0f;
    trun_pid.ErrorIntMax = 20.0f;
    trun_pid.ErrorIntMin = -20.0f;
}

/* 只清运行状态，不清 Kp/Ki/Kd/限幅参数 */
static void PID_ClearRuntimeState(PID_t *pid)
{
    if (pid == NULL)
    {
        return;
    }

    pid->Target = 0.0f;
    pid->Actual = 0.0f;
    pid->Actual1 = 0.0f;
    pid->Out = 0.0f;
    pid->Error0 = 0.0f;
    pid->Error1 = 0.0f;
    pid->ErrorInt = 0.0f;
}

/* 清整个控制系统的运行态 */
static void Balance_ResetRuntimeState(void)
{
    taskENTER_CRITICAL();

    PID_ClearRuntimeState(&angle_pid);
    PID_ClearRuntimeState(&speed_pid);
    PID_ClearRuntimeState(&trun_pid);

    left_pwm = 0;
    right_pwm = 0;
    ave_pwm = 0;
    dif_pwm = 0;

    left_speed = 0.0f;
    right_speed = 0.0f;
    ave_speed = 0.0f;
    diff_speed = 0.0f;

    trun_cmd_active_last = 0;
    trun_stop_recover_flag = 0;
    trun_stop_recover_count = 0;
    turn_pwm_feed_forward = 0;

    s_recover_speed_change_count = 0;
    s_recover_last_direction = 2;

    taskEXIT_CRITICAL();
}

/* 离地状态进入 */
static void Balance_EnterOffGroundMode(void)
{
    taskENTER_CRITICAL();

    run_flag = 2;

    Motor_SetPWM(ENCODER_LEFT, 0);
    Motor_SetPWM(ENCODER_RIGHT, 0);

    dif_pwm = 0;
    turn_pwm_feed_forward = 0;
    trun_stop_recover_flag = 0;
    trun_stop_recover_count = 0;
    trun_cmd_active_last = 0;

    s_recover_speed_change_count = 0;
    s_recover_last_direction = 2;

    taskEXIT_CRITICAL();
}

/* ========================= IMU 任务 ========================= */
/*
 * 10ms 采样一次 MPU6050，并执行互补滤波
 * 注意：这里不做 PID，不做电机控制，只负责“产生角度”
 */
static void IMU_Task(void *argument)
{
    (void)argument;

    TickType_t last_wake_time = xTaskGetTickCount();
    const float dt = IMU_TASK_PERIOD_MS / 1000.0f;

    for (;;)
    {
        MPU6050_GetDatas(&mpu_datas);

        /* 陀螺仪零漂修正 */
		/*校准陀螺仪Y轴零漂*/
		/*此值需实测确定，不同的设备零漂一般不同*/
		/*实测方法是，在完全静止时，观察OLED显示的GY值，即为零漂值*/
		/*然后在此处将零漂值减去，使得完全静止时，GY值为0*/
        mpu_datas.GyroY -= 16;

        /* 由加速度计计算角度 */
        angle_acc = -atan2f((float)mpu_datas.AccX, (float)mpu_datas.AccZ) * 180.0f / 3.1415926f;
		/*校准中心角度*/
		/*此值需实测确定，不同的设备中心角度一般不同*/
		/*实测方法是，使平衡车绝对竖直，观察OLED显示的角度环实际值，即为中心角度偏移值*/
		/*然后在此处将偏移值减去，使得绝对竖直时，角度环实际值为0*/
        angle_acc -= 0.5f;

        /* 由陀螺仪积分得到角度 */
		/*由陀螺仪积分得到角度值*/
		/*互补滤波下，角度积分要在上次滤波后的angle上进行*/
		/*公式中32768是int16_t变量的最大值，2000是陀螺仪配置的满量程2000度每秒，dt是间隔时间*/
        angle_gyro = angle + ((float)mpu_datas.GyroY / 32768.0f) * 2000.0f * dt;

        /* 互补滤波，得到稳定的角度值 */
        angle = alpha * angle_acc + (1.0f - alpha) * angle_gyro;

        /* 倒地保护：角度超出范围，直接停止 */
        if (angle > BALANCE_RANGE || angle < -BALANCE_RANGE)
        {
            run_flag = 0;
            Motor_SetPWM(ENCODER_LEFT, 0);
            Motor_SetPWM(ENCODER_RIGHT, 0);
        }

        vTaskDelayUntil(&last_wake_time, pdMS_TO_TICKS(IMU_TASK_PERIOD_MS));
    }
}

/* ========================= 控制任务 ========================= */
/*
 * 1ms 周期任务
 * 内部用计数器分频：
 * - 10ms 执行角度环
 * - 50ms 执行速度环和转向环
 *
 */
static void Control_Task(void *argument)
{
    (void)argument;

    TickType_t last_wake_time = xTaskGetTickCount();
    uint16_t angle_tick = 0;		// 角度环控制计数值
    uint16_t speed_tick = 0;		// 速度环控制计数值
    uint8_t last_run_flag = 0xFF;

    for (;;)
    {
        /* 按键处理：K1 控制启动/停止 */
        uint8_t key_number = Key_GetNum();
        if (key_number == 1)
        {
            if (run_flag == 0 || run_flag == 2)
            {
                /* 启动前先清空运行状态，保留蓝牙调过的 PID 参数 */
                Balance_ResetRuntimeState();
                run_flag = 1;
            }
            else
            {
                run_flag = 0;
                Balance_ResetRuntimeState();
                Motor_SetPWM(ENCODER_LEFT, 0);
                Motor_SetPWM(ENCODER_RIGHT, 0);
            }
        }

        /* LED 状态机切换，只在状态变化时切换模式 */
        if (run_flag != last_run_flag)
        {
            SetLedByRunFlag(run_flag);
            last_run_flag = run_flag;
        }

        /* 1ms 计时 */
        angle_tick++;
        speed_tick++;

        /* 10ms：角度环 */
        if (angle_tick >= TIMEOUT_FOR_ANGLE_PID)
        {
            angle_tick = 0;

            if (run_flag == 1)
            {
                angle_pid.Actual = angle;
                PID_Update(&angle_pid);

                ave_pwm = -(int16_t)angle_pid.Out;

                left_pwm = ave_pwm + dif_pwm / 2;
                right_pwm = ave_pwm - dif_pwm / 2;

                if (left_pwm > 100)       left_pwm = 100;
                else if (left_pwm < -100) left_pwm = -100;

                if (right_pwm > 100)       right_pwm = 100;
                else if (right_pwm < -100) right_pwm = -100;

                Motor_SetPWM(ENCODER_LEFT, (int8_t)left_pwm);
                Motor_SetPWM(ENCODER_RIGHT, (int8_t)right_pwm);

                /* 离地保护检测 */
                Balance_OffGroundProtectCheck(&angle_pid, angle, 10U);
            }
            else
            {
                Motor_SetPWM(ENCODER_LEFT, 0);
                Motor_SetPWM(ENCODER_RIGHT, 0);
            }
        }

        /* 50ms：速度环 + 转向环 + 离地恢复检测 */
        if (speed_tick >= TIMEOUT_FOR_SPEED_TURN_PID)
        {
            speed_tick = 0;

            left_speed = (float)Encoder_Get(ENCODER_LEFT) / 44.0f / SPEED_SAMPLE_PERIOD_SEC / 9.27666f;
            right_speed = (float)Encoder_Get(ENCODER_RIGHT) / 44.0f / SPEED_SAMPLE_PERIOD_SEC / 9.27666f;

            ave_speed = (left_speed + right_speed) / 2.0f;
            diff_speed = left_speed - right_speed;

            if (run_flag == 1)
            {
                /* 速度环 */
                speed_pid.Actual = ave_speed;
                if (fabsf(speed_pid.Target) < SPEED_STOP_DEAD_ZONE &&
                    fabsf(speed_pid.Actual) < SPEED_STOP_DEAD_ZONE)		// 死区判断，避免不必要的积分和微分运算
                {
                    speed_pid.ErrorInt = 0.0f;
                    speed_pid.Out = 0.0f;
                    angle_pid.Target = 0.0f;
                }
                else
                {
                    PID_Update(&speed_pid);
                    angle_pid.Target = speed_pid.Out;	//速度环的输出值给到角度环的目标值，构成串级PID
                }

                /* 转向环 */
                trun_pid.Actual = diff_speed;			//转向环实际值为diff_speed
                PID_Update(&trun_pid);

                if (trun_stop_recover_flag)
                {
                    dif_pwm = 0;
                    trun_stop_recover_count++;

                    if (trun_stop_recover_count >= TURN_STOP_RECOVER_TIMES)
                    {
                        trun_stop_recover_flag = 0;
                        trun_stop_recover_count = 0;
                    }
                }
                else
                {
                    int16_t turn_out = (int16_t)trun_pid.Out + turn_pwm_feed_forward;

                    if (turn_out > TURN_PWM_LIMIT)       turn_out = TURN_PWM_LIMIT;
                    else if (turn_out < -TURN_PWM_LIMIT) turn_out = -TURN_PWM_LIMIT;

                    dif_pwm = turn_out;
                }
            }
            else if (run_flag == 2)
            {
                /* 非阻塞恢复检测 */
                Balance_RecoveryCheck();
                Motor_SetPWM(ENCODER_LEFT, 0);
                Motor_SetPWM(ENCODER_RIGHT, 0);
            }
            else
            {
                Motor_SetPWM(ENCODER_LEFT, 0);
                Motor_SetPWM(ENCODER_RIGHT, 0);
            }
        }

        vTaskDelayUntil(&last_wake_time, pdMS_TO_TICKS(CONTROL_TASK_PERIOD_MS));
    }
}

/* ========================= 蓝牙任务 ========================= */
/*
 * 50ms 处理一次蓝牙数据包
 * 这里把原来 main 循环里的蓝牙解析搬过来。
 * 注意：先把串口包复制到本地缓冲，再 strtok，避免内部缓冲被覆盖。
 */
static void Bluetooth_Task(void *argument)
{
    (void)argument;

    TickType_t last_wake_time = xTaskGetTickCount();
    uint16_t plot_tick = 0;

    for (;;)
    {
        if (BlueSerial_GetRxFlag() == 1)
        {
            char rx_copy[100];
            char *tag;
            char *name;
            char *value;

            const char *rx_packet = BlueSerial_GetRxPacket();
            if (rx_packet != NULL)
            {
                strncpy(rx_copy, rx_packet, sizeof(rx_copy) - 1);
                rx_copy[sizeof(rx_copy) - 1] = '\0';

                tag = strtok(rx_copy, ",");
                if (tag != NULL)
                {
                    if (strcmp(tag, "key") == 0)
                    {
                        /* 预留接口 */
                        (void)strtok(NULL, ",");
                        (void)strtok(NULL, ",");
                    }
                    else if (strcmp(tag, "slider") == 0)
                    {
                        name = strtok(NULL, ",");
                        value = strtok(NULL, ",");

                        if (name != NULL && value != NULL)
                        {
                            float v = (float)atof(value);

                            taskENTER_CRITICAL();
                            if (strcmp(name, "AngleKp") == 0)
                            {
                                angle_pid.Kp = v;
                            }
                            else if (strcmp(name, "AngleKi") == 0)
                            {
                                angle_pid.Ki = v;
                            }
                            else if (strcmp(name, "AngleKd") == 0)
                            {
                                angle_pid.Kd = v;
                            }
                            else if (strcmp(name, "SpeedKp") == 0)
                            {
                                speed_pid.Kp = v;
                            }
                            else if (strcmp(name, "SpeedKi") == 0)
                            {
                                speed_pid.Ki = v;
                            }
                            else if (strcmp(name, "SpeedKd") == 0)
                            {
                                speed_pid.Kd = v;
                            }
                            else if (strcmp(name, "TurnKp") == 0)
                            {
                                trun_pid.Kp = v;
                            }
                            else if (strcmp(name, "TurnKi") == 0)
                            {
                                trun_pid.Ki = v;
                            }
                            else if (strcmp(name, "TurnKd") == 0)
                            {
                                trun_pid.Kd = v;
                            }
                            else if (strcmp(name, "Offset") == 0)
                            {
                                angle_pid.OutOffset = v;
                            }
                            taskEXIT_CRITICAL();
                        }
                    }
                    else if (strcmp(tag, "joystick") == 0)
                    {
                        char *lh_str = strtok(NULL, ",");
                        char *lv_str = strtok(NULL, ",");
                        char *rh_str = strtok(NULL, ",");
                        char *rv_str = strtok(NULL, ",");

                        if (lh_str != NULL && lv_str != NULL && rh_str != NULL && rv_str != NULL)
                        {
                            int8_t LH = (int8_t)atoi(lh_str);
                            int8_t LV = (int8_t)atoi(lv_str);
                            int8_t RH = (int8_t)atoi(rh_str);
                            int8_t RV = (int8_t)atoi(rv_str);
                            uint8_t turn_cmd_active;

                            (void)LH;
                            (void)RV;

                            taskENTER_CRITICAL();

                            if (LV > SPEED_DEAD_ZONE || LV < -SPEED_DEAD_ZONE)
                            {
                                speed_pid.Target = LV / JOYSTICK_SPEED_SCALE;
                            }
                            else
                            {
                                speed_pid.Target = 0.0f;
                                speed_pid.ErrorInt = 0.0f;
                            }

                            turn_cmd_active = (RH > TURN_DEAD_ZONE || RH < -TURN_DEAD_ZONE) ? 1 : 0;

                            if (turn_cmd_active)
                            {
                                trun_pid.Target = RH / JOYSTICK_TURN_SCALE;
                                turn_pwm_feed_forward = (int16_t)RH * TURN_PWM_FEED_FORWARD_MAX / 100;
                            }
                            else
                            {
                                trun_pid.Target = 0.0f;
                                trun_pid.ErrorInt = 0.0f;
                                turn_pwm_feed_forward = 0;
                            }

                            if (trun_cmd_active_last == 1 && turn_cmd_active == 0)
                            {
                                trun_stop_recover_flag = 1;
                                trun_stop_recover_count = 0;

                                trun_pid.Out = 0.0f;
                                dif_pwm = 0;
                                turn_pwm_feed_forward = 0;
                            }

                            trun_cmd_active_last = turn_cmd_active;

                            taskEXIT_CRITICAL();
                        }
                    }
                }
            }
        }

        /*
         * 调试波形输出
         * 频率不要太高，否则蓝牙串口会拖慢系统
         */
        if (BLUETOOTH_PLOT_ENABLE)
        {
            plot_tick += BLUETOOTH_TASK_PERIOD_MS;
            if (plot_tick >= BLUETOOTH_PLOT_PERIOD_MS)
            {
                float out_val, target_val, err_val;

                plot_tick = 0;

                taskENTER_CRITICAL();
                out_val = trun_pid.Out;
                target_val = trun_pid.Target;
                err_val = trun_pid.ErrorInt;
                taskEXIT_CRITICAL();

                BlueSerial_Printf("[plot,%f,%f,%f]", out_val, target_val, err_val);
            }
        }

        vTaskDelayUntil(&last_wake_time, pdMS_TO_TICKS(BLUETOOTH_TASK_PERIOD_MS));
    }
}

/* ========================= OLED 任务 ========================= */
static void OLED_Task(void *argument)
{
    (void)argument;

    TickType_t last_wake_time = xTaskGetTickCount();

    for (;;)
    {
        OLED_Clear();

        {
            float angle_snapshot;
            float ave_speed_snapshot;
            float diff_speed_snapshot;
            uint8_t run_snapshot;
            MPU_data_s mpu_snapshot;
            float angle_kp, angle_ki, angle_kd, angle_target, angle_out;
            float speed_kp, speed_ki, speed_kd, speed_target, speed_out;
            float turn_kp, turn_ki, turn_kd, turn_target, turn_out;
            int16_t gyro_y;

            taskENTER_CRITICAL();
            angle_snapshot = angle;
            ave_speed_snapshot = ave_speed;
            diff_speed_snapshot = diff_speed;
            run_snapshot = run_flag;
            mpu_snapshot = mpu_datas;

            angle_kp = angle_pid.Kp;
            angle_ki = angle_pid.Ki;
            angle_kd = angle_pid.Kd;
            angle_target = angle_pid.Target;
            angle_out = angle_pid.Out;

            speed_kp = speed_pid.Kp;
            speed_ki = speed_pid.Ki;
            speed_kd = speed_pid.Kd;
            speed_target = speed_pid.Target;
            speed_out = speed_pid.Out;

            turn_kp = trun_pid.Kp;
            turn_ki = trun_pid.Ki;
            turn_kd = trun_pid.Kd;
            turn_target = trun_pid.Target;
            turn_out = trun_pid.Out;

            gyro_y = mpu_snapshot.GyroY;
            taskEXIT_CRITICAL();

            OLED_Printf(0, 0, OLED_6X8,  "  angle");
            OLED_Printf(0, 8, OLED_6X8,  "P:%05.2f", angle_kp);
            OLED_Printf(0, 16, OLED_6X8, "I:%05.2f", angle_ki);
            OLED_Printf(0, 24, OLED_6X8, "D:%05.2f", angle_kd);
            OLED_Printf(0, 32, OLED_6X8, "T:%+05.1f", angle_target);
            OLED_Printf(0, 40, OLED_6X8, "A:%+05.1f", angle_snapshot);
            OLED_Printf(0, 48, OLED_6X8, "O:%+05.0f", angle_out);
            OLED_Printf(0, 56, OLED_6X8, "GY:%+05d", gyro_y);
            OLED_Printf(56, 56, OLED_6X8, "flag:%d", run_snapshot);

            OLED_Printf(50, 0, OLED_6X8,  "Speed");
            OLED_Printf(50, 8, OLED_6X8,  "%05.2f", speed_kp);
            OLED_Printf(50, 16, OLED_6X8, "%05.2f", speed_ki);
            OLED_Printf(50, 24, OLED_6X8, "%05.2f", speed_kd);
            OLED_Printf(50, 32, OLED_6X8, "%+05.1f", speed_target);
            OLED_Printf(50, 40, OLED_6X8, "%+05.1f", ave_speed_snapshot);
            OLED_Printf(50, 48, OLED_6X8, "%+05.0f", speed_out);

            OLED_Printf(88, 0, OLED_6X8,  "Turn");
            OLED_Printf(88, 8, OLED_6X8,  "%05.2f", turn_kp);
            OLED_Printf(88, 16, OLED_6X8, "%05.2f", turn_ki);
            OLED_Printf(88, 24, OLED_6X8, "%05.2f", turn_kd);
            OLED_Printf(88, 32, OLED_6X8, "%+05.1f", turn_target);
            OLED_Printf(88, 40, OLED_6X8, "%+05.1f", diff_speed_snapshot);
            OLED_Printf(88, 48, OLED_6X8, "%+05.0f", turn_out);
        }

        OLED_Update();

        vTaskDelayUntil(&last_wake_time, pdMS_TO_TICKS(OLED_TASK_PERIOD_MS));
    }
}

/* ========================= 离地保护 ========================= */
/*
 * 1ms 调用一次，当角度在可控范围内但 PID 输出过大时，认为可能离地了。
 * 这里不做阻塞等待，只做计数判断。
 */
static void Balance_OffGroundProtectCheck(const PID_t *pid, float current_angle, uint16_t timer_count)
{
    static uint16_t count = 0;

    if (fabsf(current_angle) < BALANCE_RANGE && fabsf(pid->Out) > OFF_GROUND_OUT_MAX)
    {
        count++;
        if (count >= timer_count)
        {
            count = 0;
            Balance_EnterOffGroundMode();
        }
    }
    else
    {
        count = 0;
    }
}

/* ========================= 离地恢复检测 ========================= */
/*
 * 原来你的 judge_ground_contact() 是 while 忙等，这在 FreeRTOS 里不合适。
 * 这里改成每 50ms 检查一次的非阻塞状态机。
 */
static void Balance_RecoveryCheck(void)
{
    uint8_t current_direction = 2;

    if (fabsf(ave_speed) > 0.1f)
    {
        GetDirection(ave_speed, &current_direction);

        if (current_direction != 2 &&
            s_recover_last_direction != 2 &&
            current_direction != s_recover_last_direction)
        {
            s_recover_speed_change_count++;
        }

        s_recover_last_direction = current_direction;
    }

    if (s_recover_speed_change_count >= 2U)
    {
        s_recover_speed_change_count = 0;
        s_recover_last_direction = 2;

        Balance_ResetRuntimeState();
        run_flag = 1;
        SetLedByRunFlag(run_flag);
    }
}

/* ========================= 方向判断 ========================= */
static void GetDirection(float speed, uint8_t *direction)
{
    if (direction == NULL)
    {
        return;
    }

    if (speed > 0.0f)
    {
        *direction = 1; /* 前进 */
    }
    else if (speed < 0.0f)
    {
        *direction = 0; /* 后退 */
    }
    else
    {
        *direction = 2; /* 静止 */
    }
}

/* ========================= LED 状态控制 ========================= */
static void SetLedByRunFlag(uint8_t state)
{
    if (state == 1)
    {
        LED_ON();
    }
    else if (state == 2)
    {
        LED_Breath();
    }
    else
    {
        LED_OFF();
    }
}



static void copy_pid(PID_t *dst, const PID_t *src)
{
	if (dst == NULL || src == NULL)
	{
		return;
	}

	dst->Kp = src->Kp;
	dst->Ki = src->Ki;
	dst->Kd = src->Kd;
	dst->OutMax = src->OutMax;
	dst->OutMin = src->OutMin;
	dst->OutOffset = src->OutOffset;
	dst->ErrorIntMax = src->ErrorIntMax;
	dst->ErrorIntMin = src->ErrorIntMin;

	/* 运行状态不复制 */
}