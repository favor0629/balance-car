#include "MPU6050.h"
#include "MyI2C.h"
#include "MPU6050_Reg.h"
#include "stm32f10x_conf.h"

#define MPU6050_ADDRESS     0xD0
#define MPU6050_WHOAMI_VAL  0x68

/* 模块级互斥锁：保护 MPU6050 的完整事务 */
#if (configUSE_MUTEXES == 1)
static SemaphoreHandle_t s_mpu_mutex = NULL;
#endif

static void MPU6050_Lock(void)
{
#if (configUSE_MUTEXES == 1)
	if (s_mpu_mutex != NULL)
	{
		xSemaphoreTake(s_mpu_mutex, portMAX_DELAY);
	}
#endif
}

static void MPU6050_Unlock(void)
{
#if (configUSE_MUTEXES == 1)
	if (s_mpu_mutex != NULL)
	{
		xSemaphoreGive(s_mpu_mutex);
	}
#endif
}

/**
  * @brief  MPU6050写寄存器
  * @param  reg_address 寄存器地址
  * @param  data 要写入寄存器的数据
  * @retval 无
  */
void MPU6050_WriteReg(uint8_t reg_address, uint8_t data)
{
	MPU6050_Lock();

	MyI2C_Start();
	MyI2C_SendByte(MPU6050_ADDRESS);
	MyI2C_ReceiveAck();
	MyI2C_SendByte(reg_address);
	MyI2C_ReceiveAck();
	MyI2C_SendByte(data);
	MyI2C_ReceiveAck();
	MyI2C_Stop();

	MPU6050_Unlock();
}

/**
  * @brief  MPU6050读寄存器
  * @param  reg_address 寄存器地址
  * @retval 寄存器中的数据
  */
uint8_t MPU6050_ReadReg(uint8_t reg_address)
{
	uint8_t data;

	MPU6050_Lock();

	MyI2C_Start();
	MyI2C_SendByte(MPU6050_ADDRESS);
	MyI2C_ReceiveAck();
	MyI2C_SendByte(reg_address);
	MyI2C_ReceiveAck();

	MyI2C_Start();
	MyI2C_SendByte(MPU6050_ADDRESS | 0x01);
	MyI2C_ReceiveAck();
	data = MyI2C_ReceiveByte();
	MyI2C_SendAck(1);
	MyI2C_Stop();

	MPU6050_Unlock();

	return data;
}

/**
  * @brief  MPU6050连续读取多个寄存器
  * @param  reg_address 起始寄存器地址
  * @param  data_array 读取结果存放数组
  * @param  count 连续读取的字节数
  * @retval 无
  */
void MPU6050_ReadRegs(uint8_t reg_address, uint8_t *data_array, uint8_t count)
{
	uint8_t i;

	if (data_array == NULL || count == 0)
	{
		return;
	}

	MPU6050_Lock();

	MyI2C_Start();
	MyI2C_SendByte(MPU6050_ADDRESS);
	MyI2C_ReceiveAck();
	MyI2C_SendByte(reg_address);
	MyI2C_ReceiveAck();

	MyI2C_Start();
	MyI2C_SendByte(MPU6050_ADDRESS | 0x01);
	MyI2C_ReceiveAck();

	for (i = 0; i < count; ++i)
	{
		data_array[i] = MyI2C_ReceiveByte();
		if (i < count - 1)
		{
			MyI2C_SendAck(0);
		}
		else
		{
			MyI2C_SendAck(1);
		}
	}

	MyI2C_Stop();

	MPU6050_Unlock();
}

/**
  * @brief  MPU6050初始化
  * @param  无
  * @retval 无
  */
void MPU6050_Init(void)
{
	/* 先初始化底层 I2C */
	MyI2C_Init();

#if (configUSE_MUTEXES == 1)
	/* 创建 MPU 驱动级互斥锁 */
	s_mpu_mutex = xSemaphoreCreateMutex();
#endif

	/*
	 * 基础配置
	 * 注意：如果你想更稳，可以在这里读一次 WHO_AM_I 做校验
	 */
	MPU6050_WriteReg(MPU6050_PWR_MGMT_1, 0x01);   /* 退出睡眠，时钟源选择 PLL */
	MPU6050_WriteReg(MPU6050_PWR_MGMT_2, 0x00);   /* 打开全部传感器轴 */
	MPU6050_WriteReg(MPU6050_SMPLRT_DIV, 0x07);    /* 采样分频 */
	MPU6050_WriteReg(MPU6050_CONFIG, 0x00);        /* 低通滤波配置 */
	MPU6050_WriteReg(MPU6050_GYRO_CONFIG, 0x18);   /* 陀螺仪量程 ±2000dps */
	MPU6050_WriteReg(MPU6050_ACCEL_CONFIG, 0x18);  /* 加速度量程 ±16g */
}

/**
  * @brief  MPU6050获取ID号
  * @param  无
  * @retval MPU6050的ID号
  */
uint8_t MPU6050_GetID(void)
{
	return MPU6050_ReadReg(MPU6050_WHO_AM_I);
}

/**
  * @brief  MPU6050获取加速度和陀螺仪原始数据
  * @param  AccX、AccY、AccZ 三轴加速度原始值
  * @param  GyroX、GyroY、GyroZ 三轴角速度原始值
  * @retval 无
  */
void MPU6050_GetData(int16_t *AccX, int16_t *AccY, int16_t *AccZ,
                     int16_t *GyroX, int16_t *GyroY, int16_t *GyroZ)
{
	uint8_t Data[14];

	if (AccX == NULL || AccY == NULL || AccZ == NULL ||
	    GyroX == NULL || GyroY == NULL || GyroZ == NULL)
	{
		return;
	}

	MPU6050_ReadRegs(MPU6050_ACCEL_XOUT_H, Data, 14);

	*AccX  = (int16_t)((Data[0]  << 8) | Data[1]);
	*AccY  = (int16_t)((Data[2]  << 8) | Data[3]);
	*AccZ  = (int16_t)((Data[4]  << 8) | Data[5]);

	*GyroX = (int16_t)((Data[8]  << 8) | Data[9]);
	*GyroY = (int16_t)((Data[10] << 8) | Data[11]);
	*GyroZ = (int16_t)((Data[12] << 8) | Data[13]);
}

/**
  * @brief  MPU6050获取加速度和陀螺仪原始数据（结构体版）
  * @param  MPU_datas 数据输出结构体
  * @retval 无
  */
void MPU6050_GetDatas(MPU_data_s *MPU_datas)
{
	uint8_t data[14];

	if (MPU_datas == NULL)
	{
		return;
	}

	MPU6050_ReadRegs(MPU6050_ACCEL_XOUT_H, data, 14);

	MPU_datas->AccX = (int16_t)((data[0] << 8) | data[1]);
	MPU_datas->AccY = (int16_t)((data[2] << 8) | data[3]);
	MPU_datas->AccZ = (int16_t)((data[4] << 8) | data[5]);

	MPU_datas->GyroX = (int16_t)((data[8] << 8) | data[9]);
	MPU_datas->GyroY = (int16_t)((data[10] << 8) | data[11]);
	MPU_datas->GyroZ = (int16_t)((data[12] << 8) | data[13]);
}