#ifndef __MPU6050_H
#define __MPU6050_H

#include "stm32f10x.h"
#include "FreeRTOS.h"
#include "task.h"
#include "semphr.h"

typedef struct
{
	int16_t AccX;
	int16_t AccY;
	int16_t AccZ;
	int16_t GyroX;
	int16_t GyroY;
	int16_t GyroZ;
} MPU_data_s;

void MPU6050_WriteReg(uint8_t reg_address, uint8_t data);
void MPU6050_ReadRegs(uint8_t reg_address, uint8_t *data_array, uint8_t count);
uint8_t MPU6050_ReadReg(uint8_t reg_address);

void MPU6050_Init(void);
uint8_t MPU6050_GetID(void);
void MPU6050_GetData(int16_t *AccX, int16_t *AccY, int16_t *AccZ,
                     int16_t *GyroX, int16_t *GyroY, int16_t *GyroZ);
void MPU6050_GetDatas(MPU_data_s *MPU_datas);

#endif /* __MPU6050_H */