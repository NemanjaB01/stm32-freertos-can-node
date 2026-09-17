/*
 * mpu6050.h
 *
 *  Created on: Aug 16, 2026
 *      Author: nemanjabulatovic
 */

#ifndef INC_MPU6050_H_
#define INC_MPU6050_H_

#include "stm32f4xx_hal.h"
#include "cmsis_os.h"

typedef struct {
    int16_t x;
    int16_t y;
    int16_t z;
} MPU6050_Data_t;

uint8_t MPU6050_Init(I2C_HandleTypeDef *hi2c);
uint8_t MPU6050_Read_DMA(I2C_HandleTypeDef *hi2c, MPU6050_Data_t *out_data, osSemaphoreId sem);


#endif /* INC_MPU6050_H_ */
