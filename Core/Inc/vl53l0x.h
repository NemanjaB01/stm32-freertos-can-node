/*
 * vl53l0x.h
 *
 *  Created on: Aug 16, 2026
 *      Author: nemanjabulatovic
 */

#ifndef INC_VL53L0X_H_
#define INC_VL53L0X_H_

#include "stm32f4xx_hal.h"
#include "cmsis_os.h"

uint8_t VL53L0X_StartMeasurement(I2C_HandleTypeDef *hi2c);
uint8_t VL53L0X_ReadDistance_DMA(I2C_HandleTypeDef *hi2c, uint16_t *distance_mm, osSemaphoreId sem);

#endif /* INC_VL53L0X_H_ */
