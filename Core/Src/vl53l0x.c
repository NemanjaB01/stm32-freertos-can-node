/*
 * vl53l0x.c
 *
 *  Created on: Aug 16, 2026
 *      Author: nemanjabulatovic
 */

#include "vl53l0x.h"

#define VL53L0X_ADDR               (0x29 << 1)
#define VL53L0X_REG_SYSRANGE_START 0x00
#define VL53L0X_REG_RESULT         0x14

uint8_t VL53L0X_StartMeasurement(I2C_HandleTypeDef *hi2c) {
    uint8_t start_cmd = 0x01;

    if(HAL_I2C_Mem_Write(hi2c, VL53L0X_ADDR, VL53L0X_REG_SYSRANGE_START, 1, &start_cmd, 1, 50) == HAL_OK) {
        return 1;
    }
    return 0;
}

uint8_t VL53L0X_ReadDistance_DMA(I2C_HandleTypeDef *hi2c, uint16_t *distance_mm, osSemaphoreId sem) {
    /* static: a DMA transfer that outlives a timeout must not write into a
     * stack frame that has already been released. */
    static uint8_t lidar_data[2];

    /* Drop a completion left over from an earlier timed-out transfer. */
    (void)osSemaphoreWait(sem, 0);
    if(HAL_I2C_Mem_Read_DMA(hi2c, VL53L0X_ADDR, VL53L0X_REG_RESULT, 1, lidar_data, 2) == HAL_OK) {
        /* osSemaphoreWait returns osErrorOS on timeout, never osEventTimeout:
         * anything but osOK means the transfer did not complete. */
        if(osSemaphoreWait(sem, 10) != osOK) {
            return 0;
        } else {
            *distance_mm = (uint16_t)(lidar_data[0] << 8 | lidar_data[1]);
            return 1;
        }
    }
    return 0;
}
