/*
 * mpu6050.c
 *
 *  Created on: Aug 16, 2026
 *      Author: nemanjabulatovic
 */

#include "mpu6050.h"
#include "cmsis_os.h"

#define MPU6050_ADDR (0x68 << 1)
#define MPU6050_REG_PWR_MGMT_1 0x6B
#define MPU6050_REG_ACCEL_XOUT_H 0x3B

uint8_t MPU6050_Init(I2C_HandleTypeDef *hi2c) {
    uint8_t wake_up = 0x00;
    if(HAL_I2C_Mem_Write(hi2c, MPU6050_ADDR, MPU6050_REG_PWR_MGMT_1, 1, &wake_up, 1, 100) == HAL_OK) {
        return 1; // OK
    }
    return 0;
}

uint8_t MPU6050_Read_DMA(I2C_HandleTypeDef *hi2c, MPU6050_Data_t *out_data, osSemaphoreId sem) {
    /* static: a DMA transfer that outlives a timeout must not write into a
     * stack frame that has already been released. */
    static uint8_t i2c_data[6];

    /* Drop a completion left over from an earlier timed-out transfer. */
    (void)osSemaphoreWait(sem, 0);
    if(HAL_I2C_Mem_Read_DMA(hi2c, MPU6050_ADDR, MPU6050_REG_ACCEL_XOUT_H, 1, i2c_data, 6) == HAL_OK) {
        /* osSemaphoreWait returns osErrorOS on timeout, never osEventTimeout:
         * anything but osOK means the transfer did not complete. */
        if(osSemaphoreWait(sem, 10) != osOK) {
            return 0;
        } else {
            out_data->x = (int16_t)(i2c_data[0] << 8 | i2c_data[1]);
            out_data->y = (int16_t)(i2c_data[2] << 8 | i2c_data[3]);
            out_data->z = (int16_t)(i2c_data[4] << 8 | i2c_data[5]);
            return 1; // OK
        }
    }
    return 0;
}
