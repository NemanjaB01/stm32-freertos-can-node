/*
 * app_handles.h
 *
 * Peripheral and RTOS object handles defined in main.c (CubeMX-generated or
 * created in its USER CODE sections), declared once for the other modules.
 */
#ifndef INC_APP_HANDLES_H_
#define INC_APP_HANDLES_H_

#include "main.h"
#include "cmsis_os.h"

extern IWDG_HandleTypeDef hiwdg;
extern SPI_HandleTypeDef  hspi2;
extern UART_HandleTypeDef huart2;

extern osThreadId    sensorTaskHandle;
extern osThreadId    commTaskHandle;
extern osSemaphoreId canRxSemaphoreHandle;
extern osSemaphoreId spiTxSemaphoreHandle;
extern osMutexId     spiMutexHandle;

#endif /* INC_APP_HANDLES_H_ */
