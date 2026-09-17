# STM32 FreeRTOS CAN Sensor Node

A sensor-node project written in C for the STM32F411RE.
It uses FreeRTOS to separate sensor sampling from CAN transmission.

## Hardware

- STM32F411RE board
- MPU6050 accelerometer/gyroscope module
- VL53L0X distance sensor
- Potentiometer
- MCP2515 CAN module with a suitable CAN transceiver
- CAN receiver for checking the transmitted messages

The current MPU6050 code reads raw accelerometer values only.

## How it works

The sensor task reads the sensors and ADC input, then sends the
results to a FreeRTOS queue. The communication task takes data
from the queue and sends it through the MCP2515.

I2C reads and SPI register writes use DMA, with semaphores
signalled by transfer-completion callbacks.

## CAN messages

| ID | Payload |
| --- | --- |
| 0x100 | Raw acceleration X, Y and Z: three signed 16-bit values |
| 0x101 | Distance field and raw ADC value: two unsigned 16-bit values |

Each value is sent high byte first.

## Build and run

1. Import the inner `DataLogger` project folder into STM32CubeIDE.
2. Check the pin configuration in `DataLogger.ioc` against your wiring.
3. Build the project and flash the board using ST-LINK.
4. Connect a correctly configured CAN receiver to inspect the messages.

UART debug output uses 115200 baud, 8N1.

## Status

This is a learning project. Startup sequencing and DMA timeout
handling need improvement. The VL53L0X distance reading also
needs further validation.

A receiver/logger application is not included.
