/*
 * mcp2515.c
 *
 *  Created on: Aug 15, 2026
 *      Author: nemanjabulatovic
 */

#include "mcp2515.h"

extern SPI_HandleTypeDef hspi2;
extern UART_HandleTypeDef huart2;
extern osSemaphoreId spiTxSemaphoreHandle;

#define MCP_CANCTRL    0x0F
#define MCP_CNF1       0x2A
#define MCP_CNF2       0x29
#define MCP_CNF3       0x28
#define MCP_TXB0CTRL   0x30
#define MCP_TXB0SIDH   0x31

#define INST_WRITE     0x02
#define INST_RESET     0xC0
#define INST_READ      0x03

static void CS_Low(void) {
    HAL_GPIO_WritePin(SPI_CS_GPIO_Port, SPI_CS_Pin, GPIO_PIN_RESET);
}

static void CS_High(void) {
    HAL_GPIO_WritePin(SPI_CS_GPIO_Port, SPI_CS_Pin, GPIO_PIN_SET);
}

static void MCP2515_WriteRegister(uint8_t address, uint8_t value) {
	CS_Low();
	uint8_t data[3] = {INST_WRITE, address, value};
	HAL_SPI_Transmit_DMA(&hspi2, data, 3);

	osSemaphoreWait(spiTxSemaphoreHandle, 10);
	CS_High();
}


static uint8_t MCP2515_ReadRegister(uint8_t address) {
    uint8_t tx[3] = {INST_READ, address, 0x00};
    uint8_t rx[3] = {0};
    CS_Low();
    HAL_SPI_TransmitReceive(&hspi2, tx, rx, 3, 100);
    CS_High();
    return rx[2];
}

uint8_t MCP2515_Init(void) {
    CS_Low();
    uint8_t reset_cmd = INST_RESET;
    HAL_SPI_Transmit(&hspi2, &reset_cmd, 1, 100);
    CS_High();
    HAL_Delay(10);

    MCP2515_WriteRegister(MCP_CNF1, 0x00);
    MCP2515_WriteRegister(MCP_CNF2, 0x90);
    MCP2515_WriteRegister(MCP_CNF3, 0x02);

    MCP2515_WriteRegister(MCP_CANCTRL, 0x00);
    HAL_Delay(10);

    uint8_t canstat = MCP2515_ReadRegister(0x0E);
	uint8_t cnf1 = MCP2515_ReadRegister(MCP_CNF1);
	uint8_t cnf2 = MCP2515_ReadRegister(MCP_CNF2);
	uint8_t cnf3 = MCP2515_ReadRegister(MCP_CNF3);

	char buf[80];
	int len = sprintf(buf, "CANSTAT=0x%02X CNF1=0x%02X CNF2=0x%02X CNF3=0x%02X\r\n",
					   canstat, cnf1, cnf2, cnf3);
	HAL_UART_Transmit(&huart2, (uint8_t*)buf, len, 100);

    return 1;
}

void MCP2515_Send(CAN_MSG *msg) {
	uint32_t timeout = HAL_GetTick() + 50;
	while ((MCP2515_ReadRegister(MCP_TXB0CTRL) & 0x08) && HAL_GetTick() < timeout) {}
    MCP2515_WriteRegister(MCP_TXB0SIDH, (msg->id >> 3));
    MCP2515_WriteRegister(MCP_TXB0SIDH + 1, (msg->id << 5) & 0xE0);

    MCP2515_WriteRegister(MCP_TXB0SIDH + 4, msg->dlc);

    for (int i = 0; i < msg->dlc; i++) {
        MCP2515_WriteRegister(MCP_TXB0SIDH + 5 + i, msg->data[i]);
    }

    CS_Low();
    uint8_t rts_cmd = 0x81;
    HAL_SPI_Transmit(&hspi2, &rts_cmd, 1, 100);
    CS_High();

    HAL_Delay(2);
	uint8_t txctrl = MCP2515_ReadRegister(MCP_TXB0CTRL);
	uint8_t eflg   = MCP2515_ReadRegister(0x2D);
	uint8_t tec    = MCP2515_ReadRegister(0x1C);

	char dbg[80];
	int dlen = sprintf(dbg, "TX id=0x%03X TXB0CTRL=0x%02X EFLG=0x%02X TEC=%d\r\n",
						msg->id, txctrl, eflg, tec);
	HAL_UART_Transmit(&huart2, (uint8_t*)dbg, dlen, 100);
}
