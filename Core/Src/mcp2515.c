/*
 * mcp2515.c
 *
 *  Created on: Aug 15, 2026
 *      Author: nemanjabulatovic
 */

#include "mcp2515.h"
#include "app_handles.h"

#define MCP_CANSTAT    0x0E
#define MCP_CANCTRL    0x0F
#define MCP_TEC        0x1C
#define MCP_CNF3       0x28
#define MCP_CNF2       0x29
#define MCP_CNF1       0x2A
#define MCP_CANINTE    0x2B
#define MCP_EFLG       0x2D
#define MCP_TXB0CTRL   0x30
#define MCP_TXB0SIDH   0x31
#define MCP_RXB0CTRL   0x60
#define MCP_RXB1CTRL   0x70

#define INST_WRITE     0x02
#define INST_READ      0x03
#define INST_RTS_TXB0  0x81
#define INST_READ_RXB0 0x90   /* read from RXB0SIDH, clears RX0IF on CS high */
#define INST_READ_RXB1 0x94   /* read from RXB1SIDH, clears RX1IF on CS high */
#define INST_STATUS    0xA0
#define INST_RESET     0xC0

#define STATUS_RX0IF   0x01
#define STATUS_RX1IF   0x02
#define SIDL_IDE       0x08
#define TXREQ          0x08

#define SPI_LOCK_MS    20U

static uint8_t SchedulerRunning(void) {
    return (xTaskGetSchedulerState() != taskSCHEDULER_NOT_STARTED) ? 1U : 0U;
}

/* The controller is shared by the comm task (TX) and the CAN RX task. */
static uint8_t Spi_Lock(void) {
    if (!SchedulerRunning()) {
        return 1U;
    }
    return (osMutexWait(spiMutexHandle, SPI_LOCK_MS) == osOK) ? 1U : 0U;
}

static void Spi_Unlock(void) {
    if (SchedulerRunning()) {
        (void)osMutexRelease(spiMutexHandle);
    }
}

static void CS_Low(void) {
    HAL_GPIO_WritePin(SPI_CS_GPIO_Port, SPI_CS_Pin, GPIO_PIN_RESET);
}

static void CS_High(void) {
    HAL_GPIO_WritePin(SPI_CS_GPIO_Port, SPI_CS_Pin, GPIO_PIN_SET);
}

static void MCP2515_WriteRegister(uint8_t address, uint8_t value) {
    uint8_t data[3] = {INST_WRITE, address, value};
    CS_Low();
    if (SchedulerRunning()) {
        /* Drop a completion left over from an earlier timed-out transfer. */
        (void)osSemaphoreWait(spiTxSemaphoreHandle, 0);
        if (HAL_SPI_Transmit_DMA(&hspi2, data, 3) == HAL_OK) {
            if (osSemaphoreWait(spiTxSemaphoreHandle, 10) != osOK) {
                (void)HAL_SPI_Abort(&hspi2);
            }
        }
    } else {
        /* Before the scheduler starts the semaphore cannot be waited on. */
        (void)HAL_SPI_Transmit(&hspi2, data, 3, 100);
    }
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

static uint8_t MCP2515_ReadStatus(void) {
    uint8_t tx[2] = {INST_STATUS, 0x00};
    uint8_t rx[2] = {0};

    CS_Low();
    HAL_SPI_TransmitReceive(&hspi2, tx, rx, 2, 10);
    CS_High();

    return rx[1];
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
    /* Receive: accept all frames (filters off), RXB0 rolls over into RXB1,
     * INT pin asserted while either receive buffer is full. */
    MCP2515_WriteRegister(MCP_RXB0CTRL, 0x64);
    MCP2515_WriteRegister(MCP_RXB1CTRL, 0x60);
    MCP2515_WriteRegister(MCP_CANINTE, STATUS_RX0IF | STATUS_RX1IF);
    MCP2515_WriteRegister(MCP_CANCTRL, 0x00);   /* normal mode */

    HAL_Delay(10);

    uint8_t canstat = MCP2515_ReadRegister(MCP_CANSTAT);
    uint8_t cnf1 = MCP2515_ReadRegister(MCP_CNF1);
    uint8_t cnf2 = MCP2515_ReadRegister(MCP_CNF2);
    uint8_t cnf3 = MCP2515_ReadRegister(MCP_CNF3);

    char buf[80];
    int len = snprintf(buf, sizeof(buf), "CANSTAT=0x%02X CNF1=0x%02X CNF2=0x%02X CNF3=0x%02X\r\n",
                       canstat, cnf1, cnf2, cnf3);
    HAL_UART_Transmit(&huart2, (uint8_t*)buf, (uint16_t)len, 100);

    /* Normal mode reads back as 0x00 in CANSTAT.OPMOD. */
    return ((canstat & 0xE0) == 0x00) ? 1U : 0U;
}

uint8_t MCP2515_Send(const CAN_MSG *msg) {
    uint8_t sent = 0U;

    if (Spi_Lock() == 0U) {
        return 0U;
    }

    uint32_t start = HAL_GetTick();
    uint8_t busy;
    while (((busy = (MCP2515_ReadRegister(MCP_TXB0CTRL) & TXREQ)) != 0U) &&
           ((HAL_GetTick() - start) < 50U)) {}

    if (busy == 0U) {
        MCP2515_WriteRegister(MCP_TXB0SIDH, (uint8_t)(msg->id >> 3));
        MCP2515_WriteRegister(MCP_TXB0SIDH + 1, (uint8_t)((msg->id << 5) & 0xE0));
        MCP2515_WriteRegister(MCP_TXB0SIDH + 4, msg->dlc);
        for (uint8_t i = 0; i < msg->dlc; i++) {
            MCP2515_WriteRegister((uint8_t)(MCP_TXB0SIDH + 5 + i), msg->data[i]);
        }

        CS_Low();
        uint8_t rts_cmd = INST_RTS_TXB0;
        HAL_SPI_Transmit(&hspi2, &rts_cmd, 1, 100);
        CS_High();
        sent = 1U;
    }

#if MCP2515_DEBUG
    HAL_Delay(2);
    uint8_t txctrl = MCP2515_ReadRegister(MCP_TXB0CTRL);
    uint8_t eflg   = MCP2515_ReadRegister(MCP_EFLG);
    uint8_t tec    = MCP2515_ReadRegister(MCP_TEC);
    char dbg[80];
    int dlen = snprintf(dbg, sizeof(dbg), "TX id=0x%03lX TXB0CTRL=0x%02X EFLG=0x%02X TEC=%u\r\n",
                        (unsigned long)msg->id, txctrl, eflg, tec);
    HAL_UART_Transmit(&huart2, (uint8_t*)dbg, (uint16_t)dlen, 100);
#endif

    Spi_Unlock();
    return sent;
}

uint8_t MCP2515_Receive(CAN_MSG *msg) {
    uint8_t got = 0U;

    if (Spi_Lock() == 0U) {
        return 0U;
    }

    uint8_t status = MCP2515_ReadStatus();
    uint8_t instr = 0U;
    if ((status & STATUS_RX0IF) != 0U) {
        instr = INST_READ_RXB0;
    } else if ((status & STATUS_RX1IF) != 0U) {
        instr = INST_READ_RXB1;
    }

    if (instr != 0U) {
        /* instruction + SIDH SIDL EID8 EID0 DLC D0..D7 */
        uint8_t tx[14] = {instr};
        uint8_t rx[14] = {0};

        CS_Low();
        HAL_SPI_TransmitReceive(&hspi2, tx, rx, sizeof(tx), 10);
        CS_High();

        uint8_t dlc = rx[5] & 0x0F;
        if (dlc > CAN_MAX_DLC) {
            dlc = CAN_MAX_DLC;
        }
        if ((rx[2] & SIDL_IDE) != 0U) {
            msg->id = 0xFFFFFFFFUL;   /* extended frame: not used by this node */
        } else {
            msg->id = ((uint32_t)rx[1] << 3) | ((uint32_t)rx[2] >> 5);
        }
        msg->dlc = dlc;
        for (uint8_t i = 0; i < CAN_MAX_DLC; i++) {
            msg->data[i] = (i < dlc) ? rx[6 + i] : 0U;
        }
        got = 1U;
    }

    Spi_Unlock();
    return got;
}
