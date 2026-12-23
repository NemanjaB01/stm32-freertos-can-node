/*
 * mcp2515.h
 *
 *  Created on: Aug 15, 2026
 *      Author: nemanjabulatovic
 */

#ifndef INC_MCP2515_H_
#define INC_MCP2515_H_

#include "main.h"
#include "cmsis_os.h"
#include <stdio.h>

#include "can_protocol.h"

/* Set to 1 to print TXB0CTRL/EFLG/TEC after every transmitted frame.
 * Off by default: the UART print blocks the comm task for several
 * milliseconds per frame and dominates its measured execution time. */
#ifndef MCP2515_DEBUG
#define MCP2515_DEBUG 0
#endif

typedef CanFrame_t CAN_MSG;

uint8_t MCP2515_Init(void);
/* Returns 1 when the frame was handed to the controller. */
uint8_t MCP2515_Send(const CAN_MSG *msg);
/* Reads one pending standard frame from RXB0/RXB1. Returns 1 if a frame was read. */
uint8_t MCP2515_Receive(CAN_MSG *msg);

#endif /* INC_MCP2515_H_ */
