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

typedef struct {
    uint32_t id;
    uint8_t dlc;
    uint8_t data[8];
} CAN_MSG;

uint8_t MCP2515_Init(void);
void MCP2515_Send(CAN_MSG *msg);



#endif /* INC_MCP2515_H_ */
