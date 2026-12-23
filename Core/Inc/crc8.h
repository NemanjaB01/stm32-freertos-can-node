/*
 * crc8.h
 *
 * CRC-8/SAE-J1850 (poly 0x1D, init 0xFF, xorout 0xFF), the CRC used by
 * AUTOSAR E2E profile 1. Check value for "123456789" is 0x4B.
 */
#ifndef INC_CRC8_H_
#define INC_CRC8_H_

#include <stddef.h>
#include <stdint.h>

uint8_t Crc8_Compute(const uint8_t data[], size_t len);

#endif /* INC_CRC8_H_ */
