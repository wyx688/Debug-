#include "stm32f10x.h"                  // Device header
#ifndef __SERIAL_H
#define __SERIAL_H

#include <stdio.h>

typedef enum { SERIAL_IDLE, SERIAL_INFO, SERIAL_CAR } Serial_Use_t;
void Serial_Select(Serial_Use_t use);
void Serial_Init(void);
void Serial_SendByte(uint8_t Byte);
void Serial_SendArray(uint8_t *Array, uint16_t Length);
void Serial_SendString(char *String);
void Serial_SendNumber(uint32_t Number, uint8_t Length);
void Serial_Printf(char *format, ...);

uint8_t Serial_GetRxFlag(void);
uint8_t Serial_GetRxData(void);

#endif
