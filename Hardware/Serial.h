#ifndef CAR_SERIAL_H
#define CAR_SERIAL_H
#include <stdint.h>

typedef enum { SERIAL_IDLE, SERIAL_CAR } Serial_Use_t;
void Serial_Select(Serial_Use_t use);
void Serial_Init(void);
void Serial_SendByte(uint8_t byte);
void Serial_SendString(const char *text);
#endif
