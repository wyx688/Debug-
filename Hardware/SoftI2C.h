#ifndef SOFT_I2C_H
#define SOFT_I2C_H
#include "stm32f10x.h"
#include "App_Config.h"

void IIC_Init(void);
void IIC_Start(void);
void IIC_Stop(void);
void IIC_Send_Byte(uint8_t value);
uint8_t IIC_Read_Byte(uint8_t ack);
uint8_t IIC_Wait_Ack(void);
void IIC_Ack(void);
void IIC_NAck(void);
#endif
