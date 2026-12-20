/*
 * 模块说明：MPU_SoftI2C.h
 * 主要职责：该文件声明本模块的公共接口、类型与配置。
 * 维护提示：新增功能时先补充声明，再在同名实现文件中完成定义。
 */

#ifndef __MPU_SOFT_I2C_H
#define __MPU_SOFT_I2C_H

#include "stm32f10x.h"

void MPU_IIC_SelectPins(uint16_t scl, uint16_t sda);
void MPU_IIC_Init(void);
uint8_t MPU_IIC_Idle(void);
void MPU_IIC_Start(void);
void MPU_IIC_Stop(void);
void MPU_IIC_SendByte(uint8_t data);
uint8_t MPU_IIC_ReadByte(uint8_t ack);
uint8_t MPU_IIC_WaitAck(void);
void MPU_IIC_Ack(void);
void MPU_IIC_NAck(void);

#endif
