/*
 * 模块说明：MPU6050.h
 * 主要职责：该文件声明本模块的公共接口、类型与配置。
 * 维护提示：新增功能时先补充声明，再在同名实现文件中完成定义。
 */

#ifndef __MPU6050_H
#define __MPU6050_H

#include "stm32f10x.h"
#include <stdint.h>

uint8_t MPU6050_Init(void);
void MPU6050_GetGyroscope(int16_t *pbuf);
void MPU6050_GetAccelerometer(int16_t *pbuf);

#endif
