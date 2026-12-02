/*
 * 模块说明：SerialPorts.h
 * 主要职责：该文件声明本模块的公共接口、类型与配置。
 * 维护提示：新增功能时先补充声明，再在同名实现文件中完成定义。
 */

#ifndef __SERIAL_PORTS_H
#define __SERIAL_PORTS_H

#include "stm32f10x.h"
#include <stdint.h>

void SerialPorts_Init(void);

void SerialPorts_HandleUsart3Irq(void);

uint32_t SerialPorts_GetTickMs(void);
void SerialPorts_Tick1ms(void);

#endif
