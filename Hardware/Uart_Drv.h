/*
 * 模块说明：Uart_Drv.h
 * 主要职责：该文件声明本模块的公共接口、类型与配置。
 * 维护提示：新增功能时先补充声明，再在同名实现文件中完成定义。
 */

#ifndef __UART_DRV_H
#define __UART_DRV_H

#include "stm32f10x.h"

void UART2_Bluetooth_Init(uint32_t baudrate);
void UART_BluetoothSendText(const char *text);
void UART_BluetoothHandleTxIrq(void);

#endif
