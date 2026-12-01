/*
 * 模块说明：Bluetooth.h
 * 主要职责：该文件声明本模块的公共接口、类型与配置。
 * 维护提示：新增功能时先补充声明，再在同名实现文件中完成定义。
 */

#ifndef __BLUETOOTH_H
#define __BLUETOOTH_H

#include "stm32f10x.h"

/* 蓝牙文本命令枚举：由串口接收到的字符串解码而来。 */
typedef enum
{
    BT_CMD_NONE = 0,
    BT_CMD_FORWARD,
    BT_CMD_BACKWARD,
    BT_CMD_LEFT,
    BT_CMD_RIGHT,
    BT_CMD_STOP,
    BT_CMD_TRACK_MODE,
    BT_CMD_OBSTACLE_TRACK_MODE,

    BT_CMD_MANUAL_MODE
} Bluetooth_Command_t;

/* 初始化蓝牙命令缓冲区与当前命令状态。 */
void Bluetooth_Init(void);

/* 蓝牙任务轮询入口，当前主要作为后续扩展保留。 */
void Bluetooth_Task(void);

/* 获取最近一次已经解码完成的蓝牙命令。 */
Bluetooth_Command_t Bluetooth_GetCommand(void);

/* 清除当前蓝牙命令，避免主循环重复执行。 */
void Bluetooth_ClearCommand(void);

/* 串口逐字节输入蓝牙文本命令，遇到换行时完成一次解码。 */
uint8_t Bluetooth_ParseByte(uint8_t data);

#endif
