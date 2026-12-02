#ifndef __BLUETOOTH_H
#define __BLUETOOTH_H

#include "stm32f10x.h"

typedef enum {
    BT_CMD_NONE = 0, BT_CMD_FORWARD, BT_CMD_BACKWARD, BT_CMD_LEFT, BT_CMD_RIGHT,
    BT_CMD_STOP, BT_CMD_TRACK_MODE, BT_CMD_OBSTACLE_TRACK_MODE, BT_CMD_MANUAL_MODE,
    BT_CMD_PING, BT_CMD_STATUS, BT_CMD_GET_A, BT_CMD_SET_A, BT_CMD_UNKNOWN
} Bluetooth_Command_t;

typedef struct {
    Bluetooth_Command_t command;
    int32_t value;
} Bluetooth_Message_t;

void Bluetooth_Init(void);
void Bluetooth_Task(void);
void Bluetooth_ParseByte(uint8_t data);
Bluetooth_Message_t Bluetooth_Take(void);

#endif
