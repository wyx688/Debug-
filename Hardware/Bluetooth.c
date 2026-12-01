/*
 * 模块说明：Bluetooth.c
 * 主要职责：解析蓝牙串口命令，并提供给主循环执行。
 */

#include "Bluetooth.h"
#include <string.h>

static volatile Bluetooth_Command_t g_BluetoothCommand = BT_CMD_NONE;
static char g_BtBuffer[32];
#define BT_FRAME_IDLE_LOOPS 2U
static volatile uint8_t g_BtIndex = 0U;
static volatile uint8_t g_BtIdleLoops = 0U;

static uint8_t Bluetooth_SetCommandByByte(uint8_t data)
{
    switch (data)
    {
        case 'f':
        case 'w':
        case '1':
            g_BluetoothCommand = BT_CMD_FORWARD;
            return 1;
        case 'b':
        case 's':
        case '2':
            g_BluetoothCommand = BT_CMD_BACKWARD;
            return 1;
        case 'l':
        case 'a':
        case '3':
            g_BluetoothCommand = BT_CMD_LEFT;
            return 1;
        case 'r':
        case 'd':
        case '4':
            g_BluetoothCommand = BT_CMD_RIGHT;
            return 1;
        case 'x':
        case '0':
            g_BluetoothCommand = BT_CMD_STOP;
            return 1;
        default:
            return 0;
    }
}

static void Bluetooth_DecodeCommand(const char *cmd)
{
    if (strcmp(cmd, "forward") == 0)
    {
        g_BluetoothCommand = BT_CMD_FORWARD;
    }
    else if (strcmp(cmd, "back") == 0 || strcmp(cmd, "backward") == 0)
    {
        g_BluetoothCommand = BT_CMD_BACKWARD;
    }
    else if (strcmp(cmd, "left") == 0)
    {
        g_BluetoothCommand = BT_CMD_LEFT;
    }
    else if (strcmp(cmd, "right") == 0)
    {
        g_BluetoothCommand = BT_CMD_RIGHT;
    }
    else if (strcmp(cmd, "stop") == 0)
    {
        g_BluetoothCommand = BT_CMD_STOP;
    }
    else if (strcmp(cmd, "track") == 0)
    {
        g_BluetoothCommand = BT_CMD_TRACK_MODE;
    }
    else if (strcmp(cmd, "avoid") == 0 || strcmp(cmd, "obstacle") == 0 ||
             strcmp(cmd, "avoidtrack") == 0)
    {
        g_BluetoothCommand = BT_CMD_OBSTACLE_TRACK_MODE;
    }
    else if (strcmp(cmd, "manual") == 0)
    {
        g_BluetoothCommand = BT_CMD_MANUAL_MODE;
    }
}

static void Bluetooth_ProcessFrame(const char *frame, uint8_t length)
{
    if (length == 1U && Bluetooth_SetCommandByByte((uint8_t)frame[0]) != 0U)
    {
        return;
    }

    Bluetooth_DecodeCommand(frame);
}

void Bluetooth_Init(void)
{
    g_BluetoothCommand = BT_CMD_NONE;
    g_BtIndex = 0;
    memset(g_BtBuffer, 0, sizeof(g_BtBuffer));
}

void Bluetooth_Task(void)
{
    char frame[sizeof(g_BtBuffer)];
    uint8_t frameLength = 0U;
    uint8_t i;

    __disable_irq();
    if (g_BtIndex == 0U)
    {
        g_BtIdleLoops = 0U;
    }
    else if (g_BtIdleLoops < BT_FRAME_IDLE_LOOPS)
    {
        g_BtIdleLoops++;
        if (g_BtIdleLoops >= BT_FRAME_IDLE_LOOPS)
        {
            frameLength = g_BtIndex;
            for (i = 0U; i < frameLength; i++)
            {
                frame[i] = g_BtBuffer[i];
            }
            frame[frameLength] = '\0';
            g_BtIndex = 0U;
            g_BtIdleLoops = 0U;
            memset(g_BtBuffer, 0, sizeof(g_BtBuffer));
        }
    }
    __enable_irq();

    if (frameLength > 0U)
    {
        Bluetooth_ProcessFrame(frame, frameLength);
    }
}

Bluetooth_Command_t Bluetooth_GetCommand(void)
{
    return g_BluetoothCommand;
}

void Bluetooth_ClearCommand(void)
{
    g_BluetoothCommand = BT_CMD_NONE;
}

uint8_t Bluetooth_ParseByte(uint8_t data)
{
    if (data >= 'A' && data <= 'Z')
    {
        data = (uint8_t)(data - 'A' + 'a');
    }

    if (data == '\r' || data == '\n')
    {
        uint8_t length = g_BtIndex;
        if (length > 0U)
        {
            g_BtBuffer[length] = '\0';
            Bluetooth_ProcessFrame(g_BtBuffer, length);
            g_BtIndex = 0U;
            g_BtIdleLoops = 0U;
            memset(g_BtBuffer, 0, sizeof(g_BtBuffer));
            return 1U;
        }
        return 0U;
    }

    if (g_BtIndex < sizeof(g_BtBuffer) - 1U)
    {
        g_BtBuffer[g_BtIndex++] = (char)data;
        g_BtIdleLoops = 0U;
    }
    else
    {
        g_BtIndex = 0U;
        g_BtIdleLoops = 0U;
        memset(g_BtBuffer, 0, sizeof(g_BtBuffer));
    }

    return 0U;
}
