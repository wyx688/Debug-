/*
 * 模块说明：Bluetooth.c
 * 主要职责：解析蓝牙串口命令，并提供给主循环执行。
 */

#include "Bluetooth.h"
#include <string.h>

static volatile Bluetooth_Command_t g_BluetoothCommand = BT_CMD_NONE;
static volatile uint8_t g_DriveLevel;
static char g_BtBuffer[32];
static volatile uint8_t g_BtIndex;
static volatile uint8_t g_BtIdleLoops;
static volatile uint8_t g_BtOverflow;

#define BT_FRAME_IDLE_LOOPS 2U

static Bluetooth_Command_t Bluetooth_Direction(char code)
{
    switch (code)
    {
        case 'f': case 'w': case '1': return BT_CMD_FORWARD;
        case 'b': case 's': case '2': return BT_CMD_BACKWARD;
        case 'l': case 'a': case '3': return BT_CMD_LEFT;
        case 'r': case 'd': case '4': return BT_CMD_RIGHT;
        case 'q': return BT_CMD_FORWARD_LEFT;
        case 'e': return BT_CMD_FORWARD_RIGHT;
        case 'z': return BT_CMD_BACKWARD_LEFT;
        case 'c': return BT_CMD_BACKWARD_RIGHT;
        default: return BT_CMD_NONE;
    }
}

static void Bluetooth_ProcessFrame(void)
{
    Bluetooth_Command_t cmd = BT_CMD_NONE;
    uint8_t level = 0U;
    const char *frame = g_BtBuffer;

    if (g_BtOverflow || !g_BtIndex) return;
    g_BtBuffer[g_BtIndex] = '\0';
    if (g_BtIndex == 1U)
    {
        if (frame[0] == 'x' || frame[0] == '0') cmd = BT_CMD_STOP;
        else if (frame[0] == '?') cmd = BT_CMD_REMOTE_STATUS;
        else cmd = Bluetooth_Direction(frame[0]);
    }
    else if (g_BtIndex == 2U && frame[1] >= '1' && frame[1] <= '3')
    {
        cmd = Bluetooth_Direction(frame[0]);
        level = (uint8_t)(frame[1] - '0');
    }
    else if (strcmp(frame, "?s") == 0) cmd = BT_CMD_REMOTE_SENSORS;
    else if (strcmp(frame, "forward") == 0) cmd = BT_CMD_FORWARD;
    else if (strcmp(frame, "back") == 0 || strcmp(frame, "backward") == 0) cmd = BT_CMD_BACKWARD;
    else if (strcmp(frame, "left") == 0) cmd = BT_CMD_LEFT;
    else if (strcmp(frame, "right") == 0) cmd = BT_CMD_RIGHT;
    else if (strcmp(frame, "stop") == 0) cmd = BT_CMD_STOP;
    else if (strcmp(frame, "track") == 0) cmd = BT_CMD_TRACK_MODE;
    else if (strcmp(frame, "avoid") == 0 || strcmp(frame, "obstacle") == 0 ||
             strcmp(frame, "avoidtrack") == 0) cmd = BT_CMD_OBSTACLE_TRACK_MODE;
    else if (strcmp(frame, "manual") == 0) cmd = BT_CMD_MANUAL_MODE;

    if (cmd == BT_CMD_NONE || g_BluetoothCommand == BT_CMD_STOP) return;
    if ((cmd == BT_CMD_REMOTE_STATUS || cmd == BT_CMD_REMOTE_SENSORS) &&
        g_BluetoothCommand != BT_CMD_NONE) return;
    g_DriveLevel = level;
    g_BluetoothCommand = cmd;
}

static void Bluetooth_ResetFrame(void)
{
    g_BtIndex = 0U;
    g_BtIdleLoops = 0U;
    g_BtOverflow = 0U;
}

void Bluetooth_Init(void)
{
    Bluetooth_ClearCommand();
    Bluetooth_ResetFrame();
}

void Bluetooth_Task(void)
{
    uint32_t primask = __get_PRIMASK();
    __disable_irq();
    if ((g_BtIndex || g_BtOverflow) && ++g_BtIdleLoops >= BT_FRAME_IDLE_LOOPS)
    {
        Bluetooth_ProcessFrame();
        Bluetooth_ResetFrame();
    }
    __set_PRIMASK(primask);
}

Bluetooth_Command_t Bluetooth_GetCommand(void)
{
    return g_BluetoothCommand;
}

uint8_t Bluetooth_GetDriveLevel(void)
{
    return g_DriveLevel;
}

void Bluetooth_ClearCommand(void)
{
    g_BluetoothCommand = BT_CMD_NONE;
    g_DriveLevel = 0U;
}

uint8_t Bluetooth_ParseByte(uint8_t data)
{
    if (data == '\r' || data == '\n')
    {
        uint8_t hasFrame = g_BtIndex != 0U;
        Bluetooth_ProcessFrame();
        Bluetooth_ResetFrame();
        return hasFrame;
    }

    if (data >= 'A' && data <= 'Z') data = (uint8_t)(data - 'A' + 'a');
    g_BtIdleLoops = 0U;
    if (g_BtIndex < sizeof(g_BtBuffer) - 1U) g_BtBuffer[g_BtIndex++] = (char)data;
    else g_BtOverflow = 1U;
    return 0U;
}
