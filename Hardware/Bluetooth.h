#ifndef CAR_BLUETOOTH_H
#define CAR_BLUETOOTH_H

#include <stdint.h>

/* 经典蓝牙 SPP。只有车上的 K3 可以使能遥控，串口不能切换工作模式。
 * 每帧是 '~' + 8 字节对应的 16 个十六进制字符 + LF。
 * 0: A 首次按下 / H 续控，1: 手势编号，2..3: 最近遥测序号，
 * 4: 右正左负，5: 前正后负，6..7: CRC16。多字节为小端。 */
/* 新协议固定 10 字节。'|' 为起点，随后每个字节最高位恒为 1。
 * 普通松手用 !，急停沿用 x。松手允许下一次按下接管，急停清除所有凭据。 */
typedef enum { BT_NONE, BT_STOP, BT_START, BT_HOLD, BT_PRESS, BT_DRAG, BT_LIFT } Bluetooth_Command;
typedef struct {
    uint32_t received;
    uint16_t echo;
    uint8_t id;
    int8_t x, y;
} Bluetooth_Input;

void Bluetooth_Init(void);
uint8_t Bluetooth_ParseByte(uint8_t data);
Bluetooth_Command Bluetooth_Read(uint32_t now, Bluetooth_Input *out);
uint16_t Bluetooth_Crc16(const uint8_t *data, uint16_t n);
uint8_t Bluetooth_StopPending(void);
#endif
