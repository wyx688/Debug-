#ifndef RADIO_DRIVE_H
#define RADIO_DRIVE_H
#include "Bluetooth.h"
#include "Pilot.h"

/* K3 下独立的按住行驶模式，不发起 K1 的自动巡线状态机。
 * 保留 v1 低四位；高四位依次表示遥控、正在纠偏、倒车、可起步。 */
#define RC_MODE    0x80U
#define RC_ASSIST  0x40U
#define RC_REVERSE 0x20U
#define RC_READY   0x10U
#define RC_LEASE_MS 250U

void RadioDrive_Enter(uint32_t now);
void RadioDrive_Exit(void);
void RadioDrive_Tick1ms(void);
void RadioDrive_Poll(uint32_t now, Bluetooth_Command cmd, const Bluetooth_Input *input);
void RadioDrive_Published(uint16_t seq, uint32_t now, uint8_t flags);
const Report *RadioDrive_Report(void);
uint8_t RadioDrive_Flags(uint32_t now);
uint8_t RadioDrive_Tag(void);
#endif
