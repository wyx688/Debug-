#ifndef CAR_SERIAL_H
#define CAR_SERIAL_H
#include <stdint.h>

typedef enum { SERIAL_IDLE, SERIAL_CAR } Serial_Use_t;
void Serial_Select(Serial_Use_t use);
void Serial_Init(void);
void Serial_SendByte(uint8_t byte);
void Serial_SendString(const char *text);

/*
 * 蓝牙遥测（USART3 TX 中断环形队列）。
 * 非阻塞：整帧有空位才入队，空间不足返回 0 并丢弃这一帧，不等待发送。
 * 仅主循环入队。蓝牙手控文字与遥测共用单个有序队列，均不阻塞控制循环。
 * JDY-31 SPP，9600 8N1，帧头 A5 5A 01 01 3B，末两字节为小端 CRC。
 */
#define SERIAL_TM_FRAME_BYTES          74U
#define SERIAL_TM_PERIOD_MS           200U
uint8_t Serial_TelemetryWrite(const uint8_t *data, uint16_t length);
#endif
