#ifndef __SERVO_H
#define __SERVO_H

#include "stm32f10x.h"

void Servo_Init(void);
void Servo_SetAngle(int16_t angleDeg);
uint32_t Servo_GetTimeUs(void);

#endif
