#ifndef __TRACK_H
#define __TRACK_H

#include "stm32f10x.h"

typedef struct
{
    uint8_t Left;
    uint8_t MidLeft;
    uint8_t Center;
    uint8_t MidRight;
    uint8_t Right;
} Track_SensorFrame_t;

void Track_Init(void);
Track_SensorFrame_t Track_ReadSensors(void);

#endif
