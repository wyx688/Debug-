#ifndef __ENCODER_H
#define __ENCODER_H

#include "stm32f10x.h"
#include "App_Config.h"

typedef struct
{
    int16_t LeftCount;
    int16_t RightCount;
} Encoder_Count_t;

typedef struct
{
    int16_t LeftDelta;
    int16_t RightDelta;
    int32_t LeftTotal;
    int32_t RightTotal;
} Encoder_Sample_t;

void Encoder_Init(void);
Encoder_Count_t Encoder_GetCount(void);
void Encoder_Clear(void);
void Encoder_LeftB_IRQHandler(void);
void Encoder_RightB_IRQHandler(void);
Encoder_Sample_t Encoder_GetSampleAndClear(void);
#endif
