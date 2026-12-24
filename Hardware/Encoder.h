/*
 * 模块说明：Encoder.h
 * 主要职责：该文件声明本模块的公共接口、类型与配置。
 * 维护提示：新增功能时先补充声明，再在同名实现文件中完成定义。
 */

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
void Encoder_LeftA_IRQHandler(void);
void Encoder_RightB_IRQHandler(void);
Encoder_Sample_t Encoder_GetSampleAndClear(void);
/* Atomic totals snapshot without consuming route-control increments. */
Encoder_Sample_t Encoder_GetTotals(void);
#endif
