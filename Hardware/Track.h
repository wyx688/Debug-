/*
 * 模块说明：Track.h
 * 主要职责：该文件声明本模块的公共接口、类型与配置。
 * 维护提示：新增功能时先补充声明，再在同名实现文件中完成定义。
 */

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

typedef enum
{
    TRACK_STATE_UNKNOWN = 0,
    TRACK_STATE_CENTER,
    TRACK_STATE_TURN_LEFT,
    TRACK_STATE_TURN_RIGHT,
    TRACK_STATE_CROSSROAD,
    TRACK_STATE_LOST
} Track_State_t;

void Track_Init(void);
uint16_t Track_ReadBoth(void);    /* [8:5] 后四路，[4:0] 前五路，1 代表黑线 */
uint8_t Track_ReadMask(void);    /* 保留原前排接口 */
Track_SensorFrame_t Track_ReadSensors(void);
Track_State_t Track_GetState(void);

#endif
