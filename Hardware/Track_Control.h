/*
 * 模块说明：Track_Control.h
 * 主要职责：该文件声明本模块的公共接口、类型与配置。
 * 维护提示：新增功能时先补充声明，再在同名实现文件中完成定义。
 */

#ifndef __TRACK_CONTROL_H
#define __TRACK_CONTROL_H

#include "Car_Control.h"
#include "TrackImu.h"

/*
 * 巡线模式主控制入口。
 * 该函数读取五路巡线传感器状态，更新巡线模式运行参数，
 * 并根据误差结果直接输出左右电机速度。
 */
typedef enum
{
    TRACK_ROUTE_FOLLOW,
    TRACK_ROUTE_JUNCTION,
    TRACK_ROUTE_EXITED,
    TRACK_ROUTE_FAILED,
    TRACK_ROUTE_NO_PULSE,
    TRACK_ROUTE_SPIN_LIMIT
} Track_RouteStatus_t;
void Track_Control_Run(Car_ControlState_t *state);
void Track_Control_SetImu(TrackImuSample sample);
/* A zero setting selects the standard fixed-course pace. */
void Track_Control_UseSpeedProfile(uint16_t setting);
/* Bits 4..0 run from far left to far right; a set bit means black. */
void Track_Control_Observe(Car_ControlState_t *state, uint32_t now, uint8_t bits);
void Track_Control_RunMask(Car_ControlState_t *state, uint32_t now, uint8_t bits);
Track_RouteStatus_t Track_Control_RouteStatus(void);
uint8_t Track_Control_OnMainLine(void);
/* H2.0: 1 while a corner/gap/junction decision sequence is in flight.
   Callers must not run blocking work (OLED refresh) while this is set. */
uint8_t Track_Control_Busy(void);
void Track_Control_ForwardDeltas(const Encoder_Sample_t *enc, int *left, int *right);

/* 巡线控制运行态复位：模式切换进入循迹前调用。 */
void Track_Control_Reset(Car_ControlState_t *state);

#endif
