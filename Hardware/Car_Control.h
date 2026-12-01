/*
 * 模块说明：Car_Control.h
 * 主要职责：该文件声明本模块的公共接口、类型与配置。
 * 维护提示：新增功能时先补充声明，再在同名实现文件中完成定义。
 */

#ifndef __CAR_CONTROL_H
#define __CAR_CONTROL_H

#include "stm32f10x.h"
#include "Bluetooth.h"
#include "Track.h"
#include "y_mpu6050.h"
#include "Encoder.h"

/*
 * 小车顶层工作模式定义。
 * IDLE        : 空闲/待机，通常用于上电后未确认工作模式的阶段。
 * TRACK       : 普通循迹模式，仅根据五路巡线传感器控制。
 * OBSTACLE   : 自动避障模式，仅使用舵机超声波避障，不依赖循迹线。
 */
typedef enum
{
    CAR_MODE_IDLE = 0,
    CAR_MODE_MANUAL,
    CAR_MODE_TRACK,
    CAR_MODE_OBSTACLE,
} Car_Mode_t;

/*
 * 姿态辅助阶段标志。
 * 该字段用于给上层逻辑表达当前姿态控制/稳定性处理所处的阶段，
 * 便于不同模式共享“停车制动 / 直行保持 / 转向放宽”这类状态语义。
 */
typedef enum
{
    ATT_STAGE_STOP_BRAKE = 0,
    ATT_STAGE_STRAIGHT_HOLD,
    ATT_STAGE_TURN_RELAX
} Car_AttitudeStage_t;

/* 姿态辅助状态：保存 yaw/roll/pitch 及稳定性抑制相关结果。 */
typedef struct
{
    float YawRate;
    float YawAngle;
    float RollAngle;
    float PitchAngle;
    int16_t TurnCorrection;
    uint8_t StabilitySuppressed;
    Car_AttitudeStage_t Stage;
} Car_AttitudeAssist_t;

/* 速度闭环状态：用于记录当前测速值、目标值和左右平衡修正量。 */
typedef struct
{
    int16_t LeftSpeed;
    int16_t RightSpeed;
    int16_t LeftTarget;
    int16_t RightTarget;
    int16_t BalanceCorrection;
} Car_SpeedLoopState_t;

/* 手动模式运行参数：当前只保留一个直驱速度量。 */
typedef struct
{
    int16_t DriveSpeed;
    int16_t DirectLeftSpeed;
    int16_t DirectRightSpeed;
} Car_ManualModeState_t;

/* 巡线模式内部运行参数：用于 PID 与丢线恢复。 */
typedef struct
{
    int16_t ErrorLast;
    int16_t ErrorIntegral;
    int8_t LastDirection;
    uint8_t LostRecoverCounter;
} Car_TrackModeState_t;

/*
 * 小车总状态仓。
 * 这个结构体由主循环、各模式控制器、各传感器驱动共同读写，
 * 作为整车运行时的统一状态中心。
 */
typedef struct
{
    Car_Mode_t Mode;                         /* 当前已经生效的工作模式 */
    Car_Mode_t SelectedMode;                 /* 菜单中当前选中的模式 */
    uint8_t ModeConfirmed;                   /* 菜单选择是否已经确认 */
    Track_State_t TrackState;                /* 当前巡线状态解码结果 */
    Bluetooth_Command_t BtCommand;           /* 最近一次蓝牙命令 */
    MPU6050_Data_t Mpu6050;                  /* MPU6050 原始采样数据 */
    MPU6050_Attitude_t MpuAttitude;          /* MPU6050 解算后的姿态数据 */
    Car_AttitudeAssist_t AttitudeAssist;     /* 姿态辅助状态 */
    Encoder_Sample_t Encoder;                /* 编码器测速/累计结果 */
    Car_SpeedLoopState_t SpeedLoop;          /* 左右轮速度闭环状态 */
    Car_ManualModeState_t Manual;            /* 手动模式状态 */
    Car_TrackModeState_t Track;              /* 巡线模式状态 */
    uint8_t MenuActive;                      /* 是否停留在 OLED 模式菜单页 */
} Car_ControlState_t;

/* 初始化总状态仓为默认启动值。 */
void Car_Control_Init(void);

/* 获取全局总状态仓指针，供主循环和各模块直接访问。 */
Car_ControlState_t *Car_Control_GetStatePtr(void);

#endif
