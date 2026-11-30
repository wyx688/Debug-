/*
 * 模块说明：Car_Control.c
 * 主要职责：该文件实现本模块的核心逻辑与对外函数�?
 * 维护提示：修改行为逻辑时优先在该实现文件内保持接口语义一致�?
 */

#include "Car_Control.h"

/*
 * Car_Control.c 现在只保留公共状态仓�?
 * - 初始化默认状�?
 * - 提供全局状态指�?
 * 不再负责模式切换、命令分发和总调度�?
 */
static Car_ControlState_t g_CarState;

/* 函数说明：完�?Car_Control_Init 相关模块的初始化配置�?*/
void Car_Control_Init(void)
{
    g_CarState.Mode = CAR_MODE_IDLE;
    g_CarState.SelectedMode = CAR_MODE_MANUAL;
    g_CarState.ModeConfirmed = 0U;
    g_CarState.TrackState = TRACK_STATE_UNKNOWN;
    g_CarState.BtCommand = BT_CMD_NONE;
    g_CarState.Mpu6050.Online = 0U;
    g_CarState.MpuAttitude.Online = 0U;
    g_CarState.AttitudeAssist.YawRate = 0.0f;
    g_CarState.AttitudeAssist.YawAngle = 0.0f;
    g_CarState.AttitudeAssist.RollAngle = 0.0f;
    g_CarState.AttitudeAssist.PitchAngle = 0.0f;
    g_CarState.AttitudeAssist.TurnCorrection = 0;
    g_CarState.AttitudeAssist.StabilitySuppressed = 0U;
    g_CarState.AttitudeAssist.Stage = ATT_STAGE_STOP_BRAKE;
    g_CarState.Encoder.LeftDelta = 0;
    g_CarState.Encoder.RightDelta = 0;
    g_CarState.Encoder.LeftTotal = 0;
    g_CarState.Encoder.RightTotal = 0;
    g_CarState.SpeedLoop.LeftSpeed = 0;
    g_CarState.SpeedLoop.RightSpeed = 0;
    g_CarState.SpeedLoop.LeftTarget = 0;
    g_CarState.SpeedLoop.RightTarget = 0;
    g_CarState.SpeedLoop.BalanceCorrection = 0;
    g_CarState.Manual.DriveSpeed = 0;
    g_CarState.Manual.DirectLeftSpeed = 0;
    g_CarState.Manual.DirectRightSpeed = 0;
    g_CarState.Track.ErrorLast = 0;
    g_CarState.Track.ErrorIntegral = 0;
    g_CarState.Track.LastDirection = 1;
    g_CarState.Track.LostRecoverCounter = 0U;
    g_CarState.MenuActive = 1U;
}

Car_ControlState_t *Car_Control_GetStatePtr(void)
{
    return &g_CarState;
}
