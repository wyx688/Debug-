/*
 * 模块说明：Manual_Control.c
 * 主要职责：该文件实现本模块的核心逻辑与对外函数。
 * 维护提示：修改行为逻辑时优先在该实现文件内保持接口语义一致。
 */

#include "Manual_Control.h"
#include "Encoder.h"
#include "Motor.h"

#define MANUAL_SPEED_LIMIT_MAX    999
#define MANUAL_SPEED_LIMIT_MIN    0
#define MANUAL_STRAIGHT_KP        4
#define MANUAL_STRAIGHT_KI        1
#define MANUAL_STRAIGHT_SCALE     2
#define MANUAL_STRAIGHT_LIMIT     70
#define MANUAL_STRAIGHT_INTEGRAL_LIMIT 160
#define MANUAL_YAW_KP             0.08f
#define MANUAL_YAW_RATE_KD        0.25f
#define MANUAL_YAW_LIMIT          35

static int16_t g_ManualStraightIntegral = 0;
static uint8_t g_ManualWasDifferentialTurn = 0U;

/* 函数说明：执行 Manual_Control_ClampSpeed 控制逻辑并输出控制量。 */
static int16_t Manual_Control_ClampSpeed(int16_t speed)
{
    if (speed > MANUAL_SPEED_LIMIT_MAX) return MANUAL_SPEED_LIMIT_MAX;
    if (speed < -MANUAL_SPEED_LIMIT_MAX) return -MANUAL_SPEED_LIMIT_MAX;
    return speed;
}

static int16_t Manual_Control_AbsS16(int16_t value)
{
    return (value < 0) ? (int16_t)(-value) : value;
}

static int16_t Manual_Control_ClampCorrection(int16_t correction)
{
    if (correction > MANUAL_STRAIGHT_LIMIT) return MANUAL_STRAIGHT_LIMIT;
    if (correction < -MANUAL_STRAIGHT_LIMIT) return -MANUAL_STRAIGHT_LIMIT;
    return correction;
}

static int16_t Manual_Control_ClampYawCorrection(int16_t correction)
{
    if (correction > MANUAL_YAW_LIMIT) return MANUAL_YAW_LIMIT;
    if (correction < -MANUAL_YAW_LIMIT) return -MANUAL_YAW_LIMIT;
    return correction;
}

static float Manual_Control_LimitYawError(float error)
{
    while (error > 180.0f) error -= 360.0f;
    while (error < -180.0f) error += 360.0f;
    return error;
}

static int16_t Manual_Control_ClampIntegral(int16_t integral)
{
    if (integral > MANUAL_STRAIGHT_INTEGRAL_LIMIT) return MANUAL_STRAIGHT_INTEGRAL_LIMIT;
    if (integral < -MANUAL_STRAIGHT_INTEGRAL_LIMIT) return -MANUAL_STRAIGHT_INTEGRAL_LIMIT;
    return integral;
}

/*
 * 手动模式 control：
 * 只处理手动模式下的直行速度保持，当前项目保留现有“左右目标相同”的控制方式。
 */
void Manual_Control_Run(Car_ControlState_t *state)
{
    int16_t left_speed;
    int16_t right_speed;
    int16_t correction;
    int16_t direction;
    int16_t left_delta;
    int16_t right_delta;
    int16_t speed_error;
    int16_t yaw_correction;
    float yaw_error;

    if (state == 0)
    {
        return;
    }

    if ((state->Manual.DirectLeftSpeed != 0) || (state->Manual.DirectRightSpeed != 0))
    {
        g_ManualWasDifferentialTurn = 1U;
        g_ManualStraightIntegral = 0;
        left_delta = Manual_Control_AbsS16(state->Encoder.LeftDelta);
        right_delta = Manual_Control_AbsS16(state->Encoder.RightDelta);
        left_speed = Manual_Control_ClampSpeed(state->Manual.DirectLeftSpeed);
        right_speed = Manual_Control_ClampSpeed(state->Manual.DirectRightSpeed);

        state->SpeedLoop.LeftSpeed = left_delta;
        state->SpeedLoop.RightSpeed = right_delta;
        state->SpeedLoop.LeftTarget = left_speed;
        state->SpeedLoop.RightTarget = right_speed;
        state->SpeedLoop.BalanceCorrection = (int16_t)(left_speed - right_speed);
        state->AttitudeAssist.TurnCorrection = 0;
        Motor_SetSpeed(left_speed, right_speed);
    }
    else if (state->Manual.DriveSpeed != 0)
    {
        /* Let the wheels coast for one 20 ms control cycle before leaving a pivot. */
        if (g_ManualWasDifferentialTurn != 0U)
        {
            g_ManualWasDifferentialTurn = 0U;
            g_ManualStraightIntegral = 0;
            state->SpeedLoop.LeftSpeed = 0;
            state->SpeedLoop.RightSpeed = 0;
            state->SpeedLoop.LeftTarget = 0;
            state->SpeedLoop.RightTarget = 0;
            state->SpeedLoop.BalanceCorrection = 0;
            state->AttitudeAssist.TurnCorrection = 0;
            Motor_Stop();
            return;
        }
        direction = (state->Manual.DriveSpeed > 0) ? 1 : -1;
        left_delta = Manual_Control_AbsS16(state->Encoder.LeftDelta);
        right_delta = Manual_Control_AbsS16(state->Encoder.RightDelta);
        /* Positive error means the right wheel is faster; increase left PWM and reduce right. */
        speed_error = (int16_t)(right_delta - left_delta);
        g_ManualStraightIntegral = (int16_t)(g_ManualStraightIntegral + speed_error);
        g_ManualStraightIntegral = Manual_Control_ClampIntegral(g_ManualStraightIntegral);
        correction = (int16_t)(((int32_t)MANUAL_STRAIGHT_KP * speed_error +
                                (int32_t)MANUAL_STRAIGHT_KI * g_ManualStraightIntegral) /
                               MANUAL_STRAIGHT_SCALE);

        yaw_correction = 0;
        if (state->MpuAttitude.Online != 0U)
        {
            yaw_error = Manual_Control_LimitYawError(state->MpuAttitude.YawDeg);
            yaw_correction = (int16_t)(MANUAL_YAW_KP * yaw_error + MANUAL_YAW_RATE_KD * state->MpuAttitude.YawRate_dps);
            yaw_correction = Manual_Control_ClampYawCorrection(yaw_correction);
        }

        correction = (int16_t)(correction + yaw_correction);
        correction = Manual_Control_ClampCorrection(correction);

        left_speed = Manual_Control_ClampSpeed((int16_t)(state->Manual.DriveSpeed + direction * correction));
        right_speed = Manual_Control_ClampSpeed((int16_t)(state->Manual.DriveSpeed - direction * correction));

        state->SpeedLoop.LeftSpeed = left_delta;
        state->SpeedLoop.RightSpeed = right_delta;
        state->SpeedLoop.LeftTarget = left_speed;
        state->SpeedLoop.RightTarget = right_speed;
        state->SpeedLoop.BalanceCorrection = correction;
        state->AttitudeAssist.TurnCorrection = yaw_correction;
        Motor_SetSpeed(left_speed, right_speed);
    }
    else
    {
        g_ManualWasDifferentialTurn = 0U;
        g_ManualStraightIntegral = 0;
        state->SpeedLoop.LeftSpeed = 0;
        state->SpeedLoop.RightSpeed = 0;
        state->SpeedLoop.LeftTarget = 0;
        state->SpeedLoop.RightTarget = 0;
        state->SpeedLoop.BalanceCorrection = 0;
        state->AttitudeAssist.TurnCorrection = 0;
        Motor_Stop();
    }
}
