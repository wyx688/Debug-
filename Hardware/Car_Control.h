#ifndef CAR_CONTROL_H
#define CAR_CONTROL_H
#include "Encoder.h"
#include "y_mpu6050.h"
typedef struct
{
    float YawRate;
    float YawAngle;
    float RollAngle;
    float PitchAngle;
    int16_t TurnCorrection;
    uint8_t StabilitySuppressed;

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

typedef struct {
    Car_ManualModeState_t Manual;
    Car_SpeedLoopState_t SpeedLoop;
    Car_AttitudeAssist_t AttitudeAssist;
    Encoder_Sample_t Encoder;
    MPU6050_Attitude_t MpuAttitude;
} Car_ControlState_t;
#endif
