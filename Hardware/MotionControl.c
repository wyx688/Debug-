#include "MotionControl.h"
#include "Motor.h"
#include "Encoder.h"
#include "TrackSettings.h"
#include "TrackProfile.h"
#include "ChassisConfig.h"
#include <math.h>
#include <stdlib.h>
#include <string.h>

/* Initial feedforward model. Tune against measured speed on the actual chassis. */
#define MOTION_MM_PER_TICK    CHASSIS_MM_PER_TICK
#define SPEED_PER_PWM         0.95f
#define MOTION_WHEEL_SPACING_MM CHASSIS_WHEEL_SPACING_MM
#define DEGREES_PER_RADIAN    57.2957795f
#define CONTROL_PERIOD_MS      6U
#define MOTION_MAX_GAP_MS    100U
#define IMU_MAX_AGE_MS        36U
#define SPEED_KP              0.65f
#define SPEED_KI              1.2f
#define ACCEL_KP              0.012f
#define YAW_ANGLE_KP          3.0f
#define YAW_RATE_KP           0.25f
#define YAW_RATE_KI           0.6f

static struct {
    MotionControlState state;
    int16_t commandLeft, commandRight;
    int8_t leftSign, rightSign;
    int32_t leftCalibration, rightCalibration;
    Encoder_Sample_t previousEncoder;
    uint32_t at;
    uint32_t centeredSince;
    float speed, yawRate, yawAngle, yawTarget;
    float speedIntegral, yawIntegral, previousTargetSpeed, previousTargetYaw;
    float targetSpeed;
    float yawRateKp, turnStrength;
    int32_t lastImuAngle;
    uint8_t active, haveEncoder, haveImu, continuity, sensorGuidance;
} motion;

static float limit(float value, float low, float high)
{
    if (value < low) return low;
    if (value > high) return high;
    return value;
}

static int16_t pwmValue(float value)
{
    return (int16_t)limit(value, -1000.0f, 1000.0f);
}

void MotionControl_Stop(void)
{
    memset(&motion, 0, sizeof(motion));
    Motor_Stop();
}

void MotionControl_Begin(uint32_t now)
{
    MotionControl_Stop();
    if (TrackProfile_Current() == TRACK_PROFILE_STABLE) return;
    motion.at = now;
    motion.previousEncoder = Encoder_GetTotals();
    motion.yawRateKp = YAW_RATE_KP * TrackProfile_Parameters()->kd100 / 200.0f;
    motion.turnStrength = TrackProfile_Parameters()->turnStrength * 0.01f;
    motion.active = 1U;
}

void MotionControl_SetCommand(int16_t left, int16_t right)
{
    if (!motion.active) return;
    motion.sensorGuidance = 0U;
    motion.commandLeft = pwmValue(left);
    motion.commandRight = pwmValue(right);
    if (!left && !right) {
        motion.speedIntegral = motion.yawIntegral = 0.0f;
        motion.yawTarget = motion.yawAngle;
        motion.state.leftPwm = motion.state.rightPwm = 0;
        Motor_Stop();
    }
}

void MotionControl_UseSensorGuidance(void)
{
    motion.sensorGuidance = 1U;
}

static void encoderSigns(int32_t left, int32_t right)
{
    /* Observe the existing positive-forward command before assigning encoder signs. */
    if ((motion.leftSign && motion.rightSign) ||
        motion.commandLeft <= 0 || motion.commandRight <= 0 ||
        abs(motion.commandLeft - motion.commandRight) > 80) return;
    motion.leftCalibration += left;
    motion.rightCalibration += right;
    if (!motion.leftSign && abs(motion.leftCalibration) >= 8)
        motion.leftSign = motion.leftCalibration > 0 ? 1 : -1;
    if (!motion.rightSign && abs(motion.rightCalibration) >= 8)
        motion.rightSign = motion.rightCalibration > 0 ? 1 : -1;
}

void MotionControl_Poll(uint32_t now)
{
    Encoder_Sample_t encoder;
    TrackImuSample imu;
    uint32_t elapsed = now - motion.at;
    int32_t leftTicks, rightTicks;
    float dt, leftSpeed, rightSpeed, targetSpeed, targetYaw, speedError;
    float requestedAccel, speedIntegral, common, differential, available;
    float yawError, yawRateError, yawIntegral, yawCorrection;
    float base, turn, measuredYaw;
    uint8_t imuReady, freshFrame, stoppingYaw;
    if (TrackProfile_Current() == TRACK_PROFILE_STABLE || !motion.active || elapsed < CONTROL_PERIOD_MS) return;
    encoder = Encoder_GetTotals();
    leftTicks = encoder.LeftTotal - motion.previousEncoder.LeftTotal;
    rightTicks = encoder.RightTotal - motion.previousEncoder.RightTotal;
    motion.previousEncoder = encoder;
    motion.at = now;
    if (elapsed > MOTION_MAX_GAP_MS) {
        motion.speedIntegral = motion.yawIntegral = 0;
        motion.haveEncoder = motion.haveImu = 0;
        motion.state.encoderReady = 0;
        Motor_Stop();
        return;
    }
    dt = elapsed * 0.001f;
    encoderSigns(leftTicks, rightTicks);
    motion.state.encoderReady = motion.leftSign && motion.rightSign;
    leftSpeed = motion.leftSign * leftTicks * MOTION_MM_PER_TICK / dt;
    rightSpeed = motion.rightSign * rightTicks * MOTION_MM_PER_TICK / dt;
    measuredYaw = (rightSpeed - leftSpeed) * DEGREES_PER_RADIAN / MOTION_WHEEL_SPACING_MM;
    if (!motion.haveEncoder) {
        motion.speed = (leftSpeed + rightSpeed) * 0.5f;
        motion.haveEncoder = motion.state.encoderReady;
    } else {
        float weight = dt / (0.024f + dt);
        motion.speed += weight * ((leftSpeed + rightSpeed) * 0.5f - motion.speed);
    }
    imu = TrackImu_GetSample();
    imuReady = imu.valid && now - imu.at <= IMU_MAX_AGE_MS;
    freshFrame = imuReady && motion.haveImu && imu.continuity == motion.continuity;
    if (imuReady) {
        if (freshFrame) {
            int32_t delta = imu.angleMilliDegrees - motion.lastImuAngle;
            motion.yawAngle += delta * 0.001f;
        } else {
            motion.yawTarget = motion.yawAngle;
            motion.yawIntegral = 0;
        }
    } else {
        motion.yawAngle += measuredYaw * dt;
        if (motion.haveImu) {
            motion.yawTarget = motion.yawAngle;
            motion.yawIntegral = 0;
        }
    }
    motion.haveImu = imuReady;
    motion.continuity = imu.continuity;
    motion.lastImuAngle = imu.angleMilliDegrees;
    motion.yawRate = imuReady ? imu.yawMilliDegreesPerSec * 0.001f : measuredYaw;
    motion.state.imuReady = imuReady;

    /* A straight acceleration establishes the horizontal forward axis after static calibration. */
    TrackImu_ObserveMotion(now, motion.speed, motion.yawRate,
                          motion.state.encoderReady && motion.commandLeft > 0 &&
                          motion.commandRight > 0 && abs(motion.commandLeft - motion.commandRight) <= 50);
    imu = TrackImu_GetSample();
    motion.state.accelReady = imuReady && imu.accelValid;
    motion.state.forwardAccelMmPerSec2 = motion.state.accelReady ?
        (int16_t)limit(imu.forwardAccelMmPerSec2, -15000, 15000) : 0;

    base = (motion.commandLeft + motion.commandRight) * 0.5f;
    turn = limit((motion.commandRight - motion.commandLeft) * 0.5f * motion.turnStrength,
                 -470.0f, 470.0f);
    targetSpeed = base * SPEED_PER_PWM;
    targetYaw = limit(2.0f * turn * SPEED_PER_PWM * DEGREES_PER_RADIAN / MOTION_WHEEL_SPACING_MM,
                      -360.0f, 360.0f);
    if (targetYaw * motion.previousTargetYaw < 0.0f ||
        (fabsf(targetYaw) < 1.0f && fabsf(motion.previousTargetYaw) >= 1.0f)) {
        motion.yawTarget = motion.yawAngle;
        motion.yawIntegral = 0.0f;
    }
    motion.previousTargetYaw = targetYaw;
    /* Shape speed changes before feedforward and PI to avoid sensor-triggered surges. */
    motion.targetSpeed += limit(targetSpeed - motion.targetSpeed,
                                -(fabsf(targetYaw) > 120.0f ? 3500.0f : 2000.0f) * dt,
                                1200.0f * dt);
    targetSpeed = motion.targetSpeed;
    base = targetSpeed / SPEED_PER_PWM;
    stoppingYaw = fabsf(targetYaw) < 1.0f &&
                  (!motion.centeredSince || fabsf(motion.yawRate) >= 8.0f ||
                   now - motion.centeredSince < 60U);
    if (fabsf(targetYaw) >= 1.0f || fabsf(motion.yawRate) >= 8.0f)
        motion.centeredSince = 0;
    else if (!motion.centeredSince)
        motion.centeredSince = now;
    if (stoppingYaw) {
        motion.yawTarget = motion.yawAngle;
    }
    motion.state.targetSpeedMmPerSec = (int16_t)targetSpeed;
    motion.state.speedMmPerSec = (int16_t)limit(motion.speed, -32767, 32767);
    motion.state.targetYawDegreesPerSec = (int16_t)targetYaw;
    motion.state.yawDegreesPerSec = (int16_t)limit(motion.yawRate, -32767, 32767);
    if (!motion.commandLeft && !motion.commandRight) {
        motion.speedIntegral = motion.yawIntegral = 0;
        motion.yawTarget = motion.yawAngle;
        motion.previousTargetSpeed = 0;
        motion.targetSpeed = 0;
        motion.state.leftPwm = motion.state.rightPwm = 0;
        Motor_Stop();
        return;
    }
    if (!motion.state.encoderReady) {
        /* Small forward feedforward is enough to identify encoder and acceleration directions. */
        motion.state.leftPwm = pwmValue(limit(motion.commandLeft, -280, 280));
        motion.state.rightPwm = pwmValue(limit(motion.commandRight, -280, 280));
        Motor_SetSpeed(motion.state.leftPwm, motion.state.rightPwm);
        return;
    }

    speedError = targetSpeed - motion.speed;
    speedIntegral = limit(motion.speedIntegral + SPEED_KI * speedError * dt, -220, 220);
    requestedAccel = limit((targetSpeed - motion.previousTargetSpeed) / dt + 3.0f * speedError,
                           -2000, 2000);
    motion.previousTargetSpeed = targetSpeed;
    common = base + SPEED_KP * speedError + speedIntegral;
    if (motion.state.accelReady)
        common += limit(ACCEL_KP * (requestedAccel - imu.forwardAccelMmPerSec2), -50, 50);
    /* A speed command does not acquire a reverse direction through integral action. */
    if (base > 0) common = limit(common, 0, 1000);
    else if (base < 0) common = limit(common, -1000, 0);
    else common = limit(common, -120, 120);

    if (motion.sensorGuidance) {
        /* No heading hold, yaw braking or old integral against live probes. */
        motion.yawTarget = motion.yawAngle;
        motion.yawIntegral = yawIntegral = 0.0f;
        differential = turn;
    } else {
        motion.yawTarget += targetYaw * dt;
        yawError = limit(motion.yawTarget - motion.yawAngle, -25, 25);
        motion.yawTarget = motion.yawAngle + yawError;
        yawRateError = targetYaw + YAW_ANGLE_KP * yawError - motion.yawRate;
        yawIntegral = limit(motion.yawIntegral + YAW_RATE_KI * yawRateError * dt, -100, 100);
        yawCorrection = motion.yawRateKp * yawRateError + yawIntegral;
        if (stoppingYaw) yawCorrection -= limit(motion.yawRate * 1.6f, -220, 220);
        differential = limit(turn + yawCorrection, -650, 650);
        if (!((differential >= 650 && yawRateError > 0) || (differential <= -650 && yawRateError < 0)))
            motion.yawIntegral = yawIntegral;
    }
    available = 1000.0f - fabsf(differential);
    if (!((common >= available && speedError > 0) || (common <= -available && speedError < 0)))
        motion.speedIntegral = speedIntegral;
    /* Reserve differential authority for turning when the speed loop saturates. */
    common = limit(common, -available, available);
    motion.state.leftPwm = pwmValue(common - differential);
    motion.state.rightPwm = pwmValue(common + differential);
    Motor_SetSpeed(motion.state.leftPwm, motion.state.rightPwm);
}

MotionControlState MotionControl_GetState(void)
{
    return motion.state;
}

void MotionControl_WheelDeltas(int16_t leftTicks, int16_t rightTicks, int *left, int *right)
{
    *left = motion.leftSign ? motion.leftSign * leftTicks : abs(leftTicks);
    *right = motion.rightSign ? motion.rightSign * rightTicks : abs(rightTicks);
}
