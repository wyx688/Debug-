#include <assert.h>
#include <math.h>
#include <stdio.h>
#include <string.h>
#include "../../Hardware/MotionControl.h"
#include "../../Hardware/Motor.h"
#include "../../Hardware/Encoder.h"
#include "../../Hardware/TrackSettings.h"
#include "../../Hardware/TrackProfile.h"

const TrackParameters *TrackSettings_Get(void)
{
    static const TrackParameters parameters = {280, 1, 235, 235, 230, 0, 200, 260, 2200, 36, 100};
    return &parameters;
}

static uint32_t hostNow;
static int16_t hostLeftPwm, hostRightPwm;
static double hostLeftSpeed, hostRightSpeed, hostLeftTotal, hostRightTotal;
static float hostVertical[3], hostForward[3];
static uint8_t hostBytes[14], hostReadIndex, hostBusOk = 1;
static int hostLeftSign = 1, hostRightSign = -1;

uint32_t CarBoard_Millis(void) { return hostNow; }
void Motor_Stop(void) { hostLeftPwm = hostRightPwm = 0; }
void Motor_SetSpeed(int16_t left, int16_t right)
{
    assert(left >= -1000 && left <= 1000 && right >= -1000 && right <= 1000);
    hostLeftPwm = left; hostRightPwm = right;
}
Encoder_Sample_t Encoder_GetTotals(void)
{
    Encoder_Sample_t encoder = {0};
    encoder.LeftTotal = hostLeftSign * (int32_t)lround(hostLeftTotal);
    encoder.RightTotal = hostRightSign * (int32_t)lround(hostRightTotal);
    return encoder;
}
void MPU_IIC_SelectPins(uint16_t scl, uint16_t sda) { (void)scl; (void)sda; }
uint8_t MPU_IIC_Idle(void) { return hostBusOk; }
void MPU_IIC_Start(void) { }
void MPU_IIC_Stop(void) { }
void MPU_IIC_SendByte(uint8_t value) { (void)value; }
uint8_t MPU_IIC_WaitAck(void) { return 0; }
uint8_t MPU_IIC_ReadByte(uint8_t ack)
{
    (void)ack;
    assert(hostReadIndex < sizeof(hostBytes));
    return hostBytes[hostReadIndex++];
}

#include "../../Hardware/TrackImu.c"
#include "../../Hardware/MotionControl.c"

static void calibrateMount(const float *vertical, const float *forward)
{
    unsigned sample, axis;
    int16_t accel[3], gyro[3] = {0};
    memset(&imu, 0, sizeof(imu));
    hostNow = 0;
    hostLeftPwm = hostRightPwm = 0;
    hostLeftSpeed = hostRightSpeed = hostLeftTotal = hostRightTotal = 0;
    hostBusOk = 1;
    for (axis = 0; axis < 3; ++axis) {
        hostVertical[axis] = vertical[axis];
        hostForward[axis] = forward[axis];
        accel[axis] = (int16_t)lround(vertical[axis] * ACCEL_LSB_PER_G);
    }
    for (sample = 0; sample < CALIBRATION_SAMPLES; ++sample) calibrate(accel, gyro);
    assert(imu.calibrated);
    assert(!imu.sample.accelValid);
    imu.address = 0x68;
    MotionControl_Begin(hostNow);
}
static void rawReading(float acceleration, float yawRate)
{
    unsigned axis;
    memset(hostBytes, 0, sizeof(hostBytes));
    hostReadIndex = 0;
    for (axis = 0; axis < 3; ++axis) {
        int16_t accel = (int16_t)lround((hostVertical[axis] +
                                       hostForward[axis] * acceleration / 9806.65f) * ACCEL_LSB_PER_G);
        int16_t gyro = (int16_t)lround(hostVertical[axis] * yawRate * GYRO_LSB_PER_DPS);
        hostBytes[axis*2] = (uint8_t)((uint16_t)accel >> 8);
        hostBytes[axis*2+1] = (uint8_t)accel;
        hostBytes[axis*2+8] = (uint8_t)((uint16_t)gyro >> 8);
        hostBytes[axis*2+9] = (uint8_t)gyro;
    }
}
static void step(double leftGain, double rightGain, int fresh)
{
    double oldSpeed = (hostLeftSpeed + hostRightSpeed) * 0.5;
    double dt = 0.012;
    double weight = 1.0 - exp(-dt / 0.08);
    float yawRate, acceleration;
    hostLeftSpeed += weight * (hostLeftPwm * leftGain - hostLeftSpeed);
    hostRightSpeed += weight * (hostRightPwm * rightGain - hostRightSpeed);
    hostLeftTotal += hostLeftSpeed * dt / (150.796 / 520.0);
    hostRightTotal += hostRightSpeed * dt / (150.796 / 520.0);
    acceleration = (float)(((hostLeftSpeed + hostRightSpeed) * 0.5 - oldSpeed) / dt);
    yawRate = (float)((hostRightSpeed - hostLeftSpeed) * DEGREES_PER_RADIAN / MOTION_WHEEL_SPACING_MM);
    hostNow += 12;
    rawReading(acceleration, yawRate);
    if (fresh) TrackImu_Poll(hostNow, 0);
    MotionControl_Poll(hostNow);
}

int main(void)
{
    const float mounts[][6] = {
        {0,0,1, 0,1,0}, {1,0,0, 0,-1,0}, {0,1,0, 0,0,-1},
        {0,0,-1, -1,0,0}, {0.6f,0,0.8f, 0,1,0}
    };
    unsigned mount, cycle;
    MotionControlState feedback;
    TrackProfile_Select(TRACK_PROFILE_SPEED_TEST);
    setbuf(stdout, NULL);
    for (mount = 0; mount < sizeof(mounts)/sizeof(mounts[0]); ++mount) {
        calibrateMount(mounts[mount], mounts[mount]+3);
        for (cycle = 1; cycle <= 20; ++cycle) {
            float speed = cycle * 8.0f;
            hostNow += 12;
            rawReading(650, 0);
            TrackImu_Poll(hostNow, 0);
            TrackImu_ObserveMotion(hostNow, speed, 0, 1);
        }
        assert(imu.forwardReady);
        for (cycle = 0; cycle < 20; ++cycle) {
            hostNow += 12; rawReading(1000, 30); TrackImu_Poll(hostNow, 0);
        }
        assert(abs(imu.sample.forwardAccelMmPerSec2 - 1000) < 30);
        assert(abs(imu.sample.yawMilliDegreesPerSec - 30000) < 20);
        for (cycle = 0; cycle < 24; ++cycle) {
            hostNow += 12; rawReading(-800, -40); TrackImu_Poll(hostNow, 0);
        }
        assert(abs(imu.sample.forwardAccelMmPerSec2 + 800) < 30);
        assert(abs(imu.sample.yawMilliDegreesPerSec + 40000) < 20);
    }
    puts("Five mounting orientations: gravity yaw mapping, forward-axis learning, acceleration sign and negative yaw passed");

    calibrateMount(mounts[1], mounts[1]+3);
    for (cycle = 1; cycle <= 40; ++cycle) {
        hostNow += 12; rawReading(1000, 30); TrackImu_Poll(hostNow, 0);
        TrackImu_ObserveMotion(hostNow, cycle * 8.0f, 30, 1);
    }
    assert(!imu.forwardReady && !imu.sample.accelValid);
    hostBusOk = 0;
    hostNow += 12; TrackImu_Poll(hostNow, 0);
    assert(!imu.sample.valid && !imu.sample.accelValid);
    hostBusOk = 1;
    hostNow += 12; rawReading(0, 0); TrackImu_Poll(hostNow, 0);
    assert(imu.sample.valid);
    puts("Turning cannot identify a false forward axis; I2C failure invalidates both feedback channels");

    calibrateMount(mounts[1], mounts[1]+3);
    MotionControl_SetCommand(300, 300);
    for (cycle = 0; cycle < 1000; ++cycle) step(0.70, 0.80, 1);
    feedback = MotionControl_GetState();
    printf("Speed target=%d actual=%d, yaw=%d, PWM=%d/%d, ay=%u\n", feedback.targetSpeedMmPerSec,
           feedback.speedMmPerSec, feedback.yawDegreesPerSec, feedback.leftPwm, feedback.rightPwm, feedback.accelReady);
    assert(feedback.encoderReady && feedback.imuReady);
    assert(abs(feedback.speedMmPerSec - feedback.targetSpeedMmPerSec) < 8);
    assert(abs(feedback.yawDegreesPerSec) < 3);
    assert(feedback.leftPwm > 300 && feedback.rightPwm > 300);
    puts("Encoder speed PI rejects reduced motor gain and yaw loop balances unequal wheels");

    MotionControl_SetCommand(150, 450);
    for (cycle = 0; cycle < 300; ++cycle) step(0.70, 0.80, 1);
    feedback = MotionControl_GetState();
    printf("Yaw target=%d actual=%d, PWM=%d/%d\n", feedback.targetYawDegreesPerSec,
           feedback.yawDegreesPerSec, feedback.leftPwm, feedback.rightPwm);
    assert(abs(feedback.targetYawDegreesPerSec - feedback.yawDegreesPerSec) < 8);
    assert(feedback.rightPwm > feedback.leftPwm);

    MotionControl_SetCommand(450, 150);
    for (cycle = 0; cycle < 300; ++cycle) step(0.70, 0.80, 1);
    feedback = MotionControl_GetState();
    printf("Negative yaw target=%d actual=%d, PWM=%d/%d angle error=%.2f integral=%.2f\n",
           feedback.targetYawDegreesPerSec, feedback.yawDegreesPerSec,
           feedback.leftPwm, feedback.rightPwm, motion.yawTarget-motion.yawAngle, motion.yawIntegral);
    assert(abs(feedback.targetYawDegreesPerSec - feedback.yawDegreesPerSec) < 8);
    assert(feedback.leftPwm > feedback.rightPwm);
    puts("Positive and negative yaw setpoints track with angle/rate feedback");

    MotionControl_SetCommand(-220, -220);
    for (cycle = 0; cycle < 700; ++cycle) step(0.70, 0.80, 1);
    feedback = MotionControl_GetState();
    assert(feedback.speedMmPerSec < 0);
    assert(abs(feedback.speedMmPerSec-feedback.targetSpeedMmPerSec)<10);
    puts("Signed encoder feedback also tracks a reverse speed command");

    MotionControl_SetCommand(300, 300);
    for (cycle = 0; cycle < 100; ++cycle) step(0.70, 0.80, 0);
    assert(!MotionControl_GetState().imuReady && !MotionControl_GetState().accelReady);
    assert(motion.yawIntegral <= 100 && motion.yawIntegral >= -100);
    for (cycle = 0; cycle < 500; ++cycle) step(0.70, 0.80, 1);
    assert(MotionControl_GetState().imuReady);
    printf("Recovered straight yaw=%d, heading error=%.2f integral=%.2f\n",
           MotionControl_GetState().yawDegreesPerSec, motion.yawTarget-motion.yawAngle, motion.yawIntegral);
    assert(abs(MotionControl_GetState().yawDegreesPerSec) < 4);
    puts("MPU interruption and continuity recovery passed");

    MotionControl_SetCommand(0,0);
    assert(hostLeftPwm == 0 && hostRightPwm == 0);
    step(0.70, 0.80, 1);
    assert(hostLeftPwm == 0 && hostRightPwm == 0);
    MotionControl_SetCommand(-1000,1000);
    for (cycle = 0; cycle < 20; ++cycle) step(0.70, 0.80, 1);
    MotionControl_Stop();
    MotionControl_SetCommand(1000,1000);
    for (cycle = 0; cycle < 20; ++cycle) step(0.70, 0.80, 1);
    assert(hostLeftPwm == 0 && hostRightPwm == 0);
    puts("Zero command and stopped controller never restart motors; pivot outputs stay bounded");

    MotionControl_Begin(hostNow);
    MotionControl_SetCommand(1000,1000);
    step(0.70,0.80,1);
    hostNow += 101;
    MotionControl_Poll(hostNow);
    assert(hostLeftPwm == 0 && hostRightPwm == 0);
    puts("Long scheduling gaps clear integrators and stop output");
    return 0;
}
