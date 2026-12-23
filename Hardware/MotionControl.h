#ifndef MOTION_CONTROL_H
#define MOTION_CONTROL_H

#include "stm32f10x.h"
#include "TrackImu.h"

typedef struct {
    int16_t targetSpeedMmPerSec, speedMmPerSec;
    int16_t targetYawDegreesPerSec, yawDegreesPerSec;
    int16_t forwardAccelMmPerSec2;
    int16_t leftPwm, rightPwm;
    uint8_t imuReady, accelReady, encoderReady;
} MotionControlState;

void MotionControl_Begin(uint32_t now);
void MotionControl_Stop(void);
void MotionControl_SetCommand(int16_t left, int16_t right);
/* Call after a normal main-line command: probes own the differential. */
void MotionControl_UseSensorGuidance(void);
void MotionControl_Poll(uint32_t now);
MotionControlState MotionControl_GetState(void);
void MotionControl_WheelDeltas(int16_t leftTicks, int16_t rightTicks, int *left, int *right);

#endif
