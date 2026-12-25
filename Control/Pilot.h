#ifndef SENSOR_PILOT_H
#define SENSOR_PILOT_H
#include <stdint.h>
#include "LineConfig.h"
#include "TrackSettings.h"

typedef struct {
    float mmTick, track, lead, pitch;
    TrackParameters tune;
} Setup;

typedef struct {
    uint32_t ms;
    int16_t leftTicks, rightTicks;
    uint8_t bits, gyroValid, stop;
    float gyro;                 /* 车身右转为正，rad/s */
    uint8_t sawStripe;          /* 两次更新之间多次读到五路全黑 */
    int8_t shoulder;           /* 外侧相邻二点连续见黑的半毫秒数，右正左负 */
    int16_t offsetQ8;           /* 黑线相对中心的位置，256 为一个探头间距 */
    uint8_t weighted;           /* 只给连续窄线提供时间加权偏差 */
    uint8_t rear;              /* X4 X3 X2 X1，从左到右，1 为黑 */
    int16_t rearQ8;            /* 后排经时间加权的位置，单位 mm × 256 */
} Frame;

typedef enum {
    IDLE, RUN, DONE, USER_STOP, NO_ENCODER, LOST, BLACK, TIMING,
    TURN_FAIL, RING_FAIL, TIME_LIMIT, DRIVE_FAULT, BAD_SETUP
} Result;

typedef enum {
    PH_FOLLOW, PH_CORNER, PH_SCAN, PH_FORK, PH_BRIDGE, PH_BAR, PH_ROLL
} Phase;

typedef struct {
    Result result;
    Phase phase;
    uint8_t mask, signsReady, gyroGood, inRing, entering, laps;
    uint8_t rings, crosses, gaps, bends;
    int16_t leftPwm, rightPwm;
    uint32_t elapsed, start, lastTime, stripeTime;
    float distance, speed, yaw, yawRate, aimV, aimW, error, reference;
    float leftSpeed, rightSpeed, ringTurn, peakSpeed, wheelStep, imuStep;
    uint16_t maxStep, gyroMisses;
} Report;

Setup Pilot_Defaults(void);
Result Pilot_Start(const Setup *settings, uint32_t now, uint8_t bits);
Result Pilot_Tick(const Frame *frame);
void Pilot_Stop(Result reason, uint32_t now);
const Report *Pilot_Report(void);
const char *Pilot_ResultName(Result result);
const char *Pilot_Action(void);
#endif
