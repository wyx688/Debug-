/* Sequence-driven harness: feed a scripted bits pattern to Track_Control.c */
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <math.h>

#include "Motor.h"
#include "Encoder.h"
#include "CarBoard.h"
#include "Track_Control.h"
#include "TrackSettings.h"
#include "MotionControl.h"
#include "TrackProfile.h"

static uint32_t g_millis = 0;
static int g_pwm_calls = 0;
static int g_turn_side = 0;
static uint8_t g_bits = 0;

uint32_t CarBoard_Millis(void) { return g_millis; }
void CarBoard_BeepFor(uint16_t ms) { (void)ms; }
static double g_cmd_l = 0, g_cmd_r = 0;
void Motor_SetSpeed(int16_t l, int16_t r) { g_cmd_l = l; g_cmd_r = r; ++g_pwm_calls; }
void Motor_Stop(void) { }
Motor_State_t Motor_GetState(void) { Motor_State_t m; memset(&m, 0, sizeof(m)); return m; }
void Motor_SetLeft(Motor_Direction_t d, uint16_t s) { (void)d; (void)s; }
void Motor_SetRight(Motor_Direction_t d, uint16_t s) { (void)d; (void)s; }
/* This harness isolates the route state machine from the actuator feedback loop. */
const TrackParameters *TrackSettings_Get(void)
{
    static const TrackParameters parameters = {320,1,240,265,250,0,200,540,2200,48,90};
    return &parameters;
}
void MotionControl_Begin(uint32_t now) { (void)now; }
void MotionControl_Stop(void) { g_cmd_l = g_cmd_r = 0; }
void MotionControl_SetCommand(int16_t left, int16_t right) { Motor_SetSpeed(left,right); }
void MotionControl_WheelDeltas(int16_t leftTicks, int16_t rightTicks, int *left, int *right)
{
    *left = abs(leftTicks); *right = abs(rightTicks);
}
void Encoder_Init(void) { }
void Encoder_Clear(void) { }
static int32_t g_cnt = 0;
Encoder_Sample_t Encoder_GetSampleAndClear(void)
{
    Encoder_Sample_t s;
    memset(&s, 0, sizeof(s));
    {
        double sum = (g_cmd_l + g_cmd_r) / 400.0;
        double d = (g_cmd_r - g_cmd_l) * 0.086;
        s.LeftDelta = (int16_t)((40.0 * sum - d) / 2.0);
        s.RightDelta = (int16_t)((40.0 * sum + d) / 2.0);
    }
    g_cnt += s.LeftDelta + s.RightDelta;
    s.LeftTotal = g_cnt;
    s.RightTotal = g_cnt;
    return s;
}
Track_SensorFrame_t Track_ReadSensors(void) { Track_SensorFrame_t f; memset(&f, 0, sizeof(f)); return f; }

#ifndef TRACK_SRC
#define TRACK_SRC "../Hardware/Track_Control.c"
#endif
#include TRACK_SRC

static const char *phase_name(int p)
{
    switch (p) {
    case 0: return "FIND_ENTRY";
    case 1: return "SELECT_ENTRY";
    case 2: return "ON_HEXAGON";
    case 3: return "FIND_EXIT";
    case 4: return "SELECT_EXIT";
    case 5: return "ON_OUTER_LINE";
    case 6: return "JUNCTION_LOST";
    case 7: return "REJOIN_EXIT";
    default: return "?";
    }
}

typedef struct { int bits; int ms; } Step;

static const Step vertex[] = {
    { 4, 600 }, { 6, 60 }, { 14, 60 }, { 15, 45 }, { 31, 90 },
    { 4, 1800 }, { 4, 600 }, { -1, 0 }
};
static const Step cross[] = {
    { 4, 600 }, { 31, 100 }, { 4, 400 }, { -1, 0 }
};
static const Step elbow[] = {
    { 4, 600 }, { 28, 60 }, { 24, 45 }, { 0, 250 }, { 24, 200 }, { 4, 200 }, { -1, 0 }
};
static const Step widefull[] = {
    { 4, 600 }, { 30, 70 }, { 31, 120 }, { 30, 60 }, { 12, 200 }, { 4, 300 }, { -1, 0 }
};

int main(int argc, char **argv)
{
    TrackProfile_Select(TRACK_PROFILE_SPEED_TEST);
    Car_ControlState_t st;
    const Step *sc = vertex;
    int i, lastPhase = -1;
    if (argc > 1) {
        if (!strcmp(argv[1], "cross")) sc = cross;
        else if (!strcmp(argv[1], "elbow")) sc = elbow;
        else if (!strcmp(argv[1], "wide")) sc = widefull;
    }
    memset(&st, 0, sizeof(st));
    Track_Control_Reset(&st);
    printf("== %s\n", argc > 1 ? argv[1] : "vertex");
    for (i = 0; sc[i].bits >= 0; i++) {
        int t;
        for (t = 0; t < sc[i].ms; t += 3) {
            g_bits = (uint8_t)sc[i].bits;
            g_turn_side = (route.phase == SELECT_ENTRY || route.phase == SELECT_EXIT)
                          ? (route.side ? route.side : -1) : 0;
            Track_Control_Observe(&st, g_millis, g_bits);
            if ((g_millis % 36) < 3)
                Track_Control_RunMask(&st, g_millis, g_bits);
            if (route.phase == SELECT_ENTRY && (g_millis % 108) < 3)
                printf("   ..t=%u trav=%d yaw=%d centered=%d bits=%u\n",
                       g_millis, (int)route.travel, (int)route.yaw, route.centered, g_bits);
            if ((int)route.phase != lastPhase) {
                printf("t=%5u bits=%2u ph=%-13s side=%d trav=%5d yaw=%5d status=%d\n",
                       g_millis, g_bits, phase_name((int)route.phase), route.side,
                       (int)route.travel, (int)route.yaw,
                       (int)Track_Control_RouteStatus());
                lastPhase = (int)route.phase;
            }
            g_millis += 3;
        }
        printf("  [bits %2d done t=%u] phase=%s side=%d trav=%d runup=%d armed=%d sign=%d/%d setpwm=%d\n",
               sc[i].bits, g_millis, phase_name((int)route.phase), route.side, (int)route.travel,
               (int)route.entryRunup, route.armed, route.leftSign, route.rightSign, g_pwm_calls);
        printf("      yaw=%d leg=%d corners=%d\n", (int)route.yaw, (int)route.leg, route.corners);
        printf("      confirmed=%d at=%u ringYaw=%ld lastStep=%ld crossing=%d\n",
               route.confirmed, route.confirmedAt, (long)route.ringYaw,
               (long)route.lastStep, route.crossing);
    }
    return 0;
}
