#include "Track_Control.h"
#include "Encoder.h"
#include "Motor.h"
#include "Track.h"
#include "App_Config.h"
#include "CarBoard.h"
#include <string.h>

/* Five-sensor centroid steering with discrete PID and differential PWM. */
#define TRACK_BASE_PWM             260
#define TRACK_PWM_MIN              0
#define TRACK_PWM_MAX              520
/* PID gains use a 1000x fixed-point scale; loop period is approximately 20 ms. */
#define TRACK_PID_SCALE            1000L
#define TRACK_PID_KP               1300L
#define TRACK_PID_KI               2L
#define TRACK_PID_KD               200L
#define TRACK_PID_INTEGRAL_LIMIT   10000
#define TRACK_TURN_SLOWDOWN        35
#define TRACK_TURN_BASE_MIN        180
#define TRACK_CENTER_DEADBAND      15
#define TRACK_LOST_SEARCH_PWM      300
#define TRACK_PIVOT_INNER_PWM      200
#define TRACK_PIVOT_OUTER_PWM      500
#define TRACK_LOST_MAX_CYCLES      40U
#define TRACK_FORCE_CENTER_TRIGGER 100
#define TRACK_FORCE_CENTER_MAX_CYCLES 40U
#define TRACK_FORCE_CENTER_INNER_PWM 120
#define TRACK_FORCE_CENTER_OUTER_PWM 430
#define TRACK_CENTER_SEARCH_INNER_PWM 100
#define TRACK_CENTER_SEARCH_OUTER_PWM 300

static int8_t g_TrackForceCenterDirection = 0;
static uint8_t g_TrackForceCenterCycles = 0U;
static uint8_t g_TrackForceCenterTimedOut = 0U;

/* Wheel count sums: about 6.9 counts/mm. Differential: 8.7 counts/degree. */
#define GAP_APPROACH_SUM           550L  /* about 80 mm centered before loss */
#define GAP_MAX_SUM                1240L /* 180 mm, same envelope as LapTrack */
#define GAP_SCAN_ANGLE             140L  /* about 16 degrees each side */
#define GAP_STRAIGHT_PWM           190
#define GAP_SCAN_PWM               205
#define GAP_EDGE_MEMORY_MS         144U
#define GAP_SCAN_TIMEOUT_MS        1800U
#define GAP_CROSS_TIMEOUT_MS       2200U

typedef enum { GAP_IDLE, GAP_SCAN_LEFT, GAP_SCAN_RIGHT, GAP_ALIGN, GAP_CROSS } GapPhase;
static struct {
    GapPhase phase;
    uint8_t centeredBefore, sawBlack, allowCross;
    int8_t edge;
    uint32_t edgeAt, started;
    int32_t approach, yaw, travel;
} gap;

/* 48 mm wheels, 520 counts/revolution, 145 mm track width (LapTrack.c).
   Right minus left wheel travel is positive for a left turn. */
#define ROUTE_LEFT_30_DEG          262L
#define ROUTE_RETURN_ARM           2440L   /* fifth corner, about 280 degrees */
#define ROUTE_ADVANCE_SUM          280L    /* two wheel counts combined, about 41 mm */
#define ROUTE_CLEAR_SUM            240L    /* about 35 mm beyond the turn */
#define ROUTE_TIMEOUT_SAMPLES      85U     /* about 3 seconds at 36 ms/sample */

typedef enum {
    FIND_ENTRY, CROSS_JUNCTION, TURN_LEFT, ALIGN_BRANCH, ON_HEXAGON, FIND_EXIT,
    ON_OUTER_LINE, JUNCTION_LOST
} RoutePhase;

static struct {
    RoutePhase phase;
    uint8_t returning, armed, centered, candidates, elapsed;
    uint8_t watchingFork, confirmedFork;
    uint32_t forkSince, forkLast;
    int8_t leftSign, rightSign;
    int32_t leftCalibration, rightCalibration, travelSum, turn;
} route;

static int16_t Track_UpdatePid(Car_ControlState_t *state, int16_t position)
{
    int32_t integral;
    int32_t derivative;
    int32_t output;

    integral = (int32_t)state->Track.ErrorIntegral + position;
    if (integral > TRACK_PID_INTEGRAL_LIMIT)
    {
        integral = TRACK_PID_INTEGRAL_LIMIT;
    }
    else if (integral < -TRACK_PID_INTEGRAL_LIMIT)
    {
        integral = -TRACK_PID_INTEGRAL_LIMIT;
    }

    derivative = (int32_t)position - state->Track.ErrorLast;
    output = (TRACK_PID_KP * position + TRACK_PID_KI * integral +
              TRACK_PID_KD * derivative) / TRACK_PID_SCALE;

    state->Track.ErrorIntegral = (int16_t)integral;
    state->Track.ErrorLast = position;
    return (int16_t)output;
}

static int16_t Track_ClampCommand(int16_t pwm)
{
    if (pwm < -TRACK_PWM_MAX)
    {
        return -TRACK_PWM_MAX;
    }
    if (pwm > TRACK_PWM_MAX)
    {
        return TRACK_PWM_MAX;
    }
    return pwm;
}

static uint8_t Track_IsBlack(uint8_t level)
{
    return (level == (uint8_t)TRACK_ACTIVE_LEVEL) ? 1U : 0U;
}

static void Track_SampleEncoder(Car_ControlState_t *state)
{
    Encoder_Sample_t encoder = Encoder_GetSampleAndClear();
    state->Encoder = encoder;
    state->SpeedLoop.LeftSpeed = (encoder.LeftDelta < 0) ? (int16_t)(-encoder.LeftDelta) : encoder.LeftDelta;
    state->SpeedLoop.RightSpeed = (encoder.RightDelta < 0) ? (int16_t)(-encoder.RightDelta) : encoder.RightDelta;
}

static void Track_SetPwm(Car_ControlState_t *state, int16_t leftPwm, int16_t rightPwm)
{
    leftPwm = Track_ClampCommand(leftPwm);
    rightPwm = Track_ClampCommand(rightPwm);
    state->SpeedLoop.LeftTarget = leftPwm;
    state->SpeedLoop.RightTarget = rightPwm;
    state->SpeedLoop.BalanceCorrection = (int16_t)(leftPwm - rightPwm);
    if (state->TrackState == TRACK_STATE_LOST && leftPwm < 0 && rightPwm > 0)
        state->TrackState = TRACK_STATE_TURN_LEFT;
    if (state->TrackState == TRACK_STATE_LOST && rightPwm < 0 && leftPwm > 0)
        state->TrackState = TRACK_STATE_TURN_RIGHT;

    Motor_SetSpeed(leftPwm, rightPwm);
}

static void Track_Stop(Car_ControlState_t *state)
{
    state->SpeedLoop.LeftTarget = 0;
    state->SpeedLoop.RightTarget = 0;
    state->SpeedLoop.BalanceCorrection = 0;
    Motor_Stop();
}

void Track_Control_Reset(Car_ControlState_t *state)
{
    if (state == 0)
    {
        return;
    }

    state->TrackState = TRACK_STATE_UNKNOWN;
    state->Track.ErrorLast = 0;
    state->Track.ErrorIntegral = 0;
    state->Track.LastDirection = 0;
    state->Track.LostRecoverCounter = 0U;
    g_TrackForceCenterDirection = 0;
    g_TrackForceCenterCycles = 0U;
    g_TrackForceCenterTimedOut = 0U;
    memset(&route, 0, sizeof(route));
    memset(&gap, 0, sizeof(gap));
    Encoder_Clear();
}

Track_RouteStatus_t Track_Control_RouteStatus(void)
{
    switch (route.phase) {
    case CROSS_JUNCTION: case TURN_LEFT: case ALIGN_BRANCH: return TRACK_ROUTE_JUNCTION;
    case ON_OUTER_LINE: return TRACK_ROUTE_EXITED;
    case JUNCTION_LOST: return TRACK_ROUTE_FAILED;
    default: return TRACK_ROUTE_FOLLOW;
    }
}

static void Track_ClearSteering(Car_ControlState_t *state)
{
    memset(&state->Track, 0, sizeof(state->Track));
    g_TrackForceCenterDirection = 0;
    g_TrackForceCenterCycles = g_TrackForceCenterTimedOut = 0U;
}

/* A centered straight at launch establishes both encoders' forward signs. */
static int8_t Track_EncoderSign(int32_t *sum, int16_t delta)
{
    *sum += delta;
    if (*sum >= 8) return 1;
    if (*sum <= -8) return -1;
    return 0;
}

static uint8_t Track_IsSplit(uint8_t bits)
{
    /* On entry, a white sensor must separate the two stripes. On the last
       side of the ring, the outside stripe can merge with the inner one. */
    if (!route.returning) return bits == 20U || bits == 18U || bits == 22U;
    if (bits == 5U || bits == 9U || bits == 13U || bits == 7U || bits == 15U) return 1;
    return route.travelSum >= ROUTE_ADVANCE_SUM && (bits == 24U || bits == 16U || bits == 28U);
}

static uint8_t Track_RunJunction(Car_ControlState_t *state, uint32_t now, uint8_t bits)
{
    int32_t dl, dr, correction;
    uint8_t narrow = (bits & 4U) && !(bits & 17U);
    uint8_t split;
    if (route.phase == FIND_ENTRY && narrow &&
        state->SpeedLoop.LeftTarget > 0 && state->SpeedLoop.RightTarget > 0) {
        if (!route.leftSign)
            route.leftSign = Track_EncoderSign(&route.leftCalibration, state->Encoder.LeftDelta);
        if (!route.rightSign)
            route.rightSign = Track_EncoderSign(&route.rightCalibration, state->Encoder.RightDelta);
    }
    dl = route.leftSign * (int32_t)state->Encoder.LeftDelta;
    dr = route.rightSign * (int32_t)state->Encoder.RightDelta;
    if (route.phase == ON_OUTER_LINE) {
        route.travelSum += dl + dr;
        if (route.travelSum >= 830L && narrow) { /* about 120 mm past the previous fork */
            route.phase = FIND_ENTRY;
            route.returning = route.candidates = 0U;
            route.armed = 1U;
        }
        return 0;
    }
    if (route.phase == ON_HEXAGON) {
        route.turn += dr - dl;
        /* The five ordinary corners are left turns of about 60 degrees each. */
        if (route.turn < ROUTE_RETURN_ARM || !narrow) return 0;
        route.phase = FIND_EXIT;
        route.returning = 1;
        route.armed = 1U;
        route.centered = route.candidates = 0;
        route.travelSum = 0;
    }
    if (route.phase == FIND_ENTRY || route.phase == FIND_EXIT) {
        if (!route.armed) {
            route.centered = narrow ? route.centered + 1U : 0U;
            if (route.centered >= 3U) route.armed = 1;
            return 0;
        }
        if (route.returning) route.travelSum += dl + dr;
        split = Track_IsSplit(bits);
        if (!route.confirmedFork || now - route.forkLast > 36U) {
            if (!split) { route.candidates = 0; return 0; }
            if (++route.candidates < 2U) {
                state->TrackState = TRACK_STATE_CROSSROAD;
                Track_SetPwm(state, 195, 195);
                return 1;
            }
        }
        route.watchingFork = route.confirmedFork = 0U;
        Track_ClearSteering(state);
        route.phase = CROSS_JUNCTION;
        route.elapsed = route.centered = 0;
        route.turn = route.travelSum = 0;
        dl = dr = 0;   /* Previous interval belonged to the approach. */
        if (!route.leftSign || !route.rightSign) route.phase = JUNCTION_LOST;
    }
    if (route.phase == JUNCTION_LOST || ++route.elapsed >= ROUTE_TIMEOUT_SAMPLES) {
        route.phase = JUNCTION_LOST;
        state->TrackState = TRACK_STATE_LOST;
        Track_Stop(state);
        return 1;
    }
    route.travelSum += dl + dr;
    route.turn += dr - dl;
    state->TrackState = TRACK_STATE_CROSSROAD;
    if (route.phase == CROSS_JUNCTION) {
        if (route.travelSum < ROUTE_ADVANCE_SUM) {
            Track_SetPwm(state, 195, 195);
            return 1;
        }
        route.phase = TURN_LEFT;
    }
    if (route.phase == TURN_LEFT) {
        if (route.turn < ROUTE_LEFT_30_DEG) {
            Track_SetPwm(state, 105, 320);
            return 1;
        }
        route.phase = ALIGN_BRANCH;
        route.travelSum = 0;
    }
    /* Continue along the selected heading through overlapping stripes. Only
       hand control to the normal PID once a single centered line is stable. */
    route.centered = (route.travelSum >= ROUTE_CLEAR_SUM && narrow &&
                      route.turn >= ROUTE_LEFT_30_DEG - 100L &&
                      route.turn <= ROUTE_LEFT_30_DEG + 100L) ? route.centered + 1U : 0U;
    if (route.centered >= 2U) {
        route.phase = route.returning ? ON_OUTER_LINE : ON_HEXAGON;
        route.turn = route.travelSum = 0;
        Track_ClearSteering(state);
        return 0;
    }
    correction = (ROUTE_LEFT_30_DEG - route.turn) / 2;
    if (bits == 16U || bits == 8U || bits == 24U) correction += 65;
    if (bits == 1U || bits == 2U || bits == 3U) correction -= 65;
    if (correction > 100) correction = 100;
    if (correction < -100) correction = -100;
    Track_SetPwm(state, (int16_t)(195 - correction), (int16_t)(195 + correction));
    return 1;
}

/* This observes the five sensors between the original 36 ms motor updates.
   An edge invalidates the gap approach even if it disappears within one tick. */
void Track_Control_Observe(uint32_t now, uint8_t bits)
{
    if (route.armed && (route.phase == FIND_ENTRY || route.phase == FIND_EXIT) &&
        gap.phase == GAP_IDLE && Track_IsSplit(bits)) {
        if (!route.watchingFork || now - route.forkLast > 8U) {
            route.forkSince = now;
            route.confirmedFork = 0;
        }
        route.watchingFork = 1;
        route.forkLast = now;
        if (now - route.forkSince >= 9U) route.confirmedFork = 1;
    } else {
        route.watchingFork = 0;
        if ((bits & 17U) == 17U) route.confirmedFork = 0;
    }
    if (!bits) return;
    if (gap.phase != GAP_IDLE) gap.sawBlack = 1U;
    if (bits == 4U) return;
    gap.approach = 0;
    gap.centeredBefore = 0;
    if ((bits & 24U) && !(bits & 3U)) gap.edge = -1;
    else if ((bits & 3U) && !(bits & 24U)) gap.edge = 1;
    else gap.edge = 0;
    gap.edgeAt = now;
}

/* Scan an ambiguous blank without translation. Only a measured, centered
   approach permits forward travel after both sides have been checked. */
static uint8_t Track_CheckGap(Car_ControlState_t *state, uint32_t now, uint8_t bits)
{
    int32_t dl = route.leftSign * (int32_t)state->Encoder.LeftDelta;
    int32_t dr = route.rightSign * (int32_t)state->Encoder.RightDelta;
    int8_t recent = (now - gap.edgeAt <= GAP_EDGE_MEMORY_MS) ? gap.edge : 0;
    int16_t trim;
    if (gap.phase == GAP_IDLE) {
        if (bits) {
            if (bits == 4U && gap.centeredBefore && dl > 0 && dr > 0 &&
                state->SpeedLoop.LeftTarget > 0 && state->SpeedLoop.RightTarget > 0) {
                if (gap.approach < GAP_APPROACH_SUM) gap.approach += dl + dr;
            } else gap.approach = 0;
            gap.centeredBefore = (bits == 4U);
            return 0;
        }
        if (recent && !g_TrackForceCenterDirection)
            state->Track.LastDirection = recent;
        if (recent || g_TrackForceCenterDirection || !gap.centeredBefore ||
            !route.leftSign || !route.rightSign ||
            (route.phase != FIND_ENTRY && route.phase != ON_OUTER_LINE)) {
            gap.approach = 0;
            gap.centeredBefore = 0;
            return 0;
        }
        gap.phase = GAP_SCAN_LEFT;
        gap.allowCross = gap.approach >= GAP_APPROACH_SUM;
        if (!gap.allowCross && state->Track.LastDirection) {
            gap.phase = GAP_IDLE;
            gap.approach = gap.centeredBefore = 0;
            return 0; /* retain the original recovery direction on a short straight */
        }
        gap.started = now;
        gap.travel = gap.yaw = gap.approach = 0;
        gap.sawBlack = gap.centeredBefore = 0;
        state->Track.ErrorIntegral = state->Track.ErrorLast = 0;
        state->Track.LastDirection = 0;
        dl = dr = 0; /* last interval was still on the stripe */
    } else if (bits || gap.sawBlack) {
        /* A pulse seen only between motor ticks must also cancel the scan. */
        int8_t side = recent;
        if (!side && gap.phase != GAP_CROSS)
            side = (gap.yaw > 0) ? -1 : (gap.yaw < 0 ? 1 : 0);
        memset(&gap, 0, sizeof(gap));
        state->Track.LastDirection = side;
        return 0;
    }
    gap.yaw += dr - dl;
    state->TrackState = TRACK_STATE_LOST;
    if (gap.phase == GAP_CROSS) {
        gap.travel += dl + dr;
        if (gap.travel < GAP_MAX_SUM && now - gap.started < GAP_CROSS_TIMEOUT_MS) {
            trim = (int16_t)(gap.yaw < -45L ? -45L : (gap.yaw > 45L ? 45L : gap.yaw));
            Track_SetPwm(state, GAP_STRAIGHT_PWM + trim, GAP_STRAIGHT_PWM - trim);
            return 1;
        }
    } else if (now - gap.started < GAP_SCAN_TIMEOUT_MS) {
        if (gap.phase == GAP_SCAN_LEFT && gap.yaw >= GAP_SCAN_ANGLE) gap.phase = GAP_SCAN_RIGHT;
        if (gap.phase == GAP_SCAN_RIGHT && gap.yaw <= -GAP_SCAN_ANGLE) gap.phase = GAP_ALIGN;
        if (gap.phase == GAP_ALIGN && gap.yaw >= -28L) {
            if (!gap.allowCross) {
                route.phase = JUNCTION_LOST;
                Track_Stop(state);
                return 1;
            }
            gap.phase = GAP_CROSS;
            gap.started = now;
            Track_SetPwm(state, GAP_STRAIGHT_PWM, GAP_STRAIGHT_PWM);
        } else if (gap.phase == GAP_SCAN_RIGHT) Track_SetPwm(state, GAP_SCAN_PWM, -GAP_SCAN_PWM);
        else Track_SetPwm(state, -GAP_SCAN_PWM, GAP_SCAN_PWM);
        return 1;
    }
    route.phase = JUNCTION_LOST;
    Track_Stop(state);
    return 1;
}

void Track_Control_RunMask(Car_ControlState_t *state, uint32_t now, uint8_t bits)
{
    int16_t weightedSum;
    int16_t blackCount;
    int16_t position;
    int16_t absPosition;
    int16_t basePwm;
    int16_t correction;
    int16_t leftPwm;
    int16_t rightPwm;
    uint8_t left;
    uint8_t midLeft;
    uint8_t center;
    uint8_t midRight;
    uint8_t right;

    if (state == 0)
    {
        return;
    }

    left = (bits >> 4) & 1U;
    midLeft = (bits >> 3) & 1U;
    center = (bits >> 2) & 1U;
    midRight = (bits >> 1) & 1U;
    right = bits & 1U;
    Track_Control_Observe(now, bits);
    Track_SampleEncoder(state);
    if (Track_RunJunction(state, now, bits)) {
        memset(&gap, 0, sizeof(gap));
        return;
    }
    if (Track_CheckGap(state, now, bits)) return;

    blackCount = (int16_t)(left + midLeft + center + midRight + right);
    weightedSum = (int16_t)(-2 * left - midLeft + midRight + 2 * right);
    position = 0;
    absPosition = 0;
    if (blackCount > 0)
    {
        position = (int16_t)((weightedSum * 100) / blackCount);
        absPosition = (position < 0) ? (int16_t)(-position) : position;
    }

    if (center != 0U)
    {
        g_TrackForceCenterDirection = 0;
        g_TrackForceCenterCycles = 0U;
        g_TrackForceCenterTimedOut = 0U;
    }
    else if ((g_TrackForceCenterDirection == 0) && (blackCount > 0) &&
             (absPosition >= TRACK_FORCE_CENTER_TRIGGER))
    {
        g_TrackForceCenterDirection = (position < 0) ? -1 : 1;
        g_TrackForceCenterCycles = 0U;
    }

    if (g_TrackForceCenterDirection != 0)
    {
        if (g_TrackForceCenterCycles < TRACK_FORCE_CENTER_MAX_CYCLES)
        {
            g_TrackForceCenterCycles++;
        }
        if (g_TrackForceCenterCycles >= TRACK_FORCE_CENTER_MAX_CYCLES)
        {
            g_TrackForceCenterTimedOut = 1U;
        }

        state->Track.LastDirection = g_TrackForceCenterDirection;
        state->Track.LostRecoverCounter = 0U;
        state->Track.ErrorLast = position;
        state->Track.ErrorIntegral = 0;
        if (g_TrackForceCenterTimedOut != 0U)
        {
            state->TrackState = TRACK_STATE_LOST;
            if (g_TrackForceCenterDirection < 0)
            {
                Track_SetPwm(state, -TRACK_CENTER_SEARCH_INNER_PWM, TRACK_CENTER_SEARCH_OUTER_PWM);
            }
            else
            {
                Track_SetPwm(state, TRACK_CENTER_SEARCH_OUTER_PWM, -TRACK_CENTER_SEARCH_INNER_PWM);
            }
        }
        else
        {
            state->TrackState = (blackCount == 0) ? TRACK_STATE_LOST :
                                ((g_TrackForceCenterDirection < 0) ? TRACK_STATE_TURN_LEFT : TRACK_STATE_TURN_RIGHT);
            if (g_TrackForceCenterDirection < 0)
            {
                Track_SetPwm(state, -TRACK_FORCE_CENTER_INNER_PWM, TRACK_FORCE_CENTER_OUTER_PWM);
            }
            else
            {
                Track_SetPwm(state, TRACK_FORCE_CENTER_OUTER_PWM, -TRACK_FORCE_CENTER_INNER_PWM);
            }
        }
        return;
    }

    if (blackCount == 0)
    {
        state->TrackState = TRACK_STATE_LOST;
        state->Track.ErrorLast = 0;
        state->Track.ErrorIntegral = 0;
        if (state->Track.LostRecoverCounter < TRACK_LOST_MAX_CYCLES)
        {
            state->Track.LostRecoverCounter++;
        }

        if ((state->Track.LostRecoverCounter == 0U) ||
            (state->Track.LastDirection == 0) ||
            (state->Track.LostRecoverCounter >= TRACK_LOST_MAX_CYCLES))
        {
            Track_Stop(state);
        }
        else if (state->Track.LastDirection < 0)
        {
            Track_SetPwm(state, -TRACK_PIVOT_INNER_PWM, TRACK_LOST_SEARCH_PWM);
        }
        else
        {
            Track_SetPwm(state, TRACK_LOST_SEARCH_PWM, -TRACK_PIVOT_INNER_PWM);
        }
        return;
    }

    if (state->Track.LostRecoverCounter > 0U)
    {
        /* Reacquiring the line: avoid a derivative kick from the lost-line interval. */
        state->Track.ErrorLast = position;
        state->Track.ErrorIntegral = 0;
    }
    state->Track.LostRecoverCounter = 0U;

    if (position <= -150)
    {
        state->Track.ErrorLast = position;
        state->Track.ErrorIntegral = 0;
        state->TrackState = TRACK_STATE_TURN_LEFT;
        state->Track.LastDirection = -1;
        Track_SetPwm(state, -TRACK_PIVOT_INNER_PWM, TRACK_PIVOT_OUTER_PWM);
        return;
    }
    if (position >= 150)
    {
        state->Track.ErrorLast = position;
        state->Track.ErrorIntegral = 0;
        state->TrackState = TRACK_STATE_TURN_RIGHT;
        state->Track.LastDirection = 1;
        Track_SetPwm(state, TRACK_PIVOT_OUTER_PWM, -TRACK_PIVOT_INNER_PWM);
        return;
    }

    if (position < -TRACK_CENTER_DEADBAND)
    {
        state->TrackState = TRACK_STATE_TURN_LEFT;
        state->Track.LastDirection = -1;
    }
    else if (position > TRACK_CENTER_DEADBAND)
    {
        state->TrackState = TRACK_STATE_TURN_RIGHT;
        state->Track.LastDirection = 1;
    }
    else
    {
        state->TrackState = (blackCount >= 4) ? TRACK_STATE_CROSSROAD : TRACK_STATE_CENTER;
    }

    basePwm = (int16_t)(TRACK_BASE_PWM -
                        ((absPosition * TRACK_TURN_SLOWDOWN) / 200));
    if (basePwm < TRACK_TURN_BASE_MIN)
    {
        basePwm = TRACK_TURN_BASE_MIN;
    }

    correction = Track_UpdatePid(state, position);
    leftPwm = (int16_t)(basePwm + correction);
    rightPwm = (int16_t)(basePwm - correction);

    if (leftPwm < TRACK_PWM_MIN)
    {
        leftPwm = TRACK_PWM_MIN;
    }
    if (rightPwm < TRACK_PWM_MIN)
    {
        rightPwm = TRACK_PWM_MIN;
    }

    Track_SetPwm(state, leftPwm, rightPwm);
}

void Track_Control_Run(Car_ControlState_t *state)
{
    Track_SensorFrame_t frame;
    uint8_t bits;
    if (!state) return;
    frame = Track_ReadSensors();
    bits = (uint8_t)((Track_IsBlack(frame.Left) << 4) | (Track_IsBlack(frame.MidLeft) << 3) |
                     (Track_IsBlack(frame.Center) << 2) | (Track_IsBlack(frame.MidRight) << 1) |
                     Track_IsBlack(frame.Right));
    Track_Control_RunMask(state, CarBoard_Millis(), bits);
}
