#include "Track_Control.h"
#include "Encoder.h"
#include "Motor.h"
#include "Track.h"
#include "App_Config.h"
#include "CarBoard.h"
#include <string.h>

/* Five-sensor centroid steering with discrete PID and differential PWM. */
#define TRACK_BASE_PWM             260
#define TRACK_STRAIGHT_LEFT_TRIM   4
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

/* PDF dimensions: 18 mm stripe, 440/500 mm side, 120 degree interior.
   Axle 145 mm, wheel circumference 150.8 mm, 520 counts/revolution.
   Lengths are sums of both wheel counts (6.90/mm), yaw is right minus
   left wheel counts (8.73/degree). Ring side is +1 on the car's left. */
#define RING_HALF_ANGLE       262L
#define RING_MIN_LEG         1650L  /* 239 mm, excludes small corrections */
#define RING_MAX_LEG         5000L  /* 725 mm, includes turn-in/out */
#define RING_CLEAR_SUM        970L  /* 141 mm from first fork observation */
#define RING_BRANCH_MAX      2100L
#define CROSS_CLEAR_MS        120U
typedef enum {
    FIND_ENTRY, SELECT_ENTRY, ON_HEXAGON, FIND_EXIT, SELECT_EXIT,
    ON_OUTER_LINE, JUNCTION_LOST, REJOIN_EXIT
} RoutePhase;

static struct {
    RoutePhase phase;
    int8_t side, candidate, confirmed, leftSign, rightSign;
    uint8_t armed, centered, corners, sawCorner, crossing, fullBarBefore, inferredCorner;
    int8_t broadSide;
    int32_t broadTravel, lastStep, startOffset;
    uint32_t observed;
    uint32_t first, last, confirmedAt, started, lastPulse, crossAt;
    int32_t ringTravel;
    int32_t leftCalibration, rightCalibration, travel, yaw, leg, legYaw, legAverage;
} route;

uint8_t Track_Control_OnMainLine(void)
{
    return gap.phase == GAP_IDLE && (route.phase == FIND_ENTRY || route.phase == ON_OUTER_LINE);
}

void Track_Control_ForwardDeltas(const Encoder_Sample_t *enc, int *left, int *right)
{
    *left = route.leftSign * (int)enc->LeftDelta;
    *right = route.rightSign * (int)enc->RightDelta;
}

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
    case SELECT_ENTRY: case SELECT_EXIT: case REJOIN_EXIT: return TRACK_ROUTE_JUNCTION;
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

static int32_t Ring_Limit(int32_t value, int32_t low, int32_t high)
{
    if (value < low) return low;
    if (value > high) return high;
    return value;
}

static int8_t Ring_Spur(uint8_t bits)
{
    /* A separated stripe or a one-sided widening covering both inner probes.
       An ordinary contiguous three-probe elbow does not qualify. */
    switch (bits) {
    case 20: case 18: case 22: case 23: return 1;
    case 5: case 9: case 13: case 29: return -1;
    case 30: return route.phase == FIND_EXIT ? 1 : 0;
    case 15: return route.phase == FIND_EXIT ? -1 : 0;
    default: return 0;
    }
}

static void Ring_Observe(uint32_t now, uint8_t bits)
{
    int8_t side = Ring_Spur(bits);
    uint32_t interval = now - route.observed;
    int8_t broad = (bits == 28U || bits == 30U) ? 1 :
                   (bits == 7U || bits == 15U) ? -1 : 0;
    /* A diagonal crossing shows a separated stripe first on one side,
       then on the other within about 58 mm of forward travel. */
    int oppositeSplit = route.phase == SELECT_ENTRY && route.travel < 400L &&
                        route.side * route.yaw < 140L && side == -route.side;
    int fullCross = bits == 31U && !route.fullBarBefore &&
                    (!route.candidate || now - route.first < 15U) &&
                    route.broadTravel < 36L * 150L;
    route.observed = now;
    /* A transverse bar covers both outer probes at once. Hold the approach
       heading through its trailing edge, even if that edge looks one-sided. */
    if (gap.phase == GAP_IDLE && (oppositeSplit ||
        (fullCross && (route.phase == FIND_ENTRY ||
                      (route.phase == SELECT_ENTRY && route.travel < 260L))))) {
        route.crossing = 1;
        route.crossAt = now;
        route.candidate = route.confirmed = route.broadSide = 0;
        route.broadTravel = route.startOffset = 0;
        route.phase = FIND_ENTRY;
    }
    route.fullBarBefore = bits == 31U;
    if (route.crossing) {
        /* A square elbow can also cover the full bar. When just one outer
           edge remains, let the original pivot acquire that leg immediately. */
        int elbow = bits == 16U || bits == 24U ? -1 :
                    (bits == 1U || bits == 3U ? 1 : 0);
        if (elbow) g_TrackForceCenterDirection = elbow;
        else if (now - route.crossAt < CROSS_CLEAR_MS) return;
        route.crossing = 0;
    }
    if (!route.armed || gap.phase != GAP_IDLE ||
        (route.phase != FIND_ENTRY && route.phase != FIND_EXIT)) return;
    if (route.phase == FIND_ENTRY) {
        /* The approaching 30-degree line first widens the trunk, then
           merges back into a single central stripe at the tangent point.
           An elbow that disappears to one side cannot confirm this pattern. */
        if (route.broadSide && route.broadTravel >= 36L * 55L &&
            (bits & 4U) && !(bits & 17U) && interval <= 8U) {
            route.confirmed = route.broadSide;
            route.confirmedAt = now;
            route.startOffset = 240L;
        }
        if (!broad || route.broadSide != broad || interval > 8U) route.broadTravel = 0;
        else route.broadTravel += route.lastStep * (int32_t)interval;
        route.broadSide = broad;
        if (broad && route.broadTravel >= 36L * 150L) {
            route.confirmed = broad;
            route.confirmedAt = now;
            route.startOffset = route.broadTravel / 36L;
        }
    }
    if (bits == 31U) route.confirmed = 0;
    if (route.phase == FIND_EXIT && (bits == 17U || bits == 10U || bits == 21U || bits == 27U))
        side = -route.side; /* two separated stripes in the exit window */
    if (!side) {
        if (!(bits & 4U) || (bits & 17U) || now - route.last > 6U) route.candidate = 0;
        return;
    }
    if (route.phase == FIND_EXIT && side != -route.side) return;
    if (route.candidate != side || now - route.last > 8U) route.first = now;
    route.candidate = side;
    route.last = now;
    if (now - route.first >= 9U) {
        route.confirmed = side;
        route.confirmedAt = now;
        route.startOffset = 0;
    }
}

/* Position of the selected contiguous black stripe, in sensor spacings x 50.
   When both outgoing stripes are visible, the inside stripe enters the ring
   and the outside stripe exits it. Positive position is to the car's left. */
static int Ring_Stripe(uint8_t bits, int side)
{
    int i, sum = 0, count = 0;
    for (i = 0; i < 5; ++i) {
        int pos = side > 0 ? 2 - i : i - 2;
        if (bits & (1U << (pos + 2))) { sum += pos * 50; ++count; }
        else if (count) break;
    }
    return count ? sum / count : 0;
}

static uint8_t Ring_Fail(Car_ControlState_t *state)
{
    route.phase = JUNCTION_LOST;
    state->TrackState = TRACK_STATE_LOST;
    Track_Stop(state);
    return 1;
}

static uint8_t Track_RunJunction(Car_ControlState_t *state, uint32_t now, uint8_t bits)
{
    int32_t dl, dr, step, delta, target, correction;
    uint8_t narrow = (bits & 4U) && !(bits & 17U);
    int isExit;
    if (route.phase == JUNCTION_LOST) return Ring_Fail(state);
    if (route.phase == FIND_ENTRY && narrow &&
        state->SpeedLoop.LeftTarget > 0 && state->SpeedLoop.RightTarget > 0) {
        if (!route.leftSign) route.leftSign = Track_EncoderSign(&route.leftCalibration, state->Encoder.LeftDelta);
        if (!route.rightSign) route.rightSign = Track_EncoderSign(&route.rightCalibration, state->Encoder.RightDelta);
    }
    dl = route.leftSign * (int32_t)state->Encoder.LeftDelta;
    dr = route.rightSign * (int32_t)state->Encoder.RightDelta;
    step = dl + dr;
    route.lastStep = Ring_Limit(step, 0, 160);
    delta = dr - dl;
    if (step || delta) route.lastPulse = now;
    if (route.phase == REJOIN_EXIT) {
        route.travel += step;
        if (!bits || now - route.lastPulse > 700U || now - route.started > 1200U ||
            route.travel > 900L) return Ring_Fail(state);
        route.centered = narrow && step > 0 ? route.centered + 1U : 0U;
        if (route.centered >= 2U) {
            route.phase = ON_OUTER_LINE;
            route.travel = 0;
            Track_ClearSteering(state);
            return 0;
        }
        correction = 2 * Ring_Stripe(bits, -route.side);
        state->TrackState = TRACK_STATE_CROSSROAD;
        Track_SetPwm(state, (int16_t)(185 - correction), (int16_t)(185 + correction));
        return 1;
    }
    if (route.crossing && bits) {
        Track_ClearSteering(state);
        state->TrackState = TRACK_STATE_CROSSROAD;
        Track_SetPwm(state, TRACK_BASE_PWM, TRACK_BASE_PWM);
        return 1;
    }
    /* A wide elbow can look like the start of a fork. If the onward stripe
       disappears, hand this very sample to the original pivot controller.
       A turn already past 55 degrees is also too steep for a 30-degree entry. */
    if ((route.phase == SELECT_ENTRY && (!bits || route.side * (route.yaw + delta) > 480L)) ||
        (route.phase == FIND_ENTRY && !bits && route.confirmed && now - route.confirmedAt <= 40U)) {
        int8_t elbow = route.phase == SELECT_ENTRY ? -route.side : -route.confirmed;
        if (gap.edge && now - gap.edgeAt <= GAP_EDGE_MEMORY_MS) elbow = gap.edge;
        route.phase = FIND_ENTRY;
        route.armed = route.centered = 0;
        route.candidate = route.confirmed = route.broadSide = 0;
        route.broadTravel = route.startOffset = 0;
        g_TrackForceCenterDirection = elbow;
        g_TrackForceCenterCycles = g_TrackForceCenterTimedOut = 0;
        return 0;
    }
    if (route.phase == ON_OUTER_LINE) {
        route.travel += step;
        if (route.travel >= 900L && narrow) { route.phase = FIND_ENTRY; route.armed = 1; }
        return 0;
    }
    if (route.phase == ON_HEXAGON || route.phase == FIND_EXIT) {
        route.leg += step;
        route.ringTravel += step;
        route.legYaw += route.side * delta;
        /* The axle can complete a vertex between two narrow sensor samples.
           Use the travelled perimeter to open the exit window after four
           verified vertices. The outward fork must still be observed. */
        if (route.phase == ON_HEXAGON && route.corners >= 4U &&
            route.ringTravel >= route.legAverage * 11 / 2) {
            route.phase = FIND_EXIT;
            route.armed = 1;
        }
        if (route.phase == ON_HEXAGON && !route.inferredCorner && route.leg > RING_MAX_LEG &&
            route.legYaw >= 300L && bits) {
            /* Recover one missed sensor confirmation after a measured turn. */
            route.inferredCorner = 1;
            ++route.corners;
            route.leg -= route.legAverage;
            route.legYaw = 0;
            route.sawCorner = route.centered = 0;
            route.started = now;
            if (route.corners == 5U) route.phase = FIND_EXIT;
        }
        if ((route.leg > RING_MAX_LEG && route.phase != FIND_EXIT) ||
            route.ringTravel > route.legAverage * 7 || now - route.lastPulse > 700U ||
            now - route.started > 12000U) return Ring_Fail(state);
        if (route.phase == ON_HEXAGON) {
            /* Establish heading on the straight middle of the side. Counting
               residual yaw from the preceding corner can count a vertex twice. */
            if (route.leg < RING_MIN_LEG) route.legYaw = 0;
            else if ((bits & (route.side > 0 ? 24U : 3U)) &&
                     !(bits & (route.side > 0 ? 3U : 24U)))
                route.sawCorner = 1;
            if (route.sawCorner && route.legYaw >= 350L && narrow) {
                if (++route.centered >= 2U) {
                    if (route.corners) route.legAverage = (route.legAverage + route.leg) / 2;
                    ++route.corners;
                    route.centered = 0;
                    route.sawCorner = 0;
                    route.leg = route.legYaw = 0;
                    route.started = now;
                    if (route.corners == 5U) { route.phase = FIND_EXIT; route.armed = 0; }
                }
            } else route.centered = 0;
            return 0;
        }
        /* The fifth ordinary vertex begins the sixth side. The split is only
           meaningful near its far end. Estimate its length from prior sides. */
        /* The bar sees the incoming main stripe before the axle arrives.
           Open the window by mid-side even on the 440 mm island. */
        if (route.leg >= route.legAverage * 9 / 20) route.armed = 1;
    }
    if (route.phase == FIND_ENTRY || route.phase == FIND_EXIT) {
        if (!route.armed) {
            if (route.phase == FIND_ENTRY) {
                route.centered = narrow ? route.centered + 1U : 0U;
                if (route.centered >= 3U) route.armed = 1;
            }
            return 0;
        }
        if (!route.confirmed || now - route.confirmedAt > 40U) return 0;
        isExit = route.phase == FIND_EXIT;
        if (!isExit) {
            route.side = route.confirmed;
            route.corners = 0;
            route.sawCorner = 0;
            route.legAverage = 3240L;  /* midway between the two side lengths */
            route.ringTravel = 0;
            route.inferredCorner = 0;
        }
        if (!route.leftSign || !route.rightSign) return Ring_Fail(state);
        route.phase = isExit ? SELECT_EXIT : SELECT_ENTRY;
        route.started = route.lastPulse = now;
        route.armed = route.centered = 0;
        route.candidate = route.confirmed = 0;
        route.travel = route.startOffset; /* distance already spent tracking a wide fork */
        route.startOffset = 0;
        route.broadTravel = 0;
        route.broadSide = 0;
        route.yaw = 0;
        step = delta = 0;
        Track_ClearSteering(state);
    }
    route.travel += step;
    route.yaw += delta;
    if (now - route.lastPulse > 700U) return Ring_Fail(state);
    if (now - route.started > 4200U || route.travel > RING_BRANCH_MAX) {
        if (route.phase != SELECT_EXIT || !bits) return Ring_Fail(state);
        route.phase = REJOIN_EXIT;
        route.started = now;
        route.travel = route.centered = 0;
        correction = 2 * Ring_Stripe(bits, -route.side);
        state->TrackState = TRACK_STATE_CROSSROAD;
        Track_SetPwm(state, (int16_t)(185 - correction), (int16_t)(185 + correction));
        return 1;
    }
    isExit = route.phase == SELECT_EXIT;
    /* If the outside probe is all that still sees the chosen branch, use
       the normal corner PWM immediately. Keep measuring the turn so that
       reacquiring a shallow ring branch can still finish the entry. */
    if (!isExit && bits == (route.side > 0 ? 16U : 1U)) {
        state->TrackState = route.side > 0 ? TRACK_STATE_TURN_LEFT : TRACK_STATE_TURN_RIGHT;
        if (route.side > 0) Track_SetPwm(state, -TRACK_FORCE_CENTER_INNER_PWM, TRACK_FORCE_CENTER_OUTER_PWM);
        else Track_SetPwm(state, TRACK_FORCE_CENTER_OUTER_PWM, -TRACK_FORCE_CENTER_INNER_PWM);
        return 1;
    }
    /* At first split the front bar is still before the contact. Ramp the
       axle heading through 30 degrees as the bar crosses the vertex. */
    target = route.side * RING_HALF_ANGLE * Ring_Limit(route.travel - 260L, 0, 560L) / 560L;
    correction = (target - route.yaw) * 2 / 3;
    if (route.travel >= 260L && bits)
        correction += Ring_Stripe(bits, isExit ? -route.side : route.side);
    correction = Ring_Limit(correction, -175, 175);
    if (route.travel >= RING_CLEAR_SUM &&
        (narrow || (route.travel >= 1250L && (bits == 7U || bits == 28U))) &&
        route.side * route.yaw >= 166L && route.side * route.yaw <= 365L) {
        if (++route.centered >= 3U) {
            route.phase = isExit ? ON_OUTER_LINE : ON_HEXAGON;
            if (!isExit) route.ringTravel = route.travel;
            route.leg = route.travel;
            route.legYaw = 0;
            route.travel = 0;
            route.centered = 0;
            route.started = now;
            Track_ClearSteering(state);
            return 0;
        }
    } else route.centered = 0;
    state->TrackState = TRACK_STATE_CROSSROAD;
    Track_SetPwm(state, (int16_t)(200 - correction), (int16_t)(200 + correction));
    return 1;
}


/* This observes the five sensors between the original 36 ms motor updates.
   An edge invalidates the gap approach even if it disappears within one tick. */
void Track_Control_Observe(uint32_t now, uint8_t bits)
{
    Ring_Observe(now, bits);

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
    if (bits == 4U && route.phase == FIND_ENTRY && gap.approach >= GAP_APPROACH_SUM) {
        leftPwm += TRACK_STRAIGHT_LEFT_TRIM;
    }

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
