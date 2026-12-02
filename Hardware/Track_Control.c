#include "Track_Control.h"
#include "Encoder.h"
#include "Motor.h"
#include "Track.h"
#include "App_Config.h"
#include "TrackSettings.h"
#include "CarBoard.h"
#include <string.h>

/* Five-sensor centroid steering with discrete PID and differential PWM. */
#define TRACK_BEND_PWM             220
#define LINE_LEFT_TRIM_PWM         8
#define LINE_CENTER_CORRECTION     48
#define LINE_INNER_CORRECTION      80
#define LINE_NEAR_CENTER_MS        6U
#define TRACK_EXIT_RAMP_MS          100U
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
#define TRACK_PIVOT_OUTER_PWM      500
#define TRACK_LOST_MAX_CYCLES      40U
#define TRACK_FORCE_CENTER_TRIGGER 100
#define TRACK_FORCE_CENTER_MAX_CYCLES 40U
#define TRACK_FORCE_CENTER_OUTER_PWM 430
#define TRACK_CENTER_SEARCH_OUTER_PWM 300

static int16_t cruisePwm = TRACK_SPEED_DEFAULT;
static uint8_t mainLine, leavingBend;
static uint32_t lastBendAt;

static int16_t Track_FollowBase(uint32_t now, int onBend)
{
    int16_t bendPwm = cruisePwm < TRACK_BEND_PWM ? cruisePwm : TRACK_BEND_PWM;
    uint32_t elapsed = now - lastBendAt;
    if (mainLine) return cruisePwm;
    if (onBend) {
        leavingBend = 1;
        lastBendAt = now;
        return bendPwm;
    }
    if (leavingBend && elapsed < TRACK_EXIT_RAMP_MS)
        return (int16_t)(bendPwm + (cruisePwm - bendPwm) * elapsed / TRACK_EXIT_RAMP_MS);
    leavingBend = 0;
    return cruisePwm;
}

static int8_t g_TrackForceCenterDirection = 0;
static uint8_t g_TrackForceCenterCycles = 0U;
static uint8_t g_TrackForceCenterTimedOut = 0U;

/* Wheel count sums: about 6.9 counts/mm. Differential: 8.7 counts/degree. */
#define GAP_APPROACH_SUM           345L  /* about 50 mm tracking a single straight */
#define GAP_MAX_SUM                1240L /* 180 mm, same envelope as LapTrack */
#define GAP_SCAN_ANGLE             140L  /* about 16 degrees each side */
#define GAP_STRAIGHT_PWM           190
#define GAP_SCAN_PWM               205
#define GAP_EDGE_MEMORY_MS         144U
#define GAP_CORNER_TURN_LIMIT      1050L /* allow the forward sensor bar to cross the exit stripe */
#define GAP_CORNER_TURN_MS         1200U
#define GAP_SCAN_TIMEOUT_MS        3500U
#define GAP_CROSS_TIMEOUT_MS       2200U
#define GAP_WHITE_MS               12U
#define GAP_CORNER_SCAN            410L  /* about 47 degrees toward a recent edge */
#define GAP_ALIGN_WINDOW           28L

typedef enum { GAP_IDLE, GAP_SCAN_FIRST, GAP_SCAN_OTHER, GAP_ALIGN, GAP_SEEK, GAP_CROSS, GAP_TURN_TO_LINE, GAP_CAPTURE, GAP_EDGE_TURN } GapPhase;
static struct {
    GapPhase phase;
    uint8_t white, allowCross, seenLine, retried;
    int8_t edge, hint, innerSide;
    uint8_t lastMask;
    uint32_t maskSince;
    uint32_t edgeAt, whiteAt, observed, started, innerAt;
    int8_t cornerSide; /* +1 left, -1 right, like gap.hint */
    uint32_t cornerAt;
    int32_t approach, yaw, travel, bearing;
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
typedef enum {
    FIND_ENTRY, SELECT_ENTRY, ON_HEXAGON, FIND_EXIT, SELECT_EXIT,
    ON_OUTER_LINE, JUNCTION_LOST, REJOIN_EXIT
} RoutePhase;

static struct {
    RoutePhase phase;
    int8_t side, candidate, confirmed, leftSign, rightSign;
    uint8_t armed, centered, corners, sawCorner, noPulse;
    int8_t broadSide;
    int32_t broadTravel, lastStep, startOffset, entryRunup;
    uint32_t observed;
    uint32_t first, last, confirmedAt, started, lastPulse;
    int32_t leftCalibration, rightCalibration, travel, yaw, leg, legYaw, legAverage;
} route;

void Track_Control_ForwardDeltas(const Encoder_Sample_t *enc, int *left, int *right)
{
    *left = *right = 0;
    if (route.leftSign && route.rightSign) {
        *left = route.leftSign * enc->LeftDelta;
        *right = route.rightSign * enc->RightDelta;
    }
}

uint8_t Track_Control_OnMainLine(void)
{
    return gap.phase == GAP_IDLE && (route.phase == FIND_ENTRY || route.phase == ON_OUTER_LINE);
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
    /* Ordinary line steering on 3S: keep a forward command on the inner
       wheel and soften the outer wheel. Gap search keeps its signed commands. */
    if (!mainLine && gap.phase == GAP_IDLE &&
        (state->TrackState == TRACK_STATE_TURN_LEFT || state->TrackState == TRACK_STATE_TURN_RIGHT) &&
        ((leftPwm == 0 && rightPwm > 0) || (rightPwm == 0 && leftPwm > 0))) {
        int16_t outer = (int16_t)((leftPwm + rightPwm) * 2 / 3);
        int16_t inner = (int16_t)(outer / 3);
        leftPwm = leftPwm ? outer : inner;
        rightPwm = rightPwm ? outer : inner;
    }
    leftPwm = Track_ClampCommand(leftPwm);
    rightPwm = Track_ClampCommand(rightPwm);
    state->SpeedLoop.LeftTarget = leftPwm;
    state->SpeedLoop.RightTarget = rightPwm;
    state->SpeedLoop.BalanceCorrection = (int16_t)(leftPwm - rightPwm);
    if (state->TrackState == TRACK_STATE_LOST && leftPwm <= 0 && rightPwm > 0)
        state->TrackState = TRACK_STATE_TURN_LEFT;
    if (state->TrackState == TRACK_STATE_LOST && rightPwm <= 0 && leftPwm > 0)
        state->TrackState = TRACK_STATE_TURN_RIGHT;

    Motor_SetSpeed(leftPwm, rightPwm);
}

/* LINE uses the original signed wheel commands. The adjustable-speed
   menus retain their own steering curve in Track_SetPwm. */
static void Track_TurnWheels(Car_ControlState_t *state, int left, int16_t inner, int16_t outer)
{
    if (!mainLine) inner = 0;
    Track_SetPwm(state, left ? inner : outer, left ? outer : inner);
}

static void Track_Stop(Car_ControlState_t *state)
{
    state->SpeedLoop.LeftTarget = 0;
    state->SpeedLoop.RightTarget = 0;
    state->SpeedLoop.BalanceCorrection = 0;
    Motor_Stop();
}

void Track_Control_Reset(Car_ControlState_t *state, uint16_t speed)
{
    if (state == 0)
    {
        return;
    }

    mainLine = 0;
    cruisePwm = speed < TRACK_SPEED_MIN || speed > TRACK_SPEED_MAX ? TRACK_SPEED_DEFAULT : (int16_t)speed;
    leavingBend = 0;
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

void Track_Control_ResetLine(Car_ControlState_t *state)
{
    if (!state) return;
    Track_Control_Reset(state, 260U);
    mainLine = 1;
}

Track_RouteStatus_t Track_Control_RouteStatus(void)
{
    switch (route.phase) {
    case SELECT_ENTRY: case SELECT_EXIT: case REJOIN_EXIT: return TRACK_ROUTE_JUNCTION;
    case ON_OUTER_LINE: return TRACK_ROUTE_EXITED;
    case JUNCTION_LOST: return route.noPulse ? TRACK_ROUTE_NO_PULSE : TRACK_ROUTE_FAILED;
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
    route.observed = now;
    if (!route.armed || gap.phase != GAP_IDLE ||
        (route.phase != FIND_ENTRY && route.phase != FIND_EXIT)) return;
    if (route.phase == FIND_ENTRY && route.entryRunup >= 420L) {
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
    if (!side) {
        /* A fading spur can leave just the trunk for one fast sample. */
        if (!(mainLine && route.phase == FIND_ENTRY && (bits == 4U || bits == 6U || bits == 12U) &&
              now - route.last <= 6U)) route.candidate = 0;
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

static uint8_t Ring_NoPulse(Car_ControlState_t *state)
{
    route.noPulse = 1;
    return Ring_Fail(state);
}

/* At a late exit, position the bar over the outer visible stripe. Keep
   selecting that branch until the center is over a single line again. */
static uint8_t Ring_RejoinExit(Car_ControlState_t *state, uint8_t bits, int32_t step)
{
    int trim;
    if ((bits & 4U) && !(bits & 17U) && step > 0) {
        if (++route.centered >= 2U) {
            route.phase = ON_OUTER_LINE;
            route.travel = 0;
            Track_ClearSteering(state);
            return 0;
        }
    } else route.centered = 0;
    trim = 2 * Ring_Stripe(bits, -route.side);
    state->TrackState = TRACK_STATE_CROSSROAD;
    Track_SetPwm(state, (int16_t)(185 - trim), (int16_t)(185 + trim));
    return 1;
}

/* A live stripe and moving wheels can outlast the estimated branch length.
   Drop an unconfirmed route hypothesis without declaring an exit or a lap. */
static uint8_t Ring_Timeout(Car_ControlState_t *state, uint8_t bits, uint32_t now, int32_t step)
{
    uint8_t stripe = bits;
    if (now - route.lastPulse > 700U) return Ring_NoPulse(state);
    if (!bits) return Ring_Fail(state);
    while (!(stripe & 1U)) stripe >>= 1;
    /* A missed vertex can leave the counter one short at the physical exit.
       Require a late leg and two separate stripes before choosing the outer one. */
    if (route.phase == SELECT_EXIT || route.phase == FIND_EXIT ||
        (route.phase == ON_HEXAGON && route.corners == 4U && route.leg >= RING_MIN_LEG &&
         (stripe & (stripe + 1U)))) {
        route.phase = REJOIN_EXIT;
        route.centered = route.armed = 0;
        route.candidate = route.confirmed = route.broadSide = 0;
        route.startOffset = route.broadTravel = 0;
        Track_ClearSteering(state);
        return Ring_RejoinExit(state, bits, step);
    }
    route.phase = FIND_ENTRY;
    route.armed = route.centered = route.corners = route.sawCorner = 0;
    route.broadSide = route.candidate = route.confirmed = 0;
    route.startOffset = route.broadTravel = route.entryRunup = 0;
    Track_ClearSteering(state);
    return 0;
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
    if (route.phase == FIND_ENTRY && route.entryRunup < 420L && step > 0) route.entryRunup += step;
    route.lastStep = Ring_Limit(step, 0, 160);
    delta = dr - dl;
    if (route.phase == REJOIN_EXIT) {
        if (now - route.lastPulse > 700U) return Ring_NoPulse(state);
        return Ring_RejoinExit(state, bits, step);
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
        route.legYaw += route.side * delta;
        if (route.leg > RING_MAX_LEG || now - route.lastPulse > 700U ||
            now - route.started > 12000U) return Ring_Timeout(state, bits, now, step);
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
    if (now - route.started > 4200U || now - route.lastPulse > 700U ||
        route.travel > RING_BRANCH_MAX) return Ring_Timeout(state, bits, now, step);
    isExit = route.phase == SELECT_EXIT;
    /* If the outside probe is all that still sees the chosen branch, use
       the normal corner PWM immediately. Keep measuring the turn so that
       reacquiring a shallow ring branch can still finish the entry. */
    if (!isExit && bits == (route.side > 0 ? 16U : 1U)) {
        state->TrackState = route.side > 0 ? TRACK_STATE_TURN_LEFT : TRACK_STATE_TURN_RIGHT;
        Track_TurnWheels(state, route.side > 0, -120, TRACK_FORCE_CENTER_OUTER_PWM);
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


/* Called from the LINE fast sensor poll as well as from the motor tick.
   A hit changes the motor command in the sample that first sees it. */
static void Gap_FollowHit(Car_ControlState_t *state, uint32_t now, uint8_t bits)
{
    int16_t trim;
    int side = (route.phase == SELECT_EXIT || route.phase == REJOIN_EXIT) ? -route.side : 1;
    uint8_t outer = side > 0 ? 16U : 1U;
    uint8_t inner = side > 0 ? 8U : 2U;
    if (!(bits & 4U) || ((bits & outer) && !(bits & inner))) {
        if (gap.phase != GAP_TURN_TO_LINE) {
            gap.phase = GAP_TURN_TO_LINE;
            gap.started = now;
            gap.yaw = 0;
        }
        gap.hint = Ring_Stripe(bits, side) > 0 ? 1 : -1;
        state->TrackState = gap.hint > 0 ? TRACK_STATE_TURN_LEFT : TRACK_STATE_TURN_RIGHT;
        Track_TurnWheels(state, gap.hint > 0, -120, TRACK_FORCE_CENTER_OUTER_PWM);
        return;
    }
    gap.phase = GAP_CAPTURE;
    gap.started = now;
    gap.travel = 0;
    /* Center or a contiguous center stripe is already under the bar. */
    gap.bearing = ((bits & 8U) ? 25 : 0) - ((bits & 2U) ? 25 : 0);
    trim = (int16_t)(2 * gap.bearing);
    state->TrackState = TRACK_STATE_CENTER;
    Track_SetPwm(state, 165 - trim, 165 + trim);
}

/* Return the steering cue in sensor spacings, negative on the left. */
static int Track_ProbeOffset(uint8_t bits)
{
    /* React on the fast poll when the outer pair first sees a continuous
       bend. Separated fork stripes and wide crossing marks stay with the
       existing junction detector. */
    if (!mainLine && gap.phase == GAP_IDLE && (route.phase == FIND_ENTRY || route.phase == ON_HEXAGON ||
                                  route.phase == ON_OUTER_LINE)) {
        if (bits == 24U || bits == 3U) return bits == 24U ? -2 : 2;
        if (bits == 28U || bits == 7U) return bits == 28U ? -1 : 1;
    }
    switch (bits) {
    case 16U: return -2;
    case 8U:  return -1;
    case 2U:  return 1;
    case 1U:  return 2;
    default:  return 0;
    }
}

static void Track_CorrectProbe(Car_ControlState_t *state, int offset)
{
    int outerProbe = offset == -2 || offset == 2;
    int16_t outer = outerProbe ? TRACK_FORCE_CENTER_OUTER_PWM : 330;
    state->Track.LastDirection = offset < 0 ? -1 : 1;
    state->TrackState = offset < 0 ? TRACK_STATE_TURN_LEFT : TRACK_STATE_TURN_RIGHT;
    Track_TurnWheels(state, offset < 0, outerProbe ? -120 : 65, outer);
}

/* Keep cruise speed as the stripe moves across the middle three probes.
   Positive correction steers right. Both polls use the same wheel pair. */
static int Track_FollowStraight(Car_ControlState_t *state, uint8_t bits)
{
    int correction;
    if (!mainLine || !Track_Control_OnMainLine()) return 0;
    switch (bits) {
    case 4U: case 14U: correction = 0; break;
    case 12U: correction = -LINE_CENTER_CORRECTION; break;
    case 6U:  correction = LINE_CENTER_CORRECTION; break;
    case 8U:  correction = -LINE_INNER_CORRECTION; break;
    case 2U:  correction = LINE_INNER_CORRECTION; break;
    default: return 0;
    }
    /* A brief adjacent hit while the center is still black is common on
       straight tape. A single inner probe with no center needs immediate steering. */
    if ((bits & 4U) && gap.observed - gap.maskSince < LINE_NEAR_CENTER_MS) correction = 0;
    Track_ClearSteering(state);
    if (correction < 0) {
        state->Track.LastDirection = -1;
        state->TrackState = TRACK_STATE_TURN_LEFT;
    } else if (correction > 0) {
        state->Track.LastDirection = 1;
        state->TrackState = TRACK_STATE_TURN_RIGHT;
    } else {
        state->TrackState = TRACK_STATE_CENTER;
    }
    Track_SetPwm(state, cruisePwm + LINE_LEFT_TRIM_PWM + correction, cruisePwm - correction);
    return 1;
}

void Track_Control_Observe(Car_ControlState_t *state, uint32_t now, uint8_t bits)
{
    uint32_t interval = now - gap.observed;
    int offset = Track_ProbeOffset(bits);
    int8_t inner = bits == 8U ? -1 : (bits == 2U ? 1 : 0);
    int side = 0;
    if (!state || route.phase == JUNCTION_LOST) return;
    Ring_Observe(now, bits);
    if (bits != gap.lastMask || interval > 8U) {
        gap.lastMask = bits;
        gap.maskSince = now;
    }
    gap.observed = now;
    if (!bits) {
        if (!gap.white || interval > 40U) gap.whiteAt = now;
        gap.white = 1;
        gap.innerSide = 0;
        return;
    }
    gap.seenLine = 1;
    gap.white = 0;
    if (inner != gap.innerSide) { gap.innerAt = now; gap.innerSide = inner; }
    /* On a straight gap even one inner probe may be the last to leave the
       tape. Require the usual 12 ms confirmation for this weaker cue. */
    if ((bits & 16U) && !(bits & 3U)) side = 1;
    else if ((bits & 1U) && !(bits & 24U)) side = -1;
    else if (inner && now - gap.innerAt >= GAP_WHITE_MS) side = -inner;
    if (side) {
        gap.cornerSide = side;
        gap.cornerAt = now;
    } else if ((bits & 17U) == 17U || (inner && gap.cornerSide == inner)) {
        gap.cornerSide = 0;
    }
    if (gap.phase == GAP_IDLE) {
        /* At entry the junction controller owns the wheels: the trunk can
           remain visible on the opposite side while the branch is acquired. */
        if (!(mainLine && route.phase == SELECT_ENTRY) && !Track_FollowStraight(state, bits)) {
            if (offset) {
                Track_FollowBase(now, 1);
                g_TrackForceCenterDirection = offset < 0 ? -1 : 1;
                Track_CorrectProbe(state, offset);
            } else if ((bits & 4U) && g_TrackForceCenterDirection) {
                int16_t base = Track_FollowBase(now, 0);
                Track_ClearSteering(state);
                state->TrackState = TRACK_STATE_CENTER;
                Track_SetPwm(state, base, base);
            }
        }
        if (inner && now - gap.innerAt < 12U) return;
        if ((bits & 16U) && !(bits & 1U)) gap.edge = -1;
        else if ((bits & 1U) && !(bits & 16U)) gap.edge = 1;
        else if (inner) gap.edge = inner;
        else return;
        gap.edgeAt = now;
        gap.approach = 0;
    } else {
        if (gap.phase != GAP_CAPTURE || !(bits & 4U)) Gap_FollowHit(state, now, bits);
        if (offset) Track_CorrectProbe(state, offset);
    }
}

static void Gap_Pivot(Car_ControlState_t *state, int side)
{
    state->TrackState = side > 0 ? TRACK_STATE_TURN_LEFT : TRACK_STATE_TURN_RIGHT;
    Track_SetPwm(state, (int16_t)(-side * GAP_SCAN_PWM), (int16_t)(side * GAP_SCAN_PWM));
}

static uint8_t Gap_Rejoin(Car_ControlState_t *state)
{
    memset(&gap, 0, sizeof(gap));
    gap.seenLine = 1U;
    Track_ClearSteering(state);
    return 0; /* Run the live stripe through the normal steering on this tick. */
}

static void Gap_StartSearch(uint32_t now)
{
    gap.phase = GAP_SCAN_FIRST;
    if (gap.cornerSide && gap.whiteAt - gap.cornerAt <= GAP_EDGE_MEMORY_MS) {
        gap.phase = GAP_EDGE_TURN;
        gap.hint = gap.cornerSide;
        gap.allowCross = 0;
    }
    gap.cornerSide = 0;
    gap.bearing = gap.travel = gap.yaw = 0;
    gap.started = now;
}

static uint8_t Track_CheckGap(Car_ControlState_t *state, uint32_t now, uint8_t bits)
{
    int32_t dl = route.leftSign * (int32_t)state->Encoder.LeftDelta;
    int32_t dr = route.rightSign * (int32_t)state->Encoder.RightDelta;
    int32_t error, trim;
    if (gap.phase == GAP_IDLE) {
        if (!gap.seenLine || !route.leftSign || !route.rightSign) {
            state->TrackState = TRACK_STATE_LOST;
            Track_Stop(state);
            return 1;
        }
        if (now - gap.whiteAt < GAP_WHITE_MS) {
            /* Carry the preceding command for a brief sensor dropout. */
            return 1;
        }
        gap.hint = now - gap.edgeAt <= GAP_EDGE_MEMORY_MS ? -gap.edge : 0;
        if (!gap.hint && gap.approach < GAP_APPROACH_SUM) gap.hint = -g_TrackForceCenterDirection;
        gap.allowCross = !gap.hint && gap.approach >= GAP_APPROACH_SUM &&
                         (route.phase == FIND_ENTRY || route.phase == ON_OUTER_LINE);
        if (!gap.hint && (route.phase == ON_HEXAGON || route.phase == SELECT_ENTRY ||
                         route.phase == SELECT_EXIT || route.phase == FIND_EXIT)) gap.hint = route.side;
        if (!gap.hint && route.phase == REJOIN_EXIT) gap.hint = -route.side;
        Gap_StartSearch(now);
        Track_ClearSteering(state);
    } else {
        gap.yaw += dr - dl;
    }

    if (gap.phase == GAP_TURN_TO_LINE) {
        if (gap.yaw * gap.hint > 930L || now - gap.started >= 1500U) {
            if (now - route.lastPulse > 700U) return Ring_NoPulse(state);
            if (bits) return Gap_Rejoin(state);
            if (now - gap.whiteAt < GAP_WHITE_MS) return 1;
            return Ring_Fail(state);
        }
        return 1; /* The fast observer takes over when the center sees black. */
    }
    if (gap.phase == GAP_CROSS) {
        gap.travel += dl + dr;
        if (gap.travel >= GAP_MAX_SUM || now - gap.started >= GAP_CROSS_TIMEOUT_MS)
            return Ring_Fail(state);
        trim = Ring_Limit(gap.yaw, -65L, 65L);
        state->TrackState = TRACK_STATE_LOST;
        Track_SetPwm(state, (int16_t)(GAP_STRAIGHT_PWM + trim), (int16_t)(GAP_STRAIGHT_PWM - trim));
        return 1;
    }
    if (gap.phase == GAP_CAPTURE && !bits && now - gap.whiteAt >= GAP_WHITE_MS) {
        if (gap.retried) return Ring_Fail(state);
        gap.retried = 1;
        if (gap.bearing) gap.hint = gap.bearing > 0 ? 1 : -1;
        gap.allowCross = 0;
        Gap_StartSearch(now);
    }
    if (gap.phase == GAP_CAPTURE) {
        if (bits) {
            int side = (route.phase == SELECT_EXIT || route.phase == REJOIN_EXIT) ? -route.side : 1;
            gap.bearing = Ring_Stripe(bits, side);
            if ((bits & 4U) && gap.travel > 200L) return Gap_Rejoin(state);
            gap.travel += dl + dr;
        }
        if (now - gap.started > 1000U && bits) {
            if (now - route.lastPulse > 700U) return Ring_NoPulse(state);
            return Gap_Rejoin(state);
        }
        trim = Ring_Limit(2 * gap.bearing, -180L, 180L);
        state->TrackState = TRACK_STATE_CENTER;
        Track_SetPwm(state, (int16_t)(165 - trim), (int16_t)(165 + trim));
        return 1;
    }
    if (gap.phase == GAP_EDGE_TURN) {
        if (gap.hint * gap.yaw < GAP_CORNER_TURN_LIMIT && now - gap.started < GAP_CORNER_TURN_MS) {
            Track_CorrectProbe(state, -2 * gap.hint);
            return 1;
        }
        /* Still white. Sweep across the original heading; the angle already
           covered on the known side counts toward the scan. */
        gap.phase = GAP_SCAN_FIRST;
        gap.hint = 0;
        gap.started = now;
    }
    if (now - gap.started >= GAP_SCAN_TIMEOUT_MS) return Ring_Fail(state);
    if (gap.phase == GAP_SCAN_FIRST) {
        if (gap.yaw < (gap.hint > 0 ? GAP_CORNER_SCAN : GAP_SCAN_ANGLE)) {
            Gap_Pivot(state, 1);
            return 1;
        }
        gap.phase = GAP_SCAN_OTHER;
    }
    if (gap.phase == GAP_SCAN_OTHER) {
        if (-gap.yaw < (gap.hint < 0 ? GAP_CORNER_SCAN : GAP_SCAN_ANGLE)) {
            Gap_Pivot(state, -1);
            return 1;
        }
        gap.phase = GAP_ALIGN;
        gap.bearing = 0;
    }
    if (gap.phase == GAP_ALIGN) {
        error = -gap.yaw;
        if (error > GAP_ALIGN_WINDOW || error < -GAP_ALIGN_WINDOW) {
            trim = Ring_Limit(error * 2 - (dr - dl), -GAP_SCAN_PWM, GAP_SCAN_PWM);
            if (error > 0 && trim < 90) trim = 90;
            if (error < 0 && trim > -90) trim = -90;
            state->TrackState = error > 0 ? TRACK_STATE_TURN_LEFT : TRACK_STATE_TURN_RIGHT;
            Track_SetPwm(state, (int16_t)-trim, (int16_t)trim);
            return 1;
        }
        if (dr - dl > 12 || dr - dl < -12) {
            Track_Stop(state);
            return 1;
        }
        if (gap.allowCross) {
            gap.phase = GAP_CROSS;
            gap.started = now;
            gap.travel = 0;
            state->TrackState = TRACK_STATE_LOST;
            Track_SetPwm(state, GAP_STRAIGHT_PWM, GAP_STRAIGHT_PWM);
            return 1;
        }
        if (!gap.hint) return Ring_Fail(state);
        gap.phase = GAP_SEEK;
        gap.started = now;
    }
    /* No hit in the scan arc; continue looking toward the last edge. */
    if (gap.yaw * gap.hint > 930L || now - gap.started >= 1500U) return Ring_Fail(state);
    state->TrackState = gap.hint > 0 ? TRACK_STATE_TURN_LEFT : TRACK_STATE_TURN_RIGHT;
    Track_TurnWheels(state, gap.hint > 0, -120, TRACK_FORCE_CENTER_OUTER_PWM);
    return 1;
}


void Track_Control_RunMask(Car_ControlState_t *state, uint32_t now, uint8_t bits)
{
    int offset = Track_ProbeOffset(bits);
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
    Track_Control_Observe(state, now, bits);
    Track_SampleEncoder(state);
    if (route.phase == JUNCTION_LOST) { Ring_Fail(state); return; }
    if (state->Encoder.LeftDelta || state->Encoder.RightDelta) route.lastPulse = now;
    if (!bits || gap.phase != GAP_IDLE) {
        if (route.phase == REJOIN_EXIT) route.centered = 0;
        if (Track_CheckGap(state, now, bits)) {
            int32_t dl = route.leftSign * (int32_t)state->Encoder.LeftDelta;
            int32_t dr = route.rightSign * (int32_t)state->Encoder.RightDelta;
            /* Keep the ring odometry in step while search owns the motors.
               Scan has its own timeout. Its samples cannot confirm an exit. */
            if (route.phase == ON_HEXAGON || route.phase == FIND_EXIT) {
                route.leg += dl + dr;
                route.legYaw += route.side * (dr - dl);
                if (gap.hint == route.side && route.leg >= RING_MIN_LEG) route.sawCorner = 1;
            } else if (route.phase == SELECT_ENTRY || route.phase == SELECT_EXIT) {
                route.travel += dl + dr;
                route.yaw += dr - dl;
            }
            return;
        }
    }
    if (Track_RunJunction(state, now, bits)) {
        gap.approach = 0;
        if (route.phase != JUNCTION_LOST && !(mainLine && route.phase == SELECT_ENTRY) && offset)
            Track_CorrectProbe(state, offset);
        return;
    }
    if ((bits & 4U) && !(bits & 17U) &&
        state->SpeedLoop.LeftTarget > 0 && state->SpeedLoop.RightTarget > 0 &&
        route.leftSign * (int32_t)state->Encoder.LeftDelta > 0 &&
        route.rightSign * (int32_t)state->Encoder.RightDelta > 0) {
        if (gap.approach < GAP_APPROACH_SUM)
            gap.approach += state->SpeedLoop.LeftSpeed + state->SpeedLoop.RightSpeed;
    } else if (!gap.innerSide || now - gap.innerAt >= 12U) gap.approach = 0;

    if (Track_FollowStraight(state, bits)) return;
    if (offset) {
        Track_CorrectProbe(state, offset);
        return;
    }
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
            Track_TurnWheels(state, g_TrackForceCenterDirection < 0, -100, TRACK_CENTER_SEARCH_OUTER_PWM);
        }
        else
        {
            state->TrackState = (blackCount == 0) ? TRACK_STATE_LOST :
                                ((g_TrackForceCenterDirection < 0) ? TRACK_STATE_TURN_LEFT : TRACK_STATE_TURN_RIGHT);
            Track_TurnWheels(state, g_TrackForceCenterDirection < 0, -120, TRACK_FORCE_CENTER_OUTER_PWM);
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
        else Track_TurnWheels(state, state->Track.LastDirection < 0, -200, TRACK_LOST_SEARCH_PWM);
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
        Track_TurnWheels(state, 1, -200, TRACK_PIVOT_OUTER_PWM);
        return;
    }
    if (position >= 150)
    {
        state->Track.ErrorLast = position;
        state->Track.ErrorIntegral = 0;
        state->TrackState = TRACK_STATE_TURN_RIGHT;
        state->Track.LastDirection = 1;
        Track_TurnWheels(state, 0, -200, TRACK_PIVOT_OUTER_PWM);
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

    basePwm = (int16_t)(Track_FollowBase(now, absPosition > TRACK_CENTER_DEADBAND) -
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
