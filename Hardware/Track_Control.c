#include "Track_Control.h"
#include "Encoder.h"
#include "Motor.h"
#include "Track.h"
#include "App_Config.h"
#include "CarBoard.h"
#include <string.h>

/* Five-sensor centroid steering with discrete PID and differential PWM. */
#define TRACK_BASE_PWM             260
#define TRACK_CROSSING_PWM         205
/* Steering commands are expressed in the former 7.4 V drive scale. */
#define TRACK_REFERENCE_MV         7400L
#define TRACK_PACK_MV              11100L
#define TRACK_STRAIGHT_CONFIRM     3U    /* narrow samples before using the straight PWM */
#define TRACK_BASE_SLEW            4000  /* LINK8.0 mode: no ramp */
#define TRACK_CUT_DECAY            4     /* speed cut release per cycle */
#ifndef TRACK_CORR_SLEW
#define TRACK_CORR_SLEW            4000  /* LINK8.0 mode: no slew limit */
#endif
#ifndef TRACK_POS_FILTER_DIV
#define TRACK_POS_FILTER_DIV       1     /* LINK8.0 mode: no EMA */
#endif
#define TRACK_STRAIGHT_OUTPUT_PWM  260L  /* LINK8.0 mode: same as the base, no jump */
#define TRACK_STRAIGHT_PWM         ((TRACK_STRAIGHT_OUTPUT_PWM * TRACK_PACK_MV + TRACK_REFERENCE_MV / 2) / TRACK_REFERENCE_MV)
#define TRACK_SPEED_COUNTS_36MS    40 /* wheel sum, about 161 mm/s */
#define TRACK_MAX_SPEED_CUT        0     /* LINK8.0 mode: no straight speed cut */
#define TRACK_STRAIGHT_LEFT_TRIM   4
#define TRACK_TRIM_DISTANCE        550L /* about 80 mm on the center probe */
#define TRACK_PWM_MIN              0
#define TRACK_PWM_MAX              520
/* PID gains use a 1000x fixed-point scale; loop period is approximately 20 ms. */
#ifndef TRACK_PID_SCALE
#define TRACK_PID_SCALE            1000L
#endif
#ifndef TRACK_PID_KP
#define TRACK_PID_KP               1300L
#endif
#ifndef TRACK_PID_KI
#define TRACK_PID_KI               2L
#endif
#ifndef TRACK_PID_KD
#define TRACK_PID_KD               200L
#endif
#define TRACK_PID_INTEGRAL_LIMIT   10000
#define TRACK_TURN_SLOWDOWN        35
#define TRACK_TURN_BASE_MIN        180
#ifndef TRACK_CENTER_DEADBAND
#define TRACK_CENTER_DEADBAND      15
#endif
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
static uint32_t lastEncoderAt;
static int16_t straightSpeedCut;

/* Wheel count sums: about 6.9 counts/mm. Differential: 8.7 counts/degree. */
#define GAP_MAX_SUM                1240L /* 180 mm */
#define GAP_STRAIGHT_PWM           190
#define GAP_CROSS_TIMEOUT_MS       2200U
#define GAP_EDGE_MEMORY_MS         144U
#define GAP_WHITE_MS               12U

typedef enum { GAP_IDLE, GAP_CROSS, GAP_SEEK, GAP_TURN_TO_LINE, GAP_CAPTURE } GapPhase;
static struct {
    GapPhase phase;
    uint8_t white, seenLine, firstTick, centered;
    int8_t edge, hint, shoulder;
    uint32_t shoulderFirst, edgeAt, shoulderAt, whiteAt, observed, started;
    int32_t yaw, travel, bearing, sideTurn;
    int8_t trackSide, pairSide;
    int16_t captureTrim;
    uint32_t sideSince, captureAt, hitSince, centerSince, pairSince;
    int32_t lastLineTravel;
    uint8_t hitActive, centerActive;
} gap;

/* PDF dimensions: 18 mm stripe, 440/500 mm side, 120 degree interior.
   Axle 145 mm, wheel circumference 150.8 mm, 520 counts/revolution.
   Lengths are sums of both wheel counts (6.90/mm), yaw is right minus
   left wheel counts (8.73/degree). Ring side is +1 on the car's left. */
#define RING_HALF_ANGLE       262L
#define RING_MIN_LEG         1650L  /* 239 mm, excludes small corrections */
#define RING_MAX_LEG         5000L  /* 725 mm, includes turn-in/out */
#define RING_CLEAR_SUM        970L  /* 141 mm from first fork observation */
#define CROSS_CLEAR_MS        120U
#define RING_BRANCH_MAX      2100L
#define RING_VERTEX_ANGLE     523L  /* 60 degrees: island joins at a vertex */
/* Sides to drive before leaving the island: 5 = hexagon (360 deg in six
   legs), 7 = octagon. */
#ifndef RING_CORNERS
#define RING_CORNERS 5U
#endif

#ifndef RING_ENTRY_SIDE
#define RING_ENTRY_SIDE      (-1)
#endif
typedef enum {
    FIND_ENTRY, SELECT_ENTRY, ON_HEXAGON, FIND_EXIT, SELECT_EXIT,
    ON_OUTER_LINE, JUNCTION_LOST, REJOIN_EXIT
} RoutePhase;

static struct {
    RoutePhase phase;
    int8_t side, candidate, confirmed, leftSign, rightSign;
    uint8_t armed, centered, corners, sawCorner, noPulse, spurSamples;
    uint8_t crossing, fullBarBefore, inferredCorner, centerOnly, straightTrim;
    uint32_t crossAt;
    int32_t ringTravel, straightTravel, straightLead;
    int8_t broadSide, approachPosition;   /* last narrow stripe, in half probe spacings */
    uint32_t approachAt;
    int32_t broadTravel, lastStep, startOffset, entryRunup, approachWindow, approachYaw;
    uint32_t observed;
    uint32_t first, last, confirmedAt, started, lastPulse;
    int32_t leftCalibration, rightCalibration, travel, yaw, leg, legYaw, legAverage;
    uint32_t failedAt;         /* when a junction attempt gave up */
    uint32_t blankSince;       /* first sample of a fully blank bar */
    uint8_t symSamples;        /* 3 ms samples of the widening before a vertex */
    uint32_t symAt;            /* start of the symmetric widening before a vertex */
    int32_t symTravel;
    uint8_t vertex;            /* this entry was a bare island vertex (60 deg) */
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

static int16_t g_baseCmd = TRACK_BASE_PWM;
static int16_t g_corrCmd = 0;
static int32_t posFiltered = 0;
static uint8_t g_straightRun = 0U;

/* One call per motor cycle. The base speed follows the straight/curve target
   through a slew limit so a single widened sample cannot step the PWM by 130. */
static int16_t Track_UpdateBase(uint8_t bits)
{
    int16_t target;

    if ((bits & 4U) && !(bits & 17U) && Track_Control_OnMainLine()) {
        if (g_straightRun < 255U) ++g_straightRun;
    } else {
        g_straightRun = 0U;
    }
    target = (g_straightRun >= TRACK_STRAIGHT_CONFIRM) ? TRACK_STRAIGHT_PWM : TRACK_BASE_PWM;
    if (g_baseCmd < target) {
        g_baseCmd = (int16_t)(g_baseCmd + TRACK_BASE_SLEW);
        if (g_baseCmd > target) g_baseCmd = target;
    } else if (g_baseCmd > target) {
        g_baseCmd = (int16_t)(g_baseCmd - TRACK_BASE_SLEW);
        if (g_baseCmd < target) g_baseCmd = target;
    }
    return g_baseCmd;
}

static uint8_t Track_OnStraight(void)
{
    return (uint8_t)(g_straightRun >= TRACK_STRAIGHT_CONFIRM);
}

static int16_t Track_FollowBase(uint8_t bits)
{
    (void)bits;
    return g_baseCmd;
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

static void Track_SampleEncoder(Car_ControlState_t *state, uint32_t now, uint8_t bits)
{
    Encoder_Sample_t encoder = Encoder_GetSampleAndClear();
    uint32_t elapsed = now - lastEncoderAt;
    int left, right, excess;
    lastEncoderAt = now;
    state->Encoder = encoder;
    state->SpeedLoop.LeftSpeed = (encoder.LeftDelta < 0) ? (int16_t)(-encoder.LeftDelta) : encoder.LeftDelta;
    state->SpeedLoop.RightSpeed = (encoder.RightDelta < 0) ? (int16_t)(-encoder.RightDelta) : encoder.RightDelta;
    Track_Control_ForwardDeltas(&encoder, &left, &right);
    if (elapsed < 12U || elapsed > 100U || left <= 0 || right <= 0 ||
        !(bits & 4U) || (bits & 17U) || !Track_Control_OnMainLine() ||
        state->SpeedLoop.LeftTarget <= 0 || state->SpeedLoop.RightTarget <= 0) {
        if (straightSpeedCut > 0) {
            straightSpeedCut -= TRACK_CUT_DECAY;
            if (straightSpeedCut < 0) straightSpeedCut = 0;
        }
        return;
    }
    excess = (left + right) * 36 / (int)elapsed - TRACK_SPEED_COUNTS_36MS;
    if (excess < 0) excess = 0;
    if (excess > TRACK_MAX_SPEED_CUT / 2) excess = TRACK_MAX_SPEED_CUT / 2;
    straightSpeedCut = (int16_t)((straightSpeedCut + 2 * excess) / 2);
}

static int16_t Track_PackPwm(int16_t command)
{
    int32_t scaled = (int32_t)Track_ClampCommand(command) * TRACK_REFERENCE_MV;
    return (int16_t)((scaled + (scaled < 0 ? -TRACK_PACK_MV / 2 : TRACK_PACK_MV / 2)) / TRACK_PACK_MV);
}

static void Track_SetPwm(Car_ControlState_t *state, int16_t leftPwm, int16_t rightPwm)
{
    leftPwm = Track_PackPwm(leftPwm);
    rightPwm = Track_PackPwm(rightPwm);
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

static void Seek_Reset(void);
static void Ring_MissionReset(void);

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
    lastEncoderAt = 0;
    straightSpeedCut = 0;
    g_baseCmd = TRACK_BASE_PWM;
    g_corrCmd = 0;
    posFiltered = 0;
    g_straightRun = 0U;
    memset(&route, 0, sizeof(route));
    memset(&gap, 0, sizeof(gap));
    Ring_MissionReset();
    Seek_Reset();
    Encoder_Clear();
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
    g_corrCmd = 0;
    posFiltered = 0;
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

static int8_t Ring_Spur(uint8_t bits, uint32_t now)
{
    /* A separated stripe or a one-sided widening covering both inner probes.
       An ordinary contiguous three-probe elbow does not qualify. */
    switch (bits) {
    case 20: case 18: case 22: case 23: return 1;
    case 5: case 9: case 13: case 29: return -1;
    /* With a displaced approach, both stripes can be off center. Of the
       two clusters, the one nearest the incoming stripe is the main line.
       Require clear separation in distance before naming the other branch. */
    case 26: case 11: case 25: case 19: case 17: case 10:
        if (route.phase == FIND_ENTRY && route.armed && now - route.approachAt <= 120U) {
            int left = !(bits & 16U) ? 2 : (bits & 8U ? 3 : 4);
            int right = bits == 10U ? -2 : (bits & 2U && bits & 1U ? -3 :
                        (bits & 1U ? -4 : -2));
            int dl = left - route.approachPosition;
            int dr = route.approachPosition - right;
            if (dl < 0) dl = -dl;
            if (dr < 0) dr = -dr;
            if (dl + 2 <= dr) return -1;
            if (dr + 2 <= dl) return 1;
        }
        return 0;
    case 30: return route.phase == FIND_EXIT ? 1 : 0;
    case 15: return route.phase == FIND_EXIT ? -1 : 0;
    default: return 0;
    }
}

/* ---------------- plan driven island mission -------------------------
   A vertex island (the hexagons) meets the main line at a bare vertex:
   the two branches leave at 30 degrees, the interior vertices turn 60,
   and six sides bring the car back to the same vertex. Asking the bar to
   confirm every vertex did not survive a wobbling car, so the sensors now
   only have to say one thing: a branch appeared. The mission drives the
   island itself on the wheel encoders, holding the heading of each side
   and turning a measured angle at every vertex. The bar still trims the
   heading while a stripe is under it, so drift cannot accumulate. */
#ifndef RING_EDGE_MM
#define RING_EDGE_MM            460L
#endif
#ifndef RING_EDGE_COUNTS_INIT
#define RING_EDGE_COUNTS_INIT   (RING_EDGE_MM * 69L / 10L)  /* 6.9 counts/mm */
#endif
#ifndef RING_ENTRY_LEAD
#define RING_ENTRY_LEAD         400L   /* 58 mm past the confirmed fork */
#endif
#ifndef RING_ENTER_ANGLE
#define RING_ENTER_ANGLE        262L   /* 30 degrees */
#endif
#ifndef RING_CORNER_ANGLE
#define RING_CORNER_ANGLE       523L   /* 60 degrees */
#endif
#ifndef RING_EXIT_ANGLE
#define RING_EXIT_ANGLE         262L   /* 30 degrees */
#endif
#ifndef RING_EXIT_RUN
#define RING_EXIT_RUN           300L   /* 43 mm straight after the exit vertex */
#endif
#ifndef RING_EXIT_IGNORE_MS
#define RING_EXIT_IGNORE_MS     1200U  /* do not look for a branch right away */
#endif
#ifndef RING_FAIL_IGNORE_MS
#define RING_FAIL_IGNORE_MS     3000U  /* after a failure: get back on the line first */
#endif
#ifndef RING_ENTER_PWM
#define RING_ENTER_PWM          200
#endif
#ifndef RING_EDGE_PWM
#define RING_EDGE_PWM           200
#endif
#ifndef RING_PIVOT_PWM
#define RING_PIVOT_PWM          190
#endif
#ifndef RING_WHITE_LIMIT_MS
#define RING_WHITE_LIMIT_MS     1500U
#endif

typedef enum { RINGSTAGE_NONE, RINGSTAGE_ENTER, RINGSTAGE_EDGE,
               RINGSTAGE_CORNER, RINGSTAGE_EXIT } RingStage;

static struct {
    RingStage stage;
    int8_t side;            /* -1 = the island lies to the car's right */
    uint8_t corners;        /* 60 degree turns already completed */
    uint8_t cornerSeen;
    uint8_t turning;        /* 1 = the entry lead elapsed, 2 = at a vertex */
    uint8_t settled;        /* the stripe has been seen under the bar */
    uint8_t white;
    uint8_t exitAfter;      /* the corner now under way is the way out */
    uint8_t resync;         /* clean stripe samples on the current side */
    int32_t yaw;            /* signed turn since the mission began */
    int32_t progTarget;     /* the heading this stage wants, in counts */
    int32_t leg;            /* travel since the last corner, counts */
    int32_t lead;           /* travel left before the entry turn */
    int32_t edgeLen;        /* measured side length, counts */
    int32_t vertexLeg;      /* travel at the moment the bar fell off */
    uint32_t stageAt;
    uint32_t whiteAt;
    uint32_t ignoreUntil;   /* leave the fork alone once the mission is over */
} ring;

uint8_t Ring_MissionActive(void)
{
    return (uint8_t)(ring.stage != RINGSTAGE_NONE);
}

static void Ring_MissionReset(void)
{
    memset(&ring, 0, sizeof(ring));
    ring.stage = RINGSTAGE_NONE;
    ring.edgeLen = RING_EDGE_COUNTS_INIT;
}

static int32_t Ring_MissionPosition(uint8_t bits)
{
    int i, sum = 0, count = 0;
    for (i = 0; i < 5; ++i) {
        if (bits & (1U << (4 - i))) { sum += (i - 2) * 100; ++count; }
    }
    return count ? sum / count : 0;
}

/* side: -1 the island is to the car's right, +1 to its left.
   lead: counts still to drive straight before the 30 degree turn. */
static void Ring_MissionStart(uint32_t now, int8_t side, int32_t lead)
{
    memset(&ring, 0, sizeof(ring));
    ring.stage = RINGSTAGE_ENTER;
    ring.side = side;
    ring.edgeLen = RING_EDGE_COUNTS_INIT;
    ring.lead = lead;
    ring.progTarget = RING_ENTER_ANGLE;
    ring.stageAt = now;
    route.side = side;
    route.vertex = 1;
    route.phase = SELECT_ENTRY;
    route.armed = 0;
    route.candidate = 0;
    route.crossing = 0;
    route.symAt = 0;
    route.symTravel = 0;
    route.symSamples = 0;
    gap.phase = GAP_IDLE;
}

static void Ring_MissionEnd(Car_ControlState_t *state)
{
    ring.stage = RINGSTAGE_NONE;
    ring.ignoreUntil = CarBoard_Millis() + RING_EXIT_IGNORE_MS;
    route.phase = FIND_ENTRY;
    route.vertex = 0;
    route.armed = 1;
    route.entryRunup = 0;
    route.centered = 0;
    route.corners = 0;
    route.travel = 0;
    route.yaw = 0;
    Track_ClearSteering(state);
}

static uint8_t Ring_MissionFail(Car_ControlState_t *state, uint32_t now)
{
    /* Hand the car back to the ordinary follower instead of parking it in
       the middle of the island: the lost seek logic can still find a stripe
       from here, a stopped car cannot. */
    ring.stage = RINGSTAGE_NONE;
    ring.ignoreUntil = now + RING_FAIL_IGNORE_MS;
    route.failedAt = now;
    route.phase = FIND_ENTRY;
    route.vertex = 0;
    route.armed = 1;
    route.entryRunup = 0;
    Track_ClearSteering(state);
    return 0;
}

static uint8_t Ring_Mission(Car_ControlState_t *state, uint32_t now, uint8_t bits)
{
    int32_t dl = (int32_t)state->Encoder.LeftDelta;
    int32_t dr = (int32_t)state->Encoder.RightDelta;
    int32_t step, delta, prog, err, steer, line, base, pos;
    int8_t dir = (int8_t)(-ring.side);
    uint8_t narrow = (uint8_t)((bits & 4U) && !(bits & 17U));

    /* Both deltas are signed: a pivot runs one wheel backwards and that
       travel is exactly half of the measured turn. */
    step = ((dl < 0) ? -dl : dl) / 2 + ((dr < 0) ? -dr : dr) / 2;
    delta = dr - dl;
    ring.yaw += delta;
    prog = ring.side * ring.yaw;
    ring.leg += step;
    if (!bits) {
        if (!ring.white) { ring.white = 1; ring.whiteAt = now; }
    } else {
        ring.white = 0;
    }

    switch (ring.stage) {
    case RINGSTAGE_ENTER:
        if (!ring.turning) {
            /* Still on the main line, counting down to the vertex. */
            pos = Ring_MissionPosition(bits);
            steer = narrow ? pos * 45 / 100 : (bits ? pos * 70 / 100 : 0);
            if (steer > 110) steer = 110;
            if (steer < -110) steer = -110;
            Track_SetPwm(state, (int16_t)(RING_ENTER_PWM + steer),
                         (int16_t)(RING_ENTER_PWM - steer));
            state->TrackState = TRACK_STATE_CENTER;
            if (ring.leg >= ring.lead || bits == 31U) {
                /* Measure the entry turn from where the wheels are now, not
                   from where the mission started: following the main line
                   already put a few degrees on the counter. */
                ring.turning = 1;
                ring.progTarget = prog + RING_ENTER_ANGLE;
                ring.leg = 0;
                ring.white = 0;
            }
            if (ring.white && now - ring.whiteAt > 400U)
                return Ring_MissionFail(state, now);
            return 1;
        }
        err = ring.progTarget - prog;
        steer = err * 3 / 2;
        if (steer > 120) steer = 120;
        if (steer < -120) steer = -120;
        base = RING_ENTER_PWM;
        state->TrackState = (ring.side < 0) ? TRACK_STATE_TURN_RIGHT : TRACK_STATE_TURN_LEFT;
        Track_SetPwm(state, (int16_t)(base + dir * steer), (int16_t)(base - dir * steer));
        if (prog >= ring.progTarget - 20 || ring.leg >= 2200L) {
            ring.turning = 0;
            ring.settled = 0;
            ring.cornerSeen = 0;
            ring.stage = RINGSTAGE_EDGE;
            ring.stageAt = now;
            ring.leg = 0;
            ring.white = 0;
        }
        if (ring.white && now - ring.whiteAt > RING_WHITE_LIMIT_MS)
            return Ring_MissionFail(state, now);
        return 1;

    case RINGSTAGE_EDGE:
        pos = Ring_MissionPosition(bits);
        /* The wanted heading is the side the mission is on; the bar only
           trims it while a stripe is visible, so losing the stripe for a
           while never makes the car wander off the island. */
        err = ring.progTarget - prog;
        steer = err * 3 / 2;
        if (steer > 100) steer = 100;
        if (steer < -100) steer = -100;
        line = narrow ? pos * 45 / 100 : (bits ? pos * 70 / 100 : 0);
        /* A blank bar on a side means the entry ended a little wide: sweep
           for the stripe instead of driving on blind. */
        if (!bits && ring.white && now - ring.whiteAt > 200U) {
            line = (((now - ring.whiteAt) / 250U) & 1U) ? 55 : -55;
        }
        if (line > 50) line = 50;
        if (line < -50) line = -50;
        steer += line;
        if (steer > 130) steer = 130;
        if (steer < -130) steer = -130;
        base = bits ? RING_EDGE_PWM : RING_EDGE_PWM * 4 / 5;
        Track_SetPwm(state, (int16_t)(base + dir * steer), (int16_t)(base - dir * steer));
        state->TrackState = narrow ? TRACK_STATE_CENTER : TRACK_STATE_CROSSROAD;
        if (bits && pos < 110 && pos > -110) {
            ring.settled = 1;
            if (ring.turning == 2U) {   /* false alarm, still on the stripe */
                ring.turning = 0;
                ring.cornerSeen = 0;
                ring.vertexLeg = 0;
            }
        }
        /* The bar rides 70 mm ahead of the axle, so it falls off the stripe
           just as the axle reaches the vertex. Two samples without the
           stripe arm the corner, but the bar has to stay off until the
           axle gets there: that is what separates a vertex from a wobble. */
        if (ring.turning == 0U) {
            if (ring.settled && ring.leg >= 600L && !bits) {
                if (ring.cornerSeen < 250U) ++ring.cornerSeen;
                if (ring.cornerSeen >= 2U) {
                    ring.turning = 2U;
                    ring.vertexLeg = ring.leg;
                }
            } else if (bits) {
                ring.cornerSeen = 0;
            }
        }
        if ((ring.turning == 2U && ring.leg >= ring.vertexLeg + 240L) ||
            ring.leg >= ring.edgeLen - 40L) {
            /* Adapt the side length to the island actually driven, but only
               within a quarter of the current guess: a corner taken early
               must not shorten every following side and walk the car into
               the middle of the island. */
            if (ring.turning == 2U && ring.vertexLeg >= 600L) {
                int32_t guess = ring.vertexLeg + 240L;
                int32_t diff = guess - ring.edgeLen;
                if (diff < 0) diff = -diff;
                if (diff * 4L < ring.edgeLen) ring.edgeLen = guess;
            }
            ring.exitAfter = (uint8_t)(ring.corners >= RING_CORNERS);
            ring.progTarget += ring.exitAfter ? RING_EXIT_ANGLE : RING_CORNER_ANGLE;
            ring.stage = RINGSTAGE_CORNER;
            ring.stageAt = now;
            ring.leg = 0;
            ring.cornerSeen = 0;
            ring.settled = 0;
            ring.turning = 0;
            ring.white = 0;
            break;
        }
        if (ring.white && now - ring.whiteAt > RING_WHITE_LIMIT_MS)
            return Ring_MissionFail(state, now);
        return 1;

    case RINGSTAGE_CORNER:
        state->TrackState = (ring.side < 0) ? TRACK_STATE_TURN_RIGHT : TRACK_STATE_TURN_LEFT;
        Track_SetPwm(state, (int16_t)(dir * RING_PIVOT_PWM), (int16_t)(-dir * RING_PIVOT_PWM));
        if (prog >= ring.progTarget - 20 || now - ring.stageAt > 1800U) {
            if (ring.exitAfter) {
                /* Roll straight past the vertex before handing back: with the
                   bar still on the two branches the ordinary follower would
                   read them as line and dive back onto the island. */
                ring.stage = RINGSTAGE_EXIT;
                ring.stageAt = now;
                ring.leg = 0;
                ring.white = 0;
                return 1;
            }
            ++ring.corners;
            ring.stage = RINGSTAGE_EDGE;
            ring.stageAt = now;
            ring.leg = 0;
            ring.cornerSeen = 0;
            ring.settled = 0;
            ring.white = 0;
        }
        return 1;

    case RINGSTAGE_EXIT:
        /* Hold the main line heading, trim only on a narrow stripe. */
        pos = Ring_MissionPosition(bits);
        err = ring.progTarget - prog;
        steer = err * 3 / 2;
        line = narrow ? pos * 30 / 100 : 0;
        steer += line;
        if (steer > 110) steer = 110;
        if (steer < -110) steer = -110;
        state->TrackState = TRACK_STATE_CENTER;
        Track_SetPwm(state, (int16_t)(190 + steer), (int16_t)(190 - steer));
        if (ring.leg >= RING_EXIT_RUN) {
            Ring_MissionEnd(state);
            return 0;
        }
        return 1;

    default:
        ring.stage = RINGSTAGE_NONE;
        return 0;
    }
    return 1;
}
static void Ring_Observe(uint32_t now, uint8_t bits)
{
    /* A fork that was just driven must not arm again at once. */
    if (ring.ignoreUntil && (int32_t)(now - ring.ignoreUntil) < 0) return;
    int8_t side = Ring_Spur(bits, now);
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
    /* A hexagon or octagon island joins the main line at a bare vertex: the
       two branches leave at 60 degrees, so the bar widens symmetrically to
       the full bar and then separates again. A transverse crossing shows the
       full bar without that widening, so ask for the widening first; without
       this test the vertex is driven straight through and the island is
       never entered. */
    if (!bits) {
        if (!route.blankSince) route.blankSince = now;
    } else route.blankSince = 0;
    /* A wobbling car rarely hits the exact full-bar mask at a vertex, so any
       three-probe widening that still straddles the centre counts. */
    if (ring.stage == RINGSTAGE_NONE && route.phase == FIND_ENTRY &&
        route.armed && gap.phase == GAP_IDLE) {
        int n = (int)(bits & 1U) + (int)((bits >> 1) & 1U) + (int)((bits >> 2) & 1U) +
                (int)((bits >> 3) & 1U) + (int)((bits >> 4) & 1U);
        /* A real vertex widens on both sides of the centre stripe. A square
           elbow widens on one side only (bits 3..7), so demand black left AND
           right of the centre probe: that excludes every elbow and keeps the
           14/15/30 style V shapes the hexagons and octagons present. */
        int sym = bits != 31U && n >= 3 &&
                  (bits & 4U) != 0 && (bits & 24U) != 0 && (bits & 3U) != 0;
        if (sym && route.entryRunup >= 300L) {
            if (!route.symAt) { route.symAt = now; route.symSamples = 0; }
            route.symTravel += route.lastStep;
            if (route.symSamples < 250U) route.symSamples++;
        } else if (bits != 31U) {
            route.symAt = 0;
            route.symTravel = 0;
            route.symSamples = 0;
        }
        if (route.symAt && ring.stage == RINGSTAGE_NONE &&
            (bits == 21U ||
             (bits == 31U && now - route.symAt <= 300U && route.symTravel >= 30L) ||
             (route.symSamples >= 12U && now - route.symAt >= 45U))) {
            Ring_MissionStart(now, RING_ENTRY_SIDE, 40L);
            return;
        }
    } else if (route.phase != FIND_ENTRY) {
        route.symAt = 0;
        route.symTravel = 0;
    }
    if (route.phase == FIND_ENTRY && bits && !(bits & 17U) && bits != 10U) {
        route.approachAt = now;
        route.approachPosition = bits == 8U ? 2 : bits == 12U ? 1 :
                                 bits == 2U ? -2 : bits == 6U ? -1 : 0;
    }
    /* A transverse bar covers both outer probes at once. Hold the approach
       heading through its trailing edge, even if that edge looks one-sided. */
    if (gap.phase == GAP_IDLE && !route.vertex && (oppositeSplit ||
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
    if (route.phase == FIND_ENTRY && route.entryRunup >= 1500L) {
        /* The approaching 30-degree line first widens the trunk, then
           merges back into a single central stripe at the tangent point.
           An elbow that disappears to one side cannot confirm this pattern. */
        if (route.broadSide && route.broadTravel >= 36L * 69L && /* about 10 mm of widening */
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
    if (bits == 31U && !route.vertex) route.confirmed = 0;   /* keep a vertex entry */
    if (route.phase == FIND_EXIT && (bits == 17U || bits == 10U || bits == 21U || bits == 27U))
        side = -route.side; /* two separated stripes in the exit window */
    if (!side) {
        if (!(bits & 4U) || (bits & 17U) || now - route.last > (route.phase == FIND_ENTRY ? 12U : 6U))
            route.candidate = 0;
        return;
    }
    if (route.phase == FIND_ENTRY && route.entryRunup < 460L) return;
    if (route.phase == FIND_EXIT && side != -route.side) return;
    /* Three actual sightings of the same spur can straddle a brief return
       to the center stripe. The motor tick can repeat a poll timestamp. */
    if (route.candidate != side || now - route.last > (route.phase == FIND_ENTRY ? 12U : 8U)) {
        route.first = now;
        route.spurSamples = 1;
    } else if (now != route.last && route.spurSamples < 3U) {
        ++route.spurSamples;
    }
    route.candidate = side;
    route.last = now;
    if (now - route.first >= 9U && (route.phase == FIND_EXIT || route.spurSamples >= 3U)) {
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
    route.failedAt = CarBoard_Millis();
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
        (route.phase == ON_HEXAGON && route.corners == (RING_CORNERS - 1U) && route.leg >= RING_MIN_LEG &&
         (stripe & (stripe + 1U)))) {
        route.phase = REJOIN_EXIT;
        route.started = now;
        route.travel = 0;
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
    if (route.phase == FIND_ENTRY && step > 0) {
        /* Both contacts on the dimensioned course follow long tangents.
           Distinguish a fork widening from the shoulder of an ordinary bend. */
        if (route.entryRunup < 1800L) route.entryRunup += step;
        route.approachWindow += step;
        route.approachYaw += dr - dl;
        if (route.approachYaw > 65L || route.approachYaw < -65L) {
            route.entryRunup = 0;
            route.broadTravel = 0;
            route.broadSide = 0;
        }
        if (route.approachWindow >= 240L) route.approachWindow = route.approachYaw = 0;
    }
    route.lastStep = Ring_Limit(step, 0, 160);
    delta = dr - dl;
    if (route.crossing && bits) {
        Track_ClearSteering(state);
        state->TrackState = TRACK_STATE_CROSSROAD;
        Track_SetPwm(state, TRACK_CROSSING_PWM, TRACK_CROSSING_PWM);
        return 1;
    }
    if (route.phase == REJOIN_EXIT) {
        route.travel += step;
        if (now - route.started > 1200U || route.travel > 900L) return Ring_Fail(state);
        if (now - route.lastPulse > 700U) return Ring_NoPulse(state);
        return Ring_RejoinExit(state, bits, step);
    }
    /* A wide elbow can look like the start of a fork. If the onward stripe
       disappears, hand this very sample to the original pivot controller.
       A turn already past 55 degrees is also too steep for a 30-degree entry. */
    if ((route.phase == SELECT_ENTRY && !route.vertex &&
         ((route.blankSince && now - route.blankSince >= 150U) ||
          route.side * (route.yaw + delta) > 480L)) ||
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
        if (route.phase == ON_HEXAGON && route.corners >= (RING_CORNERS - 1U) &&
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
            if (route.corners >= RING_CORNERS) route.phase = FIND_EXIT;
        }
        if (route.leg > RING_MAX_LEG ||
            (route.legAverage > 0 && route.ringTravel > route.legAverage * 7) || now - route.lastPulse > 700U ||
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
                    if (route.corners >= RING_CORNERS) { route.phase = FIND_EXIT; route.armed = 0; }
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
        if (!route.confirmed ||
            now - route.confirmedAt > (route.vertex ? 120U : 40U)) return 0;
        isExit = route.phase == FIND_EXIT;
        if (!isExit) {
            /* The sensors only had to prove that a branch appeared. From
               here the encoder plan owns the island: entry lead, 30 degree
               turn, six measured sides with their 60 degree vertices. */
            Ring_MissionStart(now, route.confirmed, RING_ENTRY_LEAD);
            return 1;
        }
        if (!route.leftSign || !route.rightSign) return Ring_Fail(state);
        route.phase = SELECT_EXIT;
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
        if (route.side > 0) Track_SetPwm(state, -TRACK_FORCE_CENTER_INNER_PWM, TRACK_FORCE_CENTER_OUTER_PWM);
        else Track_SetPwm(state, TRACK_FORCE_CENTER_OUTER_PWM, -TRACK_FORCE_CENTER_INNER_PWM);
        return 1;
    }
    /* At first split the front bar is still before the contact. Ramp the
       axle heading through 30 degrees as the bar crosses the vertex. */
    target = route.side * (route.vertex ? RING_VERTEX_ANGLE : RING_HALF_ANGLE) *
             Ring_Limit(route.travel - (route.vertex ? 200L : 260L), 0, 560L) / 560L;
    correction = (target - route.yaw) * 2 / 3;
    if (route.travel >= 260L && bits)
        correction += Ring_Stripe(bits, isExit ? -route.side : route.side);
    correction = Ring_Limit(correction, -175, 175);
    {
        /* Handing over while the main stripe is still under the bar lets the
           line follower pull the car straight back onto the main line, which is
           what makes a vertex island look "entered for a moment and then
           abandoned". Wait for two thirds of the 60 degree arc. */
        int32_t sy = route.side * route.yaw;
        int ready = route.vertex ? (sy >= 440L && sy <= 780L)
                                 : (sy >= 166L && sy <= 365L);
        if (route.vertex && route.travel >= 1400L && sy >= 330L) ready = 1;
        if (route.travel >= (route.vertex ? 900L : RING_CLEAR_SUM) && ready &&
            (narrow || bits ||
             (route.travel >= 1250L && (bits == 7U || bits == 28U)))) {
            if (++route.centered >= 3U) {
                route.phase = isExit ? ON_OUTER_LINE : ON_HEXAGON;
                if (!isExit) route.ringTravel = route.travel;
                if (isExit) route.vertex = 0;
                route.leg = route.travel;
                route.legYaw = 0;
                route.travel = 0;
                route.centered = 0;
                route.started = now;
                Track_ClearSteering(state);
                return 0;
            }
        } else route.centered = 0;
    }
    state->TrackState = TRACK_STATE_CROSSROAD;
    /* A vertex turn needs torque: push through the 60 degree arc instead of
       crawling along the ring stripe and stalling half way in. */
    {
        int16_t base = route.vertex ? 225 : 200;
        Track_SetPwm(state, (int16_t)(base - correction), (int16_t)(base + correction));
    }
    return 1;
}


/* Called from the LINE fast sensor poll as well as from the motor tick.
   A hit changes the motor command in the sample that first sees it. */
static int Gap_StripeSide(void)
{
    if (route.phase == SELECT_EXIT || route.phase == REJOIN_EXIT) return -route.side;
    if (route.phase == SELECT_ENTRY || route.phase == ON_HEXAGON || route.phase == FIND_EXIT)
        return route.side;
    if (gap.hint) return gap.hint;
    return gap.bearing > 0 ? 1 : (gap.bearing < 0 ? -1 : 0);
}

static void Gap_TurnCorner(Car_ControlState_t *state)
{
    int16_t inner = -95, outer = 340;
    /* Ease off as the axle approaches the end of a right angle. */
    if (gap.hint * gap.yaw >= 610L) { inner = -75; outer = 270; }
    state->TrackState = gap.hint > 0 ? TRACK_STATE_TURN_LEFT : TRACK_STATE_TURN_RIGHT;
    Track_SetPwm(state, gap.hint > 0 ? inner : outer, gap.hint > 0 ? outer : inner);
}

static void Gap_FollowHit(Car_ControlState_t *state, uint32_t now, uint8_t bits)
{
    int16_t trim;
    int side = Gap_StripeSide();
    uint8_t outer = side > 0 ? 16U : 1U;
    uint8_t inner = side > 0 ? 8U : 2U;
    if (!(bits & 4U) || (side && (bits & outer) && !(bits & inner))) {
        if (gap.phase != GAP_TURN_TO_LINE) {
            if (gap.phase == GAP_CAPTURE) {
                gap.started = now;
                gap.yaw = 0;
            }
            gap.phase = GAP_TURN_TO_LINE;
        }
        gap.hint = Ring_Stripe(bits, side) > 0 ? 1 : -1;
        Gap_TurnCorner(state);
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

/* Return the spot seen by a single off-center probe, negative on the left. */
static int Track_SingleOffset(uint8_t bits)
{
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
    int16_t inner = outerProbe ? -TRACK_FORCE_CENTER_INNER_PWM : 65;
    int16_t outer = outerProbe ? TRACK_FORCE_CENTER_OUTER_PWM : 330;
    if (!outerProbe && Track_Control_OnMainLine()) {
        inner = 105;
        outer = 285;
    }
    state->Track.LastDirection = offset < 0 ? -1 : 1;
    state->TrackState = offset < 0 ? TRACK_STATE_TURN_LEFT : TRACK_STATE_TURN_RIGHT;
    Track_SetPwm(state, offset < 0 ? inner : outer, offset < 0 ? outer : inner);
}

/* A confirmed elbow widens to one side before the center drops out and
   leaves only that same edge. A lone correction on the straight is common. */
static void Gap_RecordCorner(uint32_t now, uint8_t bits)
{
    int side = (bits & 16U) ? -1 : 1;
    int8_t trackSide = !(bits & 7U) ? -1 : (!(bits & 28U) ? 1 : 0);
    if (trackSide != gap.trackSide) {
        gap.trackSide = trackSide;
        gap.sideSince = now;
        gap.sideTurn = 0;
    }
    if (bits == 28U || bits == 30U || bits == 7U || bits == 15U) {
        if (gap.shoulder != side || now - gap.shoulderAt > 12U) gap.shoulderFirst = now;
        gap.shoulder = (int8_t)side;
        gap.shoulderAt = now;
    }
    if (bits == 16U || bits == 24U || bits == 3U || bits == 1U) {
        gap.edge = (int8_t)side;
        gap.edgeAt = now;
    } else if (bits & 4U) {
        gap.edge = 0;
        if (now - gap.shoulderAt > 48U) gap.shoulder = 0;
    }
}

static uint8_t Gap_Rejoin(Car_ControlState_t *state);

static void Gap_DriveForward(Car_ControlState_t *state, uint32_t now, uint8_t bits)
{
    int32_t trim;
    int left = (bits & 16U ? 2 : 0) + (bits & 8U ? 1 : 0);
    int right = (bits & 1U ? 2 : 0) + (bits & 2U ? 1 : 0);
    /* On white hold the entry heading. On first contact pull the sensor
       bar back over the stripe while both wheels keep moving forward. */
    if (bits) {
        /* Re-anchor heading on the tape, so heading hold cannot undo the
           correction when the line passes between adjacent probes. */
        gap.yaw = 0;
        gap.captureTrim = (int16_t)Ring_Limit(74L * (right - left), -135L, 135L);
        gap.captureAt = now;
        trim = gap.captureTrim;
    } else if (gap.captureTrim && now - gap.captureAt < 144U) {
        gap.yaw = 0;
        trim = gap.captureTrim * (int32_t)(144U - (now - gap.captureAt)) / 144L;
    } else {
        trim = Ring_Limit(gap.yaw, -65L, 65L);
    }
    state->TrackState = bits ? TRACK_STATE_CENTER : TRACK_STATE_LOST;
    Track_SetPwm(state, (int16_t)(GAP_STRAIGHT_PWM + trim), (int16_t)(GAP_STRAIGHT_PWM - trim));
}

void Track_Control_Observe(Car_ControlState_t *state, uint32_t now, uint8_t bits)
{
    /* The island mission owns the motors while it runs. */
    if (Ring_MissionActive()) return;  /* OBSERVE GUARD */
    uint32_t interval = now - gap.observed;
    int offset = Track_SingleOffset(bits);
    if (!state) return;
    if (route.phase == JUNCTION_LOST) {
        /* A failed island entry used to park the car for good. If the stripe
           is back under the bar, restart the line follower after a pause. */
        if ((bits & 4U) && CarBoard_Millis() - route.failedAt >= 500U) {
            Track_Control_Reset(state);
        } else return;
    }
    Ring_Observe(now, bits);
    if (bits != 4U || route.phase != FIND_ENTRY || gap.phase != GAP_IDLE || route.crossing) {
        route.straightTravel = route.straightLead = 0;
        route.centerOnly = route.straightTrim = 0;
    }
    gap.observed = now;
    if (bits) {
        gap.seenLine = 1;
        gap.white = 0;
    } else {
        if (!gap.white) gap.whiteAt = now;
        gap.white = 1;
    }

    if (!bits && gap.phase == GAP_IDLE && gap.seenLine &&
        !Track_Control_Searching() && ring.stage == RINGSTAGE_NONE) {
        /* A blank on the main line is crossed on the stored heading. The
           encoder signs only refine that heading, so an uncalibrated car
           must not stop dead at every gap: coast straight instead. */
        int mainLine = route.phase == FIND_ENTRY || route.phase == ON_OUTER_LINE;
        int noHeading = !route.leftSign || !route.rightSign;
        int shoulderEnded = gap.shoulder && now - gap.shoulderAt <= 48U &&
                            gap.shoulderAt - gap.shoulderFirst >= 18U;
        int elbow = gap.shoulder && interval <= 40U && (shoulderEnded ||
                    (gap.edge == gap.shoulder && now - gap.edgeAt <= 18U &&
                     now - gap.shoulderAt <= GAP_EDGE_MEMORY_MS));
        /* An open 135-degree vertex may slide past one inner probe without
           ever widening across three. Confirm the turn with wheel motion. */
        int8_t cornerSide = elbow ? gap.shoulder : 0;
        if (mainLine && !cornerSide && interval <= 12U && gap.trackSide &&
            now - gap.sideSince >= 42U && gap.sideTurn >= 66L)
            cornerSide = gap.trackSide;
        if (mainLine && !cornerSide) {
            /* fall through: a plain blank is crossed straight ahead */
        }
        if (noHeading) {
            gap.phase = GAP_CROSS;
            gap.started = now;
            gap.travel = gap.yaw = 0;
            gap.centered = 0;
            gap.captureTrim = 0;
            gap.firstTick = 1;
            gap.lastLineTravel = 0;
            route.candidate = route.confirmed = route.broadSide = 0;
            route.broadTravel = route.startOffset = 0;
            Track_ClearSteering(state);
        } else if (mainLine && !cornerSide) {
            gap.phase = GAP_CROSS;
            gap.started = now;
            gap.travel = gap.yaw = 0;
            gap.centered = 0;
            gap.captureTrim = 0;
            gap.firstTick = 1;
            route.candidate = route.confirmed = route.broadSide = 0;
            route.broadTravel = route.startOffset = 0;
            Track_ClearSteering(state);
        } else {
            /* An island already has a measured direction. Keep it through
               a momentary dropout, even when the other outside probe flickered. */
            gap.hint = (mainLine || (elbow && route.phase == ON_HEXAGON)) ?
                       (int8_t)-cornerSide : (int8_t)Gap_StripeSide();
            gap.phase = GAP_SEEK;
            gap.started = now;
            gap.travel = gap.yaw = 0;
            gap.firstTick = 1;
            Gap_TurnCorner(state);
        }
    }
    if (gap.phase == GAP_CROSS) {
        int centeredStripe = bits == 4U || bits == 6U || bits == 12U || bits == 14U ||
                             bits == 7U || bits == 15U || bits == 28U || bits == 30U ||
                             bits == 2U || bits == 8U;
        /* On this course the real blank is 120 mm. A sustained adjacent
           pair on the same edge within the first 80 mm is a visible leg. */
        int pairSide = bits == 24U ? 1 : (bits == 3U ? -1 : 0);
        if (pairSide != gap.pairSide || interval > GAP_WHITE_MS) gap.pairSince = now;
        gap.pairSide = (int8_t)pairSide;
        if (pairSide && gap.travel < 550L && now - gap.pairSince >= 18U) {
            gap.phase = GAP_TURN_TO_LINE;
            gap.hint = (int8_t)pairSide;
            gap.yaw = gap.travel = 0;
            gap.started = now;
            gap.firstTick = 1;
            Gap_TurnCorner(state);
            return;
        }
        if (!gap.hitActive || interval > GAP_WHITE_MS) gap.hitSince = now;
        gap.hitActive = bits != 0;
        if (!gap.centerActive || interval > GAP_WHITE_MS) gap.centerSince = now;
        gap.centerActive = centeredStripe;
        /* Only a sustained stripe ends the distance budget for the last
           blank. A single glint in a long gap cannot extend that budget. */
        if (bits && now - gap.hitSince >= 36U && gap.travel > gap.lastLineTravel) {
            gap.lastLineTravel = gap.travel;
            gap.started = now;
        }
        if (centeredStripe && now - gap.centerSince >= 9U) {
            Gap_Rejoin(state);
        } else {
            if (!(bits & 4U) || (bits & 17U)) gap.centered = 0;
            Gap_DriveForward(state, now, bits);
            return;
        }
    }
    if (!bits) return;
    if (gap.phase == GAP_IDLE) {
        Gap_RecordCorner(now, bits);
        if (route.crossing) return;
        if (offset) {
            g_TrackForceCenterDirection = offset < 0 ? -1 : 1;
            Track_CorrectProbe(state, offset);
        } else if ((bits & 4U) && g_TrackForceCenterDirection) {
            int16_t base = Track_FollowBase(bits);
            Track_ClearSteering(state);
            state->TrackState = TRACK_STATE_CENTER;
            Track_SetPwm(state, base, base);
        }
    } else {
        if (gap.phase != GAP_CAPTURE || !(bits & 4U)) Gap_FollowHit(state, now, bits);
        if (offset == -1 || offset == 1) Track_CorrectProbe(state, offset);
    }
}

static uint8_t Gap_Rejoin(Car_ControlState_t *state)
{
    memset(&gap, 0, sizeof(gap));
    gap.seenLine = 1U;
    Track_ClearSteering(state);
    return 0; /* Run the live stripe through the normal steering on this tick. */
}

static uint8_t Track_CheckGap(Car_ControlState_t *state, uint32_t now, uint8_t bits)
{
    int32_t dl = route.leftSign * (int32_t)state->Encoder.LeftDelta;
    int32_t dr = route.rightSign * (int32_t)state->Encoder.RightDelta;
    int32_t trim;
    if (gap.phase == GAP_IDLE) {
        state->TrackState = TRACK_STATE_LOST;
        Track_Stop(state);
        return 1;
    }
    /* The first encoder sample includes motion from before the white edge. */
    if (gap.firstTick) {
        gap.firstTick = 0;
        dl = dr = 0;
    }
    gap.yaw += dr - dl;
    if (gap.phase == GAP_CROSS) {
        gap.travel += dl + dr;
        if ((bits & 4U) && !(bits & 17U) && ++gap.centered >= 2U)
            return Gap_Rejoin(state);
        if (gap.travel - gap.lastLineTravel >= GAP_MAX_SUM || now - gap.started >= GAP_CROSS_TIMEOUT_MS)
            return Ring_Fail(state);
        Gap_DriveForward(state, now, bits);
        return 1;
    }
    if (gap.phase == GAP_TURN_TO_LINE) {
        if (gap.yaw > 930L || gap.yaw < -930L || now - gap.started >= 1500U) {
            if (now - route.lastPulse > 700U) return Ring_NoPulse(state);
            if (bits) return Gap_Rejoin(state);
            if (now - gap.whiteAt < GAP_WHITE_MS) return 1;
            return Ring_Fail(state);
        }
        /* The inner-probe trim belongs to visible tape. If the stripe
           leaves the bar again, resume the confirmed corner. */
        if (!bits && now - gap.whiteAt >= GAP_WHITE_MS) Gap_TurnCorner(state);
        return 1;
    }
    if (gap.phase == GAP_CAPTURE) {
        if (bits) {
            int side = Gap_StripeSide();
            gap.bearing = Ring_Stripe(bits, side);
            if ((bits & 4U) && gap.travel > 200L) return Gap_Rejoin(state);
            gap.travel += dl + dr;
        } else if (now - gap.whiteAt >= GAP_WHITE_MS) {
            gap.phase = GAP_SEEK;
            gap.yaw = 0;
        }
        if (gap.phase == GAP_CAPTURE && now - gap.started > 1000U && bits) {
            if (now - route.lastPulse > 700U) return Ring_NoPulse(state);
            return Gap_Rejoin(state);
        }
        if (gap.phase == GAP_CAPTURE) {
            trim = Ring_Limit(2 * gap.bearing, -180L, 180L);
            state->TrackState = TRACK_STATE_CENTER;
            Track_SetPwm(state, (int16_t)(165 - trim), (int16_t)(165 + trim));
            return 1;
        }
    }
    if (gap.yaw > 930L || gap.yaw < -930L || now - gap.started >= 1500U) return Ring_Fail(state);
    if (!gap.hint) {
        state->TrackState = TRACK_STATE_LOST;
        Track_Stop(state);
        return 1;
    }
    Gap_TurnCorner(state);
    return 1;
}


/* -------------------------------------------------------------------------
   Lost-line search.

   Every part of the field is drawn with a stripe, so a completely white view
   means the car has left the line: a junction it mis-handled, a wide turn it
   under-steered, or a dead end. Standing still cannot help, and the old code
   parked the car for the rest of the run. The search stops, sweeps the front
   of the car left and right in place, creeps forward every second sweep, and
   hands control back as soon as the centred sensor sees black twice in a row.
   ------------------------------------------------------------------------- */
#ifndef TRACK_SEEK_DELAY_MS
#define TRACK_SEEK_DELAY_MS       70U
#endif
#ifndef TRACK_SEEK_SETTLE_MS
#define TRACK_SEEK_SETTLE_MS      120U
#endif
#ifndef TRACK_SEEK_PWM
#define TRACK_SEEK_PWM            330
#endif
#ifndef TRACK_SEEK_LEG_MS
#define TRACK_SEEK_LEG_MS         500U
#endif
#ifndef TRACK_SEEK_LEG_GROW
#define TRACK_SEEK_LEG_GROW       70U
#endif
#ifndef TRACK_SEEK_LEG_MAX
#define TRACK_SEEK_LEG_MAX        900U
#endif
#ifndef TRACK_SEEK_FORWARD_EVERY
#define TRACK_SEEK_FORWARD_EVERY  2U
#endif
#ifndef TRACK_SEEK_FORWARD_MS
#define TRACK_SEEK_FORWARD_MS     160U
#endif
#ifndef TRACK_SEEK_FORWARD_PWM
#define TRACK_SEEK_FORWARD_PWM    150
#endif
#ifndef TRACK_SEEK_TURN_COUNTS
#define TRACK_SEEK_TURN_COUNTS    300L
#endif
#ifndef TRACK_SEEK_TURN_GROW
#define TRACK_SEEK_TURN_GROW       90L
#endif
#ifndef TRACK_SEEK_TURN_MAX
#define TRACK_SEEK_TURN_MAX       700L
#endif
#ifndef TRACK_SEEK_TIMEOUT_MS
#define TRACK_SEEK_TIMEOUT_MS     12000U
#endif

static struct {
    uint8_t active;
    uint8_t dir;          /* 1 = sweep left, 2 = sweep right */
    uint8_t leg;          /* completed sweep pairs */
    uint8_t forward;
    uint8_t reacquire;
    uint8_t gaveUp;
    int32_t legYaw;
    uint32_t whiteAt;
    uint32_t started;
    uint32_t legAt;
} lostSeek;

static void Seek_Reset(void)
{
    memset(&lostSeek, 0, sizeof(lostSeek));
}

/* True while the search is driving, and also after it has given up: while
   that flag is set nothing else may drive the wheels. */
uint8_t Track_Control_Searching(void)
{
    return (uint8_t)(lostSeek.active || lostSeek.gaveUp);
}

/* Returns 1 while the search owns the motors. */
static uint8_t Track_LostSeek(Car_ControlState_t *state, uint32_t now, uint8_t bits)
{
    int16_t pwm;
    int32_t target;
    int32_t d;
    uint32_t legMs;

    if (!bits) {
        if (!lostSeek.whiteAt) lostSeek.whiteAt = (now ? now : 1U);
    } else if (!lostSeek.active) {
        lostSeek.whiteAt = 0U;
    }

    if (lostSeek.gaveUp) {
        if (bits) {
            lostSeek.gaveUp = 0U;
            lostSeek.whiteAt = 0U;
            return 0U;
        }
        state->TrackState = TRACK_STATE_LOST;
        Track_Stop(state);
        return 1U;
    }

    if (!lostSeek.active) {
        if (bits || !lostSeek.whiteAt) return 0U;
        if (now - lostSeek.whiteAt < TRACK_SEEK_DELAY_MS) return 0U;
        /* A real gap keeps its own straight-line crossing, but once the
           junction logic has given up nothing else will drive the car. */
        if (gap.phase != GAP_IDLE && route.phase != JUNCTION_LOST) return 0U;
        if (route.phase == JUNCTION_LOST) {
            memset(&route, 0, sizeof(route));
        }
        memset(&gap, 0, sizeof(gap));
        gap.seenLine = 1U;
        lostSeek.active = 1U;
        lostSeek.dir = 1U;
        lostSeek.leg = 0U;
        lostSeek.forward = 0U;
        lostSeek.reacquire = 0U;
        lostSeek.started = now;
        lostSeek.legAt = now;
        lostSeek.whiteAt = now;
        state->TrackState = TRACK_STATE_LOST;
        Track_Stop(state);
        return 1U;
    }

    if (bits) lostSeek.whiteAt = now;

    if ((bits & 4U) != 0U) {
        if (lostSeek.reacquire < 255U) ++lostSeek.reacquire;
        if (lostSeek.reacquire >= 2U) {
            uint8_t wasLost = (route.phase == JUNCTION_LOST) ? 1U : 0U;
            Seek_Reset();
            Track_ClearSteering(state);
            state->TrackState = TRACK_STATE_CENTER;
            if (wasLost) Track_Control_Reset(state);
            return 0U;         /* let the normal steering take this sample */
        }
    } else {
        lostSeek.reacquire = 0U;
    }

    if (now - lostSeek.started >= TRACK_SEEK_TIMEOUT_MS) {
        Seek_Reset();
        lostSeek.gaveUp = 1U;
        state->TrackState = TRACK_STATE_LOST;
        Track_Stop(state);
        return 1U;
    }

    if (now - lostSeek.started < TRACK_SEEK_SETTLE_MS) {
        Track_Stop(state);
        return 1U;
    }

    if (lostSeek.forward) {
        pwm = (int16_t)TRACK_SEEK_FORWARD_PWM;
        Track_SetPwm(state, pwm, pwm);
        if (now - lostSeek.legAt >= TRACK_SEEK_FORWARD_MS) {
            lostSeek.forward = 0U;
            lostSeek.legAt = now;
            lostSeek.leg = 0U;
        }
        return 1U;
    }

    pwm = (int16_t)TRACK_SEEK_PWM;
    if (lostSeek.dir == 1U) Track_SetPwm(state, pwm, (int16_t)(-pwm));
    else Track_SetPwm(state, (int16_t)(-pwm), pwm);

    /* The sweep is measured in wheel rotation, not in milliseconds: the two
       motors never match exactly, and a timed sweep creeps round to one side
       until the bar no longer covers the stripe. */
    d = (int32_t)state->Encoder.LeftDelta - (int32_t)state->Encoder.RightDelta;
    if (d < 0) d = -d;
    lostSeek.legYaw += d;

    target = TRACK_SEEK_TURN_COUNTS + (int32_t)lostSeek.leg * TRACK_SEEK_TURN_GROW;
    if (target > TRACK_SEEK_TURN_MAX) target = TRACK_SEEK_TURN_MAX;
    legMs = TRACK_SEEK_LEG_MS + (uint32_t)lostSeek.leg * TRACK_SEEK_LEG_GROW;
    if (legMs > TRACK_SEEK_LEG_MAX) legMs = TRACK_SEEK_LEG_MAX;

    if (lostSeek.legYaw >= target || now - lostSeek.legAt >= legMs) {
        lostSeek.legAt = now;
        lostSeek.legYaw = 0;
        if (lostSeek.dir == 1U) {
            lostSeek.dir = 2U;
        } else {
            lostSeek.dir = 1U;
            if (lostSeek.leg < 255U) ++lostSeek.leg;
            if (lostSeek.leg >= TRACK_SEEK_FORWARD_EVERY) lostSeek.forward = 1U;
        }
    }
    return 1U;
}

void Track_Control_RunMask(Car_ControlState_t *state, uint32_t now, uint8_t bits)
{
    int offset = Track_SingleOffset(bits);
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
    Track_UpdateBase(bits);
    Track_Control_Observe(state, now, bits);
    Track_SampleEncoder(state, now, bits);
    /* The island mission owns the motors while it runs. */
    if (ring.stage != RINGSTAGE_NONE) {
        if (Ring_Mission(state, now, bits)) return;
    }
    if (route.phase == JUNCTION_LOST || route.phase == FIND_ENTRY ||
        route.phase == ON_OUTER_LINE) {
        if (Track_LostSeek(state, now, bits)) return;
    }
    if (route.phase == JUNCTION_LOST) { Ring_Fail(state); return; }
    if (state->Encoder.LeftDelta || state->Encoder.RightDelta) route.lastPulse = now;
    if (gap.trackSide && gap.phase == GAP_IDLE && Track_Control_OnMainLine()) {
        int dl, dr;
        Track_Control_ForwardDeltas(&state->Encoder, &dl, &dr);
        gap.sideTurn = Ring_Limit(gap.sideTurn + gap.trackSide * (dl - dr), -930L, 930L);
    }
    if (!bits || gap.phase != GAP_IDLE) {
        if (route.phase == REJOIN_EXIT) route.centered = 0;
        if (Track_CheckGap(state, now, bits)) {
            int32_t dl = route.leftSign * (int32_t)state->Encoder.LeftDelta;
            int32_t dr = route.rightSign * (int32_t)state->Encoder.RightDelta;
            /* Update the ring odometry while a corner is being reacquired. */
            if (route.phase == ON_HEXAGON || route.phase == FIND_EXIT) {
                route.leg += dl + dr;
                route.ringTravel += dl + dr;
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
        if (route.phase != JUNCTION_LOST && !route.crossing && offset) Track_CorrectProbe(state, offset);
        return;
    }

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

    basePwm = (int16_t)(Track_FollowBase(bits) -
                        ((absPosition * TRACK_TURN_SLOWDOWN) / 200));
    if (basePwm < TRACK_TURN_BASE_MIN)
    {
        basePwm = TRACK_TURN_BASE_MIN;
    }

    posFiltered += (position - posFiltered) / TRACK_POS_FILTER_DIV;
    correction = Track_UpdatePid(state, (int16_t)posFiltered);
    if (correction > g_corrCmd + TRACK_CORR_SLEW) correction = (int16_t)(g_corrCmd + TRACK_CORR_SLEW);
    else if (correction < g_corrCmd - TRACK_CORR_SLEW) correction = (int16_t)(g_corrCmd - TRACK_CORR_SLEW);
    g_corrCmd = correction;
    if (Track_OnStraight()) {
        basePwm -= straightSpeedCut;
        correction = (int16_t)(correction * 2 / 3);
    }
    leftPwm = (int16_t)(basePwm + correction);
    rightPwm = (int16_t)(basePwm - correction);
    if (bits == 4U && route.phase == FIND_ENTRY && Track_OnStraight()) {
        int left, right;
        Track_Control_ForwardDeltas(&state->Encoder, &left, &right);
        if (route.centerOnly && left > 0 && right > 0) {
            route.straightTravel += left + right;
            route.straightLead += left - right;
            if (route.straightTravel >= TRACK_TRIM_DISTANCE) {
                /* Skip the left boost if its encoder already leads by
                   more than 5% of the combined counts over this stretch. */
                route.straightTrim = route.straightLead <= route.straightTravel / 20 ?
                                     TRACK_STRAIGHT_LEFT_TRIM : 0;
                route.straightTravel = route.straightLead = 0;
            }
        } else {
            route.straightTravel = route.straightLead = 0;
            route.straightTrim = 0;
        }
        route.centerOnly = 1;
        leftPwm += route.straightTrim;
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
