#include "Track_Control.h"
#include "Imu.h"
#include "LapTrack.h"
#include "Encoder.h"
#include "Motor.h"
#include "Track.h"
#include "App_Config.h"
#include "CarBoard.h"
#include <string.h>

/* Inner three probes steer the lane; outer probes identify turns and junctions. */
/* ---------------- MPU6050 assist ----------------
   All of these can be overridden from App_Config.h or with -D in the host sim. */
#ifndef TRACK_GYRO_ASSIST
#define TRACK_GYRO_ASSIST       0      
#endif
/* trim -> expected yaw rate (deg/s). trim 112 gives about 85 deg/s on the bench. */
#ifndef TRACK_RATE_PER_TRIM
#define TRACK_RATE_PER_TRIM     0.75f
#endif
/* rate error gain: 1 deg/s short of target adds this much trim. */
#ifndef TRACK_RATE_K
#define TRACK_RATE_K            0.90f
#endif
#ifndef TRACK_RATE_BAND_LO
#define TRACK_RATE_BAND_LO      0.60f
#endif
#ifndef TRACK_RATE_BAND_HI
#define TRACK_RATE_BAND_HI      1.40f
#endif
#ifndef TRACK_RATE_BOOST_K
#define TRACK_RATE_BOOST_K      0.35f
#endif
#ifndef TRACK_RATE_DEADBAND
#define TRACK_RATE_DEADBAND     40.0f
#endif
#ifndef TRACK_RATE_DAMP_K
#define TRACK_RATE_DAMP_K       3
#endif
#ifndef TRACK_RATE_DAMP_MAX
#define TRACK_RATE_DAMP_MAX     40
#endif
#ifndef TRACK_RATE_BOOST_MAX
#define TRACK_RATE_BOOST_MAX    0
#endif
/* slow down while steering. */
#ifndef TRACK_CORNER_PRESLOW
#define TRACK_CORNER_PRESLOW    40
#endif
#ifndef TRACK_TURN_CUT_PER
#define TRACK_TURN_CUT_PER      55
#endif
#ifndef TRACK_TURN_CUT_MAX
#define TRACK_TURN_CUT_MAX      45
#endif
/* gyro corner pivot: rotate in place until the centre probe sees the stripe. */
#ifndef TRACK_GTURN_PWM
#define TRACK_GTURN_PWM         190
#endif
#ifndef TRACK_GTURN_MIN_DEG
#define TRACK_GTURN_MIN_DEG     12
#endif
#ifndef TRACK_GTURN_MAX_DEG
#define TRACK_GTURN_MAX_DEG     0 
#endif
#ifndef TRACK_GTURN_TIMEOUT_MS
#define TRACK_GTURN_TIMEOUT_MS  1500
#endif
#ifndef TRACK_GTURN_HOLD_MS
#define TRACK_GTURN_HOLD_MS     120
#endif

#define TRACK_BASE_PWM             280
#define TRACK_CROSSING_PWM         205
/* Steering commands are expressed in the former 7.4 V drive scale. */
#define TRACK_REFERENCE_MV         7400L
#define TRACK_PACK_MV              11100L
#define TRACK_STRAIGHT_CONFIRM     3U    /* stable samples before straight trim */
#define TRACK_CUT_DECAY            4     /* speed cut release per cycle */
#define TRACK_SPEED_COUNTS_36MS    40 /* wheel sum, about 161 mm/s */
#define TRACK_MAX_SPEED_CUT        32
#define TRACK_STRAIGHT_LEFT_TRIM   4
#define TRACK_TRIM_DISTANCE        550L /* about 80 mm on the center probe */
#define TRACK_PWM_MAX              520
#define TRACK_FORCE_CENTER_MAX_CYCLES 40U
#define TRACK_FORCE_CENTER_INNER_PWM 120
#define TRACK_FORCE_CENTER_OUTER_PWM 430
#define TRACK_CENTER_SEARCH_INNER_PWM 100
#define TRACK_CENTER_SEARCH_OUTER_PWM 300

static int8_t g_TrackForceCenterDirection = 0;
static uint8_t g_TrackForceCenterCycles = 0U;
static uint32_t lastEncoderAt;
static int16_t straightSpeedCut;

/* Wheel count sums: about 6.9 counts/mm. Differential: 8.7 counts/degree. */
#define GAP_MAX_SUM                1900L /* 275 mm */
#define GAP_STRAIGHT_PWM           230
#define GAP_CROSS_TIMEOUT_MS       3000U
#define GAP_EDGE_MEMORY_MS         144U
#define GAP_WHITE_MS               12U
#define GAP_BRIEF_SUM              120L  /* about 17 mm: small tape dropout */
#define GAP_REJOIN_SUM             490L  /* about 71 mm: start seeking gap exit */
#define GAP_STRIPE_CONFIRM_MS       45U
#define RECTANGLE_CREEP_MS           72U
#define RECTANGLE_CREEP_PWM         160
#define GAP_SCAN_CLEAN_MS          1000U
#define GAP_SCAN_TIMEOUT_MS        2200U
#define GAP_SCAN_ANGLE              140L /* 16 degrees to either side */
#define GAP_SCAN_PWM                150
#define GAP_ALIGN_WINDOW             26L /* about 3 degrees */
#define GAP_ALIGN_STOP_RATE          12L

/* Straight gap crossing. A blank on a clean straight is a hole in the
   tape: hold the entry heading and drive across it. Sweeping the bar
   there only picks the far strand up at an angle and turns the car out. */
#ifndef TRACK_GAP_GLIDE
#define TRACK_GAP_GLIDE             1
#endif
#ifndef TRACK_GAP_GYRO
#define TRACK_GAP_GYRO              1
#endif
#ifndef TRACK_GAP_TRIM_NUM
#define TRACK_GAP_TRIM_NUM          3L
#endif
#ifndef TRACK_GAP_TRIM_DEN
#define TRACK_GAP_TRIM_DEN          2L
#endif
#ifndef TRACK_GAP_TRIM_MAX
#define TRACK_GAP_TRIM_MAX          110L
#endif
#ifndef TRACK_GAP_RATE_K
#define TRACK_GAP_RATE_K            3L
#endif

typedef enum {
    GAP_IDLE, GAP_CROSS, GAP_SEEK, GAP_TURN_TO_LINE, GAP_CAPTURE,
    GAP_SCAN_LEFT, GAP_SCAN_RIGHT, GAP_ALIGN
} GapPhase;
static struct {
    GapPhase phase;
    uint8_t white, seenLine, firstTick, centered;
    uint16_t minTurnYaw; /* encoder difference before accepting a stripe */
    int8_t edge, hint, shoulder;
    uint32_t crossStart;
    uint32_t shoulderFirst, edgeAt, shoulderAt, whiteAt, observed, started;
    int32_t yaw, travel, bearing, sideTurn;
    int8_t trackSide, pairSide;
    int16_t captureTrim;
    uint32_t sideSince, captureAt, hitSince, centerSince, pairSince;
    int32_t lastLineTravel;
    uint8_t hitActive, centerActive;
    int8_t entryEdge;
    uint8_t scanPending, aligned, rectangleCreep;
} gap;

static struct {
    uint32_t cleanSince;
    uint8_t seen;
} lineHistory;

/* PDF dimensions: 18 mm stripe, 440/500 mm side, 120 degree interior.
   Axle 145 mm, wheel circumference 150.8 mm, 520 counts/revolution.
   Lengths are sums of both wheel counts (6.90/mm), yaw is right minus
   left wheel counts (8.73/degree). Ring side is +1 on the car's left. */
#define RING_HALF_ANGLE       262L
#define RING_MIN_LEG         1650L  /* 239 mm, excludes small corrections */
#define RING_CORNER_ANGLE     524L  /* 60 degrees between adjacent sides */
#define RING_CLEAR_SUM        970L  /* 141 mm from first fork observation */
#define CROSS_CLEAR_MS        120U
#define RING_BRANCH_MAX      2100L
typedef enum {
    FIND_ENTRY, SELECT_ENTRY, ON_HEXAGON, FIND_EXIT, SELECT_EXIT,
    ON_OUTER_LINE, JUNCTION_LOST, REJOIN_EXIT
} RoutePhase;

static struct {
    RoutePhase phase;
    int8_t side, candidate, confirmed, leftSign, rightSign;
    uint8_t armed, centered, corners, noPulse, spurSamples;
    uint8_t crossing, fullBarBefore, centerOnly, straightTrim;
    uint32_t crossAt, oppositeAt;
    uint8_t oppositeSeen, mapEntry;
    uint32_t whiteAt, selectedEdgeAt;
    uint8_t branchWhite, selectedEdge;
    int32_t ringTravel, ringYaw, straightTravel, straightLead;
    int8_t broadSide, approachPosition;   /* last narrow stripe, in half probe spacings */
    uint32_t approachAt;
    int32_t broadTravel, lastStep, startOffset, entryRunup, approachWindow, approachYaw;
    uint32_t observed;
    uint32_t first, last, confirmedAt, started, lastPulse;
    int32_t leftCalibration, rightCalibration, travel, yaw, leg, legYaw, legAverage;
    uint32_t failedAt;         /* when a junction attempt gave up */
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

static uint8_t Ring_Selecting(void)
{
    return route.phase == SELECT_ENTRY || route.phase == SELECT_EXIT || route.phase == REJOIN_EXIT;
}

static struct {
    uint32_t at;
    int16_t trim;
    int16_t yawRate;
    uint8_t active;
} follow;

/* ---------------- lost-line search (find the stripe again) ---------------- */
/* A failed island/gap used to leave the car parked on JUNCTION_LOST. Now the
   car sweeps left and right like a person looking for the line, nudging
   forward a little after each sweep, and hands control back the moment any
   probe sees black again. Only after TRACK_SEEK_TIMEOUT_MS of white does it
   really give up. */
#ifndef TRACK_SEEK_PWM
#define TRACK_SEEK_PWM          155
#endif
#ifndef TRACK_SEEK_LEG
#define TRACK_SEEK_LEG          240L
#endif
#ifndef TRACK_SEEK_LEG_GROW
#define TRACK_SEEK_LEG_GROW     120L
#endif
#ifndef TRACK_SEEK_LEG_MAX
#define TRACK_SEEK_LEG_MAX      780L
#endif
#ifndef TRACK_SEEK_FWD_PWM
#define TRACK_SEEK_FWD_PWM      135
#endif
#ifndef TRACK_SEEK_FWD_STEP
#define TRACK_SEEK_FWD_STEP     160L
#endif
#ifndef TRACK_SEEK_FWD_MAX
#define TRACK_SEEK_FWD_MAX      800L
#endif
#ifndef TRACK_SEEK_DELAY_MS
#define TRACK_SEEK_DELAY_MS     700U
#endif
#ifndef TRACK_SEEK_ENABLE
#define TRACK_SEEK_ENABLE       1   
#endif
#ifndef TRACK_SEEK_TIMEOUT_MS
#define TRACK_SEEK_TIMEOUT_MS   9000U
#endif

static struct {
    uint8_t active, forward, gaveUp;
    int8_t dir;
    uint32_t started;
    int32_t turned, leg;
    int32_t moved, fwdGoal;
} seek;

static void Track_SeekReset(void)
{
    memset(&seek, 0, sizeof(seek));
}

static uint8_t Track_SeekRun(Car_ControlState_t *state, uint32_t now, uint8_t bits);
static uint8_t Ring_Fail(Car_ControlState_t *state);


static uint8_t g_straightRun = 0U;

/* ---------------- gyro helpers ---------------- */
static int32_t gyroYawPrev;
static uint8_t gyroYawValid;
static uint32_t gyroTurnHoldUntil;

typedef struct
{
    uint8_t active;
    int8_t  dir;
    int32_t yaw0;
    int32_t turned;
    uint32_t at;
} GyroTurn_t;
static GyroTurn_t gyroTurn;

/* Yaw step in encoder-count units, right turn positive. Falls back to the
   wheel difference when the IMU is missing or still calibrating. */
static int32_t Track_YawStep(int32_t fallback)
{
    int32_t now, d;
    if (!(TRACK_GYRO_ASSIST || TRACK_GAP_GYRO) || !Imu_Ready())
    {
        gyroYawValid = 0U;
        return fallback;
    }
    now = Imu_YawCounts();
    if (!gyroYawValid)
    {
        gyroYawValid = 1U;
        gyroYawPrev = now;
        return fallback;
    }
    d = now - gyroYawPrev;
    gyroYawPrev = now;
    if (d > 3000L)
    {
        d = 3000L;
    }
    if (d < -3000L)
    {
        d = -3000L;
    }
    /* Imu_YawCounts is positive for a right turn; dr - dl is positive for
       a left turn. The gap heading hold and the ring maths both use the
       wheel convention, so flip the gyro step here. */
    return -d;
}

/* Re-anchor the gyro baseline so the next Track_YawStep starts from zero. */
static void Track_YawSync(void)
{
    gyroYawValid = 1U;
    gyroYawPrev = Imu_Ready() ? Imu_YawCounts() : 0L;
}

static void Track_UpdateStraight(uint8_t bits)
{
    if ((bits & 4U) && !(bits & 17U) && Track_Control_OnMainLine()) {
        if (g_straightRun < TRACK_STRAIGHT_CONFIRM) ++g_straightRun;
    } else {
        g_straightRun = 0U;
    }
}

static uint8_t Track_OnStraight(void)
{
    return (uint8_t)(g_straightRun >= TRACK_STRAIGHT_CONFIRM);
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
    follow.yawRate = (elapsed >= 12U && elapsed <= 100U && left > 0 && right > 0) ?
                     (int16_t)((left - right) * 36 / (int)elapsed) : 0;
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
    lastEncoderAt = 0;
    straightSpeedCut = 0;
    g_straightRun = 0U;
    memset(&follow, 0, sizeof(follow));
    memset(&route, 0, sizeof(route));
    memset(&gap, 0, sizeof(gap));
    memset(&lineHistory, 0, sizeof(lineHistory));
    Track_SeekReset();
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
/* 0 = normal, 1 = crossing a blank, 2 = searching for the stripe. */
uint8_t Track_Control_GapState(void)
{
    if (seek.active) return 2U;
    if (gap.phase == GAP_CROSS || gap.phase == GAP_SCAN_LEFT ||
        gap.phase == GAP_SCAN_RIGHT || gap.phase == GAP_ALIGN) return 1U;
    return 0U;
}


static void Track_ClearSteering(Car_ControlState_t *state)
{
    follow.active = 0;
    memset(&state->Track, 0, sizeof(state->Track));
    g_TrackForceCenterDirection = 0;
    g_TrackForceCenterCycles = 0U;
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
    case 28: case 30: return route.phase == FIND_EXIT ? 1 : 0;
    case 7: case 15: return route.phase == FIND_EXIT ? -1 : 0;
    default: return 0;
    }
}

static void Ring_Observe(uint32_t now, uint8_t bits)
{
    int8_t side = Ring_Spur(bits, now);
    uint32_t interval = now - route.observed;
    int8_t broad = (bits == 28U || bits == 30U) ? 1 :
                   (bits == 7U || bits == 15U) ? -1 : 0;
    /* A diagonal crossing shows a separated stripe first on one side,
       then on the other within about 58 mm of forward travel. */
    int oppositeSplit = route.phase == SELECT_ENTRY && route.travel < 400L &&
                        route.side * route.yaw < 95L && (side == -route.side || broad == -route.side);
    int fullCross = bits == 31U && !route.fullBarBefore &&
                    (!route.candidate || now - route.first < 15U) &&
                    route.broadTravel < 36L * 150L;
    route.observed = now;
    if (!oppositeSplit || !route.oppositeSeen || interval > 9U) route.oppositeAt = now;
    route.oppositeSeen = (uint8_t)oppositeSplit;
    oppositeSplit = oppositeSplit && now - route.oppositeAt >= 6U;
    if (route.phase == FIND_ENTRY && bits && !(bits & 17U) && bits != 10U) {
        route.approachAt = now;
        route.approachPosition = bits == 8U ? 2 : bits == 12U ? 1 :
                                 bits == 2U ? -2 : bits == 6U ? -1 : 0;
    }
    /* A transverse bar covers both outer probes at once. Hold the approach
       heading through its trailing edge, even if that edge looks one-sided. */
    if (gap.phase == GAP_IDLE && !(route.phase == SELECT_ENTRY && route.mapEntry) && (oppositeSplit ||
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
    if (route.phase == FIND_ENTRY && (Track_SkipIslandEntry() || Track_RectangleTurn())) {
        route.candidate = route.confirmed = route.broadSide = 0;
        route.broadTravel = route.startOffset = 0;
        return;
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
        if ((bits == 30U || bits == 15U) && route.broadTravel >= 36L * 150L) {
            route.confirmed = broad;
            route.confirmedAt = now;
            route.startOffset = route.broadTravel / 36L;
        }
    }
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
    if (route.phase != JUNCTION_LOST) route.failedAt = CarBoard_Millis();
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
            gyroTurn.active = 0U;
    gyroTurn.dir = 0;
    gyroTurn.turned = 0L;
    gyroTurn.yaw0 = 0L;
    gyroTurnHoldUntil = 0U;
    Track_YawSync();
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
        route.started = now;
        route.travel = 0;
        route.centered = route.armed = 0;
        route.candidate = route.confirmed = route.broadSide = 0;
        route.startOffset = route.broadTravel = 0;
        Track_ClearSteering(state);
        return Ring_RejoinExit(state, bits, step);
    }
    route.phase = FIND_ENTRY;
    route.armed = route.centered = route.corners = 0;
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
    /* A turn already past 55 degrees is too steep for the 30-degree entry. */
    if (route.phase == SELECT_ENTRY && !route.mapEntry && route.side * (route.yaw + delta) > 480L) {
        int8_t elbow = -route.side;
        if (gap.edge && now - gap.edgeAt <= GAP_EDGE_MEMORY_MS) elbow = gap.edge;
        route.phase = FIND_ENTRY;
        route.armed = route.centered = 0;
        route.candidate = route.confirmed = route.broadSide = 0;
        route.broadTravel = route.startOffset = 0;
        g_TrackForceCenterDirection = elbow;
        g_TrackForceCenterCycles = 0;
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
        route.ringYaw += route.side * delta;
        /* From the trunk the first side is at 30 degrees. Each subsequent
           side adds 60. Net wheel yaw includes motion during corner recovery. */
        if (now - route.lastPulse > 700U || now - route.started > 12000U ||
            route.ringTravel > 7L * 3700L) return Ring_Timeout(state, bits, now, step);
        if (route.phase == ON_HEXAGON) {
            int32_t nextYaw = RING_HALF_ANGLE + (route.corners + 1L) * RING_CORNER_ANGLE;
            if (route.leg >= RING_MIN_LEG && route.legYaw >= 180L &&
                route.ringYaw >= nextYaw - 120L && narrow) {
                if (++route.centered >= 2U) {
                    if (route.corners) {
                        int32_t length = Ring_Limit(route.leg, 2700L, 3700L);
                        route.legAverage = (route.legAverage + length) / 2;
                    }
                    ++route.corners;
                    route.leg = route.legYaw = 0;
                    route.centered = 0;
                    route.started = now;
                    if (route.corners == 5U) { route.phase = FIND_EXIT; route.armed = 0; }
                }
            } else route.centered = 0;
            return 0;
        }
        if (route.leg >= route.legAverage / 5) route.armed = 1;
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
            now - route.confirmedAt > 60U) return 0;
        isExit = route.phase == FIND_EXIT;
        if (!isExit) {
            route.side = route.confirmed;
            route.mapEntry = (Track_MapIslandSide() == route.side);
            route.corners = 0;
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
    if (!isExit && (bits == (route.side > 0 ? 16U : 1U) ||
        (!bits && route.selectedEdge && now - route.selectedEdgeAt <= 105U &&
         route.side * route.yaw < RING_HALF_ANGLE))) {
        state->TrackState = route.side > 0 ? TRACK_STATE_TURN_LEFT : TRACK_STATE_TURN_RIGHT;
        if (route.side > 0) Track_SetPwm(state, -TRACK_FORCE_CENTER_INNER_PWM, TRACK_FORCE_CENTER_OUTER_PWM);
        else Track_SetPwm(state, TRACK_FORCE_CENTER_OUTER_PWM, -TRACK_FORCE_CENTER_INNER_PWM);
        return 1;
    }
    /* At first split the front bar is still before the contact. Ramp the
       axle heading through 30 degrees as the bar crosses the vertex. */
    target = route.side * RING_HALF_ANGLE *
             Ring_Limit(route.travel - (isExit ? 70L : 260L), 0, 560L) / 560L;
    correction = (target - route.yaw) * 2 / 3;
    if (bits && (route.travel >= 260L || isExit)) {
        int stripe = Ring_Stripe(bits, isExit ? -route.side : route.side);
        /* On the mapped tangent the trunk may occupy every visible probe
           while the branch is under the sensor bar. Continue the measured
           turn until the axle has swung onto the selected first side. */
        if (isExit || !route.mapEntry || route.side * route.yaw >= 200L ||
            route.side * stripe >= 0) correction += stripe;
    }
    correction = Ring_Limit(correction, -175, 175);
    if (route.travel >= ((!isExit && route.mapEntry) ? 1130L : RING_CLEAR_SUM) &&
        (narrow || (route.travel >= 1250L && (bits == 7U || bits == 28U))) &&
        route.side * route.yaw >= 166L &&
        route.side * route.yaw <= 365L) {
        if (++route.centered >= 3U) {
            route.phase = isExit ? ON_OUTER_LINE : ON_HEXAGON;
            if (!isExit) {
                route.ringTravel = route.travel;
                route.ringYaw = route.side * route.yaw;
            }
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
    if (gap.rectangleCreep) {
        state->TrackState = TRACK_STATE_LOST;
        Track_SetPwm(state, RECTANGLE_CREEP_PWM, RECTANGLE_CREEP_PWM);
        return;
    }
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
        if (gap.shoulder != side || (now - gap.shoulderAt > 12U &&
            !(gap.edge == side && now - gap.edgeAt <= 18U))) gap.shoulderFirst = now;
        gap.shoulder = (int8_t)side;
        gap.shoulderAt = now;
    }
    if (bits == 16U || bits == 24U || bits == 3U || bits == 1U) {
        gap.edge = (int8_t)side;
        gap.edgeAt = now;
    } else if (bits & 4U) {
        if (!(bits & 17U) || gap.edge != side) gap.edge = 0;
        if (now - gap.shoulderAt > 48U) gap.shoulder = 0;
    }
}

/* The bar is ahead of the axle. Remove steering as soon as the bar moves
   back toward center, while the caster and wheels still carry yaw momentum. */
static uint8_t Track_FollowNarrow(Car_ControlState_t *state, uint32_t now, uint8_t bits)
{
    int target, base, step, preCut;
    uint8_t middle = bits & 14U;
    uint32_t dt;
    if (gap.phase != GAP_IDLE || Ring_Selecting() || route.phase == JUNCTION_LOST || route.crossing)
        return 0;
    /* An outer probe plus its neighbor, with the center already off the
       stripe, is a turn request. Let the edge controller drive that pattern. */
    if (!bits || bits == 16U || bits == 24U || bits == 1U || bits == 3U) {
        follow.active = 0;
        return 0;
    }
    switch (middle) {
    case 12: target = -56; break;
    case 6:  target =  56; break;
    case 8:  target = -112; break;
    case 2:  target =  112; break;
    default: target = 0; break; /* centered or balanced across the middle */
    }
    if (route.phase == FIND_ENTRY && route.armed && route.entryRunup >= 460L &&
        (bits == 30U || bits == 15U || route.candidate)) target = 0;
    dt = now - follow.at;
    if (!follow.active) {
        follow.trim = 0;
        dt = 6;
        follow.active = 1;
    }
    follow.at = now;
    if (dt > 24U) dt = 24U;
    if (TRACK_GYRO_ASSIST && Imu_Ready())
    {
        /* Band controller around the yaw rate the mask is asking for.
           - clearly under-rotating (tyre slip / heavy car): add differential
           - clearly over-rotating (drifting into the bend): take it away
           Inside the band nothing changes, so straight-line behaviour is
           bit-for-bit the old one. */
        float rate = Imu_RateDps();
        float want = (float)target * TRACK_RATE_PER_TRIM;
        float absWant = want < 0.0f ? -want : want;
        if (absWant > 6.0f)
        {
            float lo = absWant * TRACK_RATE_BAND_LO;
            float hi = absWant * TRACK_RATE_BAND_HI;
            float absRate = rate < 0.0f ? -rate : rate;
            int sameSign = (rate >= 0.0f) == (want >= 0.0f);
            if (absRate < lo)
            {
                int boost = (int)((absWant - absRate) * TRACK_RATE_BOOST_K);
                if (boost > TRACK_RATE_BOOST_MAX) boost = TRACK_RATE_BOOST_MAX;
                if (!sameSign)
                {
                    /* Rate is in the wrong direction: steer harder, the sign
                       already points the way we want to go. */
                    boost = boost;
                }
                target += want >= 0.0f ? boost : -boost;
            }
            else if (absRate > hi && sameSign)
            {
                int damp = (int)((absRate - hi) * TRACK_RATE_DAMP_K);
                if (damp > TRACK_RATE_DAMP_MAX) damp = TRACK_RATE_DAMP_MAX;
                target -= rate >= 0.0f ? damp : -damp;
            }
        }
    }
    else
    {
        target -= (int)Ring_Limit(follow.yawRate * 2, -30, 30);
    }
    step = (int)dt * 6;
    follow.trim += (int16_t)Ring_Limit(target - follow.trim, -step, step);
    /* A bar that already straddles three or more probes (or reaches an outer
       probe) is a bend, not a straight: shed speed before the geometry asks
       for a large differential, otherwise the car arrives too fast and the
       differential saturates -> the chassis runs wide and leaves the tape. */
    preCut = 0;
    if (TRACK_CORNER_PRESLOW > 0)
    {
        int cnt = 0;
        uint8_t m = bits;
        while (m) { cnt += (int)(m & 1U); m >>= 1; }
        if (cnt >= 3 || (bits & 17U)) preCut = TRACK_CORNER_PRESLOW;
    }
    base = TRACK_BASE_PWM - straightSpeedCut - preCut;
    {
        /* Shed speed into the bend: at full base a differential-limited car
           cannot hold the radius of a 135-degree vertex. */
        int mag = follow.trim < 0 ? -follow.trim : follow.trim;
        int cut = (int)((long)mag * TRACK_TURN_CUT_PER) / 100;
        if (cut > TRACK_TURN_CUT_MAX)
        {
            cut = TRACK_TURN_CUT_MAX;
        }
        base -= cut;
    }
    g_TrackForceCenterDirection = 0;
    g_TrackForceCenterCycles = 0;
    if (middle == 4U || middle == 14U) {
        state->TrackState = TRACK_STATE_CENTER;
    } else if (middle == 0U || middle == 10U) {
        state->TrackState = TRACK_STATE_CROSSROAD;
    } else {
        state->Track.LastDirection = bits & 8U ? -1 : 1;
        state->TrackState = bits & 8U ? TRACK_STATE_TURN_LEFT : TRACK_STATE_TURN_RIGHT;
    }
    Track_SetPwm(state, (int16_t)(base + follow.trim + route.straightTrim), (int16_t)(base - follow.trim));
    return 1;
}

static uint8_t Gap_Rejoin(Car_ControlState_t *state);

static uint8_t Gap_IsScanning(void)
{
    return gap.phase == GAP_SCAN_LEFT || gap.phase == GAP_SCAN_RIGHT || gap.phase == GAP_ALIGN;
}

static void Gap_Pivot(Car_ControlState_t *state, int16_t pwm)
{
    state->TrackState = pwm > 0 ? TRACK_STATE_TURN_LEFT : TRACK_STATE_TURN_RIGHT;
    Track_SetPwm(state, -pwm, pwm);
}

/* Encoder difference is relative to the heading when the probes lost
   the stripe. Once both sides have been checked, settle on that heading. */
static uint8_t Gap_UpdateScan(Car_ControlState_t *state, uint32_t now, int32_t yawStep)
{
    int32_t trim;
    if (now - gap.started >= GAP_SCAN_TIMEOUT_MS) {
        if (now - route.lastPulse > 700U) return Ring_NoPulse(state);
        return Ring_Fail(state);
    }
    if (gap.phase == GAP_SCAN_LEFT && gap.yaw >= GAP_SCAN_ANGLE) gap.phase = GAP_SCAN_RIGHT;
    if (gap.phase == GAP_SCAN_RIGHT && gap.yaw <= -GAP_SCAN_ANGLE) gap.phase = GAP_ALIGN;
    if (gap.phase == GAP_SCAN_LEFT || gap.phase == GAP_SCAN_RIGHT) {
        Gap_Pivot(state, gap.phase == GAP_SCAN_LEFT ? GAP_SCAN_PWM : -GAP_SCAN_PWM);
        return 1;
    }
    if (gap.yaw < -GAP_ALIGN_WINDOW || gap.yaw > GAP_ALIGN_WINDOW) {
        gap.aligned = 0;
        trim = Ring_Limit(-gap.yaw * 2L - yawStep, -GAP_SCAN_PWM, GAP_SCAN_PWM);
        if (gap.yaw < 0 && trim < 90) trim = 90;
        if (gap.yaw > 0 && trim > -90) trim = -90;
        Gap_Pivot(state, (int16_t)trim);
        return 1;
    }
    if (yawStep < -GAP_ALIGN_STOP_RATE || yawStep > GAP_ALIGN_STOP_RATE) gap.aligned = 0;
    else ++gap.aligned;
    if (gap.aligned < 2U) {
        Track_Stop(state);
        return 1;
    }
    gap.phase = GAP_CROSS;
    gap.started = now;
    gap.hitActive = gap.centerActive = 0;
    return 0;
}

/* Wheel counts arrive every 36 ms. Bound the brief-dropout exception
   in time as well as distance while cruising at the higher PWM. */
static int Gap_IsBrief(uint32_t now)
{
    return gap.travel < GAP_BRIEF_SUM && now - gap.crossStart <= 72U;
}

static void Gap_DriveForward(Car_ControlState_t *state, uint32_t now, uint8_t bits)
{
    int32_t trim;
    int left = (bits & 16U ? 2 : 0) + (bits & 8U ? 1 : 0);
    int right = (bits & 1U ? 2 : 0) + (bits & 2U ? 1 : 0);
    /* On white hold the entry heading. On first contact pull the sensor
       bar back over the stripe while both wheels keep moving forward. */
    if (bits && (gap.travel >= GAP_REJOIN_SUM || (Gap_IsBrief(now) && (bits & 4U)) ||
                 (gap.centerActive && now - gap.centerSince >= GAP_STRIPE_CONFIRM_MS))) {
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
        trim = Ring_Limit(gap.yaw * TRACK_GAP_TRIM_NUM / TRACK_GAP_TRIM_DEN -
                          (int32_t)(Imu_RateDps() * (float)TRACK_GAP_RATE_K),
                          -TRACK_GAP_TRIM_MAX, TRACK_GAP_TRIM_MAX);
    }
    state->TrackState = bits ? TRACK_STATE_CENTER : TRACK_STATE_LOST;
    Track_SetPwm(state, (int16_t)(GAP_STRAIGHT_PWM + trim), (int16_t)(GAP_STRAIGHT_PWM - trim));
}

/* A lone far probe on the outside can see the incoming leg when the
   caster swings. Hold course in the mapped rectangle until the next
   sample either sees the turn side or confirms the blank. */
static uint8_t Track_RectangleMask(uint8_t bits, int turn)
{
    if (gap.phase != GAP_IDLE && gap.phase != GAP_CAPTURE) return bits;
    if ((turn < 0 && (bits == 16U || bits == 24U)) ||
        (turn > 0 && (bits == 1U || bits == 3U))) return 4U;
    return bits;
}

void Track_Control_Observe(Car_ControlState_t *state, uint32_t now, uint8_t bits)
{
    uint32_t interval = now - gap.observed;
    int rectangleTurn, offset;
    if (!state) return;
    rectangleTurn = Track_RectangleTurn();
    if (bits) {
        /* Adjacent inner probes are ordinary steering. A separated pair
           or any outer probe resets the one-second approach history. */
        if (!lineHistory.seen || interval > 40U || (bits & 17U) || bits == 10U ||
            !Track_Control_OnMainLine() || route.crossing) lineHistory.cleanSince = now;
        lineHistory.seen = 1;
    }
    bits = Track_RectangleMask(bits, rectangleTurn);
    offset = Track_SingleOffset(bits);
    if (route.phase == JUNCTION_LOST) {
        /* A failed island entry used to park the car for good. If the stripe
           is back under the bar, restart the line follower after a pause. */
        if (bits & 4U) {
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

    if (Gap_IsScanning()) {
        if (!gap.hitActive || interval > GAP_WHITE_MS) gap.hitSince = now;
        gap.hitActive = bits != 0;
        if (bits && now - gap.hitSince >= 9U) {
            gap.hint = (gap.phase == GAP_SCAN_LEFT ||
                        (gap.phase == GAP_ALIGN && gap.yaw > 0)) ? 1 : -1;
            gap.phase = GAP_TURN_TO_LINE;
            gap.yaw = gap.travel = 0;
            gap.started = now;
            gap.firstTick = 1;
            Gap_FollowHit(state, now, bits);
        }
        return;
    }

    if (Ring_Selecting() && gap.phase == GAP_IDLE) {
        if (bits && route.phase == SELECT_ENTRY) {
            route.selectedEdge = bits == (route.side > 0 ? 16U : 1U);
            route.selectedEdgeAt = now;
        }
        if (!route.branchWhite) route.whiteAt = now;
        route.branchWhite = bits == 0U;
        /* Keep the selected stripe through a brief sensor dropout. */
        if (bits || route.phase == SELECT_EXIT ||
            (route.phase == SELECT_ENTRY && route.mapEntry && route.travel < 1130L) ||
            now - route.whiteAt < 105U) return;
    } else route.branchWhite = route.selectedEdge = 0;
    if (!bits && gap.phase == GAP_IDLE && gap.seenLine) {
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
            gap.edge == gap.trackSide && now - gap.edgeAt <= GAP_EDGE_MEMORY_MS &&
            now - gap.sideSince >= 42U && gap.sideTurn >= 66L)
            cornerSide = gap.trackSide;
        if (!noHeading && elbow) gap.minTurnYaw = 175U; /* about 20 degrees */
        if (mainLine && !noHeading && rectangleTurn) {
            cornerSide = (int8_t)-rectangleTurn;
            gap.minTurnYaw = 400U; /* ignore the incoming tape for the first 46 degrees */
            gap.rectangleCreep = !elbow;
        }
        if (noHeading || (mainLine && !cornerSide)) {
            gap.phase = GAP_CROSS;
            gap.crossStart = gap.started = now;
            gap.travel = gap.yaw = 0;
            gap.centered = 0;
            gap.captureTrim = 0;
            gap.firstTick = 1;
            gap.lastLineTravel = 0;
            /* Freeze eligibility at the white edge. Waiting in the blank
               cannot make a corner or a junction qualify for a sweep. */
            gap.scanPending = !TRACK_GAP_GLIDE && mainLine && !noHeading &&
                              !route.crossing && !route.candidate &&
                              lineHistory.seen && interval <= 40U &&
                              now - lineHistory.cleanSince >= GAP_SCAN_CLEAN_MS;
            gap.entryEdge = gap.edge && now - gap.edgeAt <= 36U &&
                            gap.edge == gap.shoulder && now - gap.shoulderAt <= GAP_EDGE_MEMORY_MS ?
                            gap.edge : 0;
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
    /* The previous bend is published after a straight settles. It can
       become available one encoder tick after the first blank sample. */
    if (gap.phase == GAP_CROSS && !bits && now - gap.crossStart >= GAP_WHITE_MS &&
        gap.travel < 200L && rectangleTurn) {
        gap.minTurnYaw = 400U;
        gap.rectangleCreep = 1;
        gap.hint = (int8_t)rectangleTurn;
        gap.phase = GAP_SEEK;
        gap.yaw = 0;
        gap.started = now;
        gap.firstTick = 1;
        Gap_TurnCorner(state);
    }
    if (gap.phase == GAP_CROSS) {
        int centeredStripe = bits == 4U || bits == 6U || bits == 12U || bits == 14U ||
                             bits == 7U || bits == 15U || bits == 28U || bits == 30U ||
                             bits == 2U || bits == 8U;
        /* On this course the real blank is 120 mm. A sustained adjacent
           pair on the same edge within the first 80 mm is a visible leg. */
        int pairSide = bits == 24U ? 1 : (bits == 3U ? -1 : 0);
        if (bits) gap.scanPending = 0;
        if (pairSide != gap.pairSide || interval > GAP_WHITE_MS) gap.pairSince = now;
        gap.pairSide = (int8_t)pairSide;
        if (pairSide && gap.travel < 550L && now - gap.pairSince >= 18U &&
            gap.entryEdge == -pairSide) {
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
        /* Past 29 mm of blank any stripe under the bar is the far strand,
           even when it lands on an outer probe because the car drifted. */
        if (bits && gap.travel >= 200L && now - gap.hitSince >= 18U) {
            Gap_Rejoin(state);
            return;
        }
        /* Only a sustained stripe ends the distance budget for the last
           blank. A single glint in a long gap cannot extend that budget. */
        if (bits && now - gap.hitSince >= 36U && gap.travel > gap.lastLineTravel) {
            gap.lastLineTravel = gap.travel;
            gap.started = now;
        }
        /* A center fleck partway through a 120 mm blank is too early for
           the far boundary. A continuous stripe can still end a shorter gap. */
        if (centeredStripe && now - gap.centerSince >= 9U &&
            (Gap_IsBrief(now) || gap.travel >= GAP_REJOIN_SUM || now - gap.centerSince >= GAP_STRIPE_CONFIRM_MS)) {
            Gap_Rejoin(state);
        } else {
            if (!(bits & 4U) || (bits & 17U)) gap.centered = 0;
            Gap_DriveForward(state, now, bits);
            return;
        }
    }
    /* Let the probe bar cross the weak patch before committing to a turn. */
    if (gap.rectangleCreep) {
        int center = (bits & 4U) && !(bits & 17U);
        if (!center || !gap.centerActive || interval > GAP_WHITE_MS)
            gap.centerSince = now;
        gap.centerActive = (uint8_t)center;
        if (center && now - gap.centerSince >= GAP_WHITE_MS) Gap_Rejoin(state);
        else {
            Gap_TurnCorner(state);
            return;
        }
    }
    /* The forward-mounted bar can brush the incoming stripe while the
       chassis has barely started the corner. Hold the turn
       until the axle has turned enough for an outgoing stripe to be usable. */
    if (gap.phase == GAP_SEEK && gap.minTurnYaw &&
        gap.hint * gap.yaw < gap.minTurnYaw) {
        Gap_TurnCorner(state);
        return;
    }
    if (!bits) return;
    if (gap.phase == GAP_IDLE) {
        Gap_RecordCorner(now, bits);
        if (route.crossing || Track_FollowNarrow(state, now, bits)) return;
        if (offset) {
            g_TrackForceCenterDirection = offset < 0 ? -1 : 1;
            Track_CorrectProbe(state, offset);
        } else if ((bits & 4U) && g_TrackForceCenterDirection) {
            int16_t base = TRACK_BASE_PWM;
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
    int32_t dl = (route.leftSign ? route.leftSign : 1) *
                 (int32_t)state->Encoder.LeftDelta;
    int32_t dr = (route.rightSign ? route.rightSign : 1) *
                 (int32_t)state->Encoder.RightDelta;
    int32_t trim;
    if (gap.phase == GAP_IDLE) {
#if TRACK_GAP_GLIDE
        /* White arrived before the approach history was clean (after a
           corner, after a sweep, after a ring attempt). Parking the car
           there is what used to end a run at the gap: cross it instead. */
        if (gap.seenLine) {
            gap.phase = GAP_CROSS;
            gap.crossStart = gap.started = now;
            gap.travel = gap.yaw = 0;
            gap.centered = 0;
            gap.captureTrim = 0;
            gap.firstTick = 1;
            gap.lastLineTravel = 0;
            gap.hitActive = gap.centerActive = 0;
            gap.hitSince = gap.centerSince = now;
            gap.scanPending = 0;
            gap.entryEdge = 0;
            Track_YawSync();
        } else
#endif
        {
            state->TrackState = TRACK_STATE_LOST;
            Track_Stop(state);
            return 1;
        }
    }
    /* The first encoder sample includes motion from before the white edge. */
    if (gap.firstTick) {
        gap.firstTick = 0;
        dl = dr = 0;
        Track_YawSync();
    }
    if (gap.rectangleCreep) {
        if (now - gap.started < RECTANGLE_CREEP_MS) {
            Gap_TurnCorner(state);
            return 1;
        }
        gap.rectangleCreep = 0;
        dl = dr = 0;
        Track_YawSync();
    }
    gap.yaw += Track_YawStep(dr - dl);
    if (Gap_IsScanning() && Gap_UpdateScan(state, now, dr - dl)) return 1;
    if (gap.phase == GAP_CROSS) {
        gap.travel += dl + dr;
        if (gap.scanPending && !bits && now - gap.whiteAt >= GAP_WHITE_MS) {
            gap.phase = GAP_SCAN_LEFT;
            gap.started = now;
            gap.scanPending = gap.hitActive = gap.aligned = 0;
            Gap_Pivot(state, GAP_SCAN_PWM);
            return 1;
        }
        if ((bits & 4U) && !(bits & 17U) && ++gap.centered >= 2U &&
            (Gap_IsBrief(now) || gap.travel >= GAP_REJOIN_SUM || now - gap.centerSince >= GAP_STRIPE_CONFIRM_MS))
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
            /* The next elbow can arrive while the previous stripe is
               still being captured. Treat it as a new approach. */
            int rectangleTurn = Track_RectangleTurn();
            if (rectangleTurn) {
                gap.rectangleCreep = 1;
                gap.hint = (int8_t)rectangleTurn;
                gap.minTurnYaw = 400U;
                gap.started = now;
            }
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


/* A sharp corner leaves only one edge pair on the bar. Pivot in place and
   stop on the gyro angle instead of the next sensor mask: the mask arrives
   late at speed and wheel counts under-read while the tyres scrub. */
static uint8_t Track_GyroTurn(Car_ControlState_t *state, uint32_t now, uint8_t bits)
{
    int8_t dir;
    int32_t need, pwm;
    if (!TRACK_GYRO_ASSIST || !Imu_Ready() || gap.phase != GAP_IDLE ||
        Ring_Selecting() || route.phase == JUNCTION_LOST || route.crossing ||
        (int32_t)(now - gyroTurnHoldUntil) < 0)
    {
        gyroTurn.active = 0U;
        return 0U;
    }
    dir = (bits == 16U || bits == 24U) ? -1 : ((bits == 1U || bits == 3U) ? 1 : 0);
    if (!dir)
    {
        gyroTurn.active = 0U;
        return 0U;
    }
    if (!gyroTurn.active)
    {
        gyroTurn.active = 1U;
        gyroTurn.dir = dir;
        gyroTurn.yaw0 = Imu_YawCounts();
        gyroTurn.turned = 0L;
        gyroTurn.at = now;
    }
    gyroTurn.turned = (Imu_YawCounts() - gyroTurn.yaw0) * (int32_t)dir;
    need = (int32_t)TRACK_GTURN_MIN_DEG * 9L;
    if ((gyroTurn.turned >= need && (bits & 4U)) ||
        gyroTurn.turned >= (int32_t)TRACK_GTURN_MAX_DEG * 9L ||
        now - gyroTurn.at >= TRACK_GTURN_TIMEOUT_MS)
    {
        gyroTurn.active = 0U;
        gyroTurnHoldUntil = now + TRACK_GTURN_HOLD_MS;
        Track_YawSync();
        return 0U;
    }
    pwm = TRACK_GTURN_PWM;
    if (gyroTurn.turned > need)
    {
        pwm = TRACK_GTURN_PWM / 2;
    }
    state->Track.LastDirection = dir;
    state->TrackState = dir < 0 ? TRACK_STATE_TURN_LEFT : TRACK_STATE_TURN_RIGHT;
    Track_SetPwm(state, (int16_t)(dir * pwm), (int16_t)(-dir * pwm));
    return 1U;
}

static uint8_t Track_SeekRun(Car_ControlState_t *state, uint32_t now, uint8_t bits)
{
    int32_t dl, dr, step, travel;

    if (route.phase != JUNCTION_LOST) {
        if (seek.active) Track_SeekReset();
        return 0;
    }
    if (!seek.active) {
        /* Do not react to a single white sample: a bend brushes the bar with
           white for a few tens of ms and the normal corner logic handles it.
           Only a genuinely lost line (TRACK_SEEK_DELAY_MS of white) sweeps. */
        if (!gap.whiteAt || (int32_t)(now - gap.whiteAt) < (int32_t)TRACK_SEEK_DELAY_MS) {
            return 1;   /* hold still for the grace period */
        }
        Track_SeekReset();
        seek.active = 1U;
        seek.dir = 1;
        seek.leg = TRACK_SEEK_LEG;
        seek.fwdGoal = TRACK_SEEK_FWD_STEP;
        seek.started = now;
        Track_Stop(state);
        state->TrackState = TRACK_STATE_LOST;
        return 1;
    }
    if (bits) {
        Track_Control_Reset(state);
        route.phase = FIND_ENTRY;
        route.armed = 0U;
        route.entryRunup = 0;
        route.observed = now;
        return 1;
    }
    if (seek.gaveUp || now - seek.started >= TRACK_SEEK_TIMEOUT_MS) {
        seek.gaveUp = 1U;
        return Ring_Fail(state);
    }

    dl = state->Encoder.LeftDelta;
    dr = state->Encoder.RightDelta;
    step = dl > dr ? dl - dr : dr - dl;
    if (step < 0) step = -step;
    travel = (dl > 0 ? dl : -dl) + (dr > 0 ? dr : -dr);

    if (seek.forward) {
        seek.moved += travel;
        if (seek.moved < seek.fwdGoal) {
            state->TrackState = TRACK_STATE_LOST;
            Track_SetPwm(state, TRACK_SEEK_FWD_PWM, TRACK_SEEK_FWD_PWM);
            return 1;
        }
        seek.forward = 0U;
        seek.moved = 0;
        seek.turned = 0;
        seek.dir = (int8_t)(-seek.dir);
        if (seek.fwdGoal < TRACK_SEEK_FWD_MAX) seek.fwdGoal += TRACK_SEEK_FWD_STEP;
    }

    seek.turned += step;
    if (seek.turned >= seek.leg) {
        seek.turned = 0;
        seek.forward = 1U;
        seek.moved = 0;
        if (seek.leg < TRACK_SEEK_LEG_MAX) seek.leg += TRACK_SEEK_LEG_GROW;
        state->TrackState = TRACK_STATE_LOST;
        Track_SetPwm(state, TRACK_SEEK_FWD_PWM, TRACK_SEEK_FWD_PWM);
        return 1;
    }

    state->TrackState = TRACK_STATE_LOST;
    if (seek.dir > 0) Track_SetPwm(state, TRACK_SEEK_PWM, -TRACK_SEEK_PWM);
    else              Track_SetPwm(state, -TRACK_SEEK_PWM, TRACK_SEEK_PWM);
    return 1;
}

void Track_Control_RunMask(Car_ControlState_t *state, uint32_t now, uint8_t bits)
{
    int offset;
    if (!state) return;

    bits = Track_RectangleMask(bits, Track_RectangleTurn());
    offset = Track_SingleOffset(bits);
    Track_UpdateStraight(bits);
    Track_Control_Observe(state, now, bits);
    Track_SampleEncoder(state, now, bits);
#if TRACK_SEEK_ENABLE
    if (route.phase == JUNCTION_LOST) { if (Track_SeekRun(state, now, bits)) return; }
#else
    if (route.phase == JUNCTION_LOST) { Ring_Fail(state); return; }
#endif
    if (state->Encoder.LeftDelta || state->Encoder.RightDelta) route.lastPulse = now;
    if (gap.trackSide && gap.phase == GAP_IDLE && Track_Control_OnMainLine()) {
        int dl, dr;
        Track_Control_ForwardDeltas(&state->Encoder, &dl, &dr);
        gap.sideTurn = Ring_Limit(gap.sideTurn + gap.trackSide * (dl - dr), -930L, 930L);
    }
    if ((!bits && !Ring_Selecting()) || gap.phase != GAP_IDLE) {
        if (route.phase == REJOIN_EXIT) route.centered = 0;
        if (Track_CheckGap(state, now, bits)) {
            int32_t dl = route.leftSign * (int32_t)state->Encoder.LeftDelta;
            int32_t dr = route.rightSign * (int32_t)state->Encoder.RightDelta;
            /* Update the ring odometry while a corner is being reacquired. */
            if (route.phase == ON_HEXAGON || route.phase == FIND_EXIT) {
                route.leg += dl + dr;
                route.ringTravel += dl + dr;
                route.legYaw += route.side * (dr - dl);
                route.ringYaw += route.side * (dr - dl);
            } else if (route.phase == SELECT_ENTRY || route.phase == SELECT_EXIT) {
                route.travel += dl + dr;
                route.yaw += dr - dl;
            }
            return;
        }
    }
    if (Track_RunJunction(state, now, bits)) return;
    if (Track_GyroTurn(state, now, bits)) return;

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
    }

    if (Track_FollowNarrow(state, now, bits)) return;
    if (offset) {
        Track_CorrectProbe(state, offset);
        return;
    }
    /* An adjacent inner/outer pair is the last ordinary mask left here.
       Use the side still seeing the line, including when the side changes. */
    if (bits == 24U || bits == 3U) {
        int direction = bits == 24U ? -1 : 1;
        int16_t inner = -TRACK_FORCE_CENTER_INNER_PWM;
        int16_t outer = TRACK_FORCE_CENTER_OUTER_PWM;
        if (g_TrackForceCenterDirection != direction) g_TrackForceCenterCycles = 0;
        g_TrackForceCenterDirection = (int8_t)direction;
        if (g_TrackForceCenterCycles < TRACK_FORCE_CENTER_MAX_CYCLES) ++g_TrackForceCenterCycles;
        if (g_TrackForceCenterCycles >= TRACK_FORCE_CENTER_MAX_CYCLES) {
            inner = -TRACK_CENTER_SEARCH_INNER_PWM;
            outer = TRACK_CENTER_SEARCH_OUTER_PWM;
        }
        state->Track.LastDirection = (int8_t)direction;
        state->TrackState = direction < 0 ? TRACK_STATE_TURN_LEFT : TRACK_STATE_TURN_RIGHT;
        Track_SetPwm(state, direction < 0 ? inner : outer, direction < 0 ? outer : inner);
    }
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
