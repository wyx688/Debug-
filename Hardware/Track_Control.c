#include "Track_Control.h"
#include "StableTrack.h"
#include "TrackProfile.h"
#include "TrackSensors.h"
#include "LapTrack.h"
#include "Encoder.h"
#include "Motor.h"
#include "MotionControl.h"
#include "Track.h"
#include "App_Config.h"
#include "CarBoard.h"
#include "TrackSettings.h"
#include <string.h>
#include <stdlib.h>

/* Four side probes steer; sustained inner-only hits anticipate a sharp fold. */
static TrackParameters controlSettings;
static TrackSensorMemory sensorMemory;

#define TRACK_BASE_PWM             ((int)controlSettings.baseSpeed)
#define TRACK_CROSSING_PWM         205
/* Steering commands are expressed in the former 7.4 V drive scale. */
#define TRACK_REFERENCE_MV         7400L
#define TRACK_PACK_MV              TRACK_REFERENCE_MV
#define TRACK_CUT_DECAY            4     /* speed cut release per cycle */
#define TRACK_SPEED_COUNTS_36MS    40 /* wheel sum, about 161 mm/s */
#define TRACK_MAX_SPEED_CUT        32
#define TRACK_PWM_MAX              520
#define TRACK_STEER_MAX             ((int)controlSettings.steerLimit)
#define TRACK_CORNER_PWM           ((int)controlSettings.cornerSpeed)
#define TRACK_CORNER_STEER_MAX     ((int)controlSettings.steerLimit * 280 / 235)
#define TRACK_CORNER_SLEW          24
#define TRACK_SPEED_TEST_STRAIGHT_BOOST 120 /* 80 PWM after battery scaling */
/* Higher settings extend only the confirmed long-straight drive envelope. */
#define TRACK_SPEED_TEST_BASE_MAX 460U
#define TRACK_SPEED_TEST_FULL_COMMAND ((int)(MOTOR_LEFT_PWM_MAX * TRACK_PACK_MV / TRACK_REFERENCE_MV))
#define TRACK_SPEED_TEST_MAX_BOOST ((int)(TRACK_SPEED_TEST_BASE_MAX - TRACK_SPEED_DEFAULT) * 3 / 2)
#define TRACK_SPEED_TEST_EXTRA_RANGE (TRACK_SPEED_TEST_MAX_BOOST - TRACK_SPEED_TEST_STRAIGHT_BOOST)
#define TRACK_SPEED_TEST_RING_BRAKE 2180L /* about 316 mm from the previous vertex */
#define TRACK_SPEED_TEST_CLEAN_MS  100U
#define TRACK_SPEED_TEST_OTHER_STRAIGHT_MS 36U
#define TRACK_SPEED_TEST_CAPTURE_SLEW 38
#define TRACK_SPEED_TEST_BOOST_CONFIRM_MS controlSettings.boostConfirmMs
#define TRACK_SPEED_TEST_BOOST_RISE 3 /* command units per ms */
#define LAUNCH_APPROACH_PWM         240
#define LAUNCH_ELBOW_MIN_YAW        400U /* about 46 degrees */
#define TRACK_SPIN_LIMIT          1400L /* about 160 degrees of net turn without rejoining */
#define TRACK_REJOIN_SUM           190L /* 27 mm of forward travel on the inner stripe */

static uint32_t lastEncoderAt;
static uint32_t encoderInterval;
static int16_t straightSpeedCut;
static int forwardCounts36;

/* Wheel count sums: about 6.9 counts/mm. Differential: 8.7 counts/degree. */
#define GAP_MAX_SUM                1240L /* 180 mm */
#define GAP_STRAIGHT_PWM           190
#define GAP_CROSS_TIMEOUT_MS       controlSettings.lostLineMs
#define GAP_EDGE_MEMORY_MS         144U
#define GAP_WHITE_MS               12U
#define GAP_BRIEF_SUM              120L  /* about 17 mm: small tape dropout */
#define GAP_REJOIN_SUM             490L  /* about 71 mm: start seeking gap exit */
#define GAP_STRIPE_CONFIRM_MS       45U
#define GAP_MAP_REJOIN_SUM          620L /* about 90 mm from the last black */
#define GAP_MAP_REJOIN_MS            18U
#define GAP_MAP_YAW_LIMIT           218L /* 25 degrees in wheel-difference counts */
#define GAP_MAP_YAW_LIMIT_MDEG    25000L
#define GAP_CAPTURE_PWM           ((int)controlSettings.cornerSpeed * 165 / 235)
#define SPEED_TEST_EXIT_EXTRA_PWM    24 /* 16 PWM counts after battery scaling */
#define SPEED_TEST_EXIT_MIN_SUM      30L /* about 4 mm of forward travel */
#define SPEED_TEST_EXIT_YAW_MDPS  60000L
#define RECTANGLE_CREEP_MS           72U
#define RECTANGLE_CREEP_PWM         160
#define RECTANGLE_EXIT_APPROACH_PWM 210
#define RECTANGLE_EXIT_STEER_PWM    135
#define RECTANGLE_EXIT_CREEP_MS      42U
#define GAP_SCAN_CLEAN_MS          1000U
#define GAP_SCAN_TIMEOUT_MS        2200U
#define GAP_SCAN_ANGLE              140L /* 16 degrees to either side */
#define GAP_SCAN_PWM                150
#define GAP_ALIGN_WINDOW             26L /* about 3 degrees */
#define GAP_ALIGN_STOP_RATE          12L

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
    uint8_t scanPending, aligned, rectangleCreep, launchTurn, rectangleExit;
    int8_t mapped;
    TrackImuSample entryHeading;
} gap;

static struct {
    int32_t turn, stripeTravel;
    uint8_t stopped;
} spin;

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
#define RING_REACQUIRE_INNER_PWM ((int)controlSettings.steerLimit * 120 / 235)
#define RING_REACQUIRE_OUTER_PWM ((int)controlSettings.cornerSpeed + (int)controlSettings.steerLimit * 195 / 235)
typedef enum {
    FIND_ENTRY, SELECT_ENTRY, ON_HEXAGON, FIND_EXIT, SELECT_EXIT,
    ON_OUTER_LINE, JUNCTION_LOST, REJOIN_EXIT
} RoutePhase;

static struct {
    RoutePhase phase;
    int8_t side, candidate, confirmed, leftSign, rightSign;
    uint8_t armed, centered, corners, noPulse, spurSamples;
    uint8_t crossing, fullBarBefore;
    uint32_t crossAt, oppositeAt;
    uint8_t oppositeSeen, mapEntry;
    uint32_t whiteAt, selectedEdgeAt;
    uint8_t branchWhite, selectedEdge;
    int32_t ringTravel, ringYaw, exitHeadingYaw;
    int8_t broadSide, approachPosition;   /* last narrow stripe, in half probe spacings */
    uint32_t approachAt;
    int32_t broadTravel, lastStep, startOffset, entryRunup, approachWindow, approachYaw;
    uint32_t observed;
    uint32_t first, last, confirmedAt, started, lastPulse;
    uint32_t exitSplitAt;
    uint32_t exitLineAt, exitCenterAt, exitControlAt;
    int32_t exitLineTravel, exitLineYaw;
    int16_t exitTrim, exitPosition;
    int32_t spurTravel;
    uint8_t exitSplitSeen;
    int32_t leftCalibration, rightCalibration, travel, yaw, leg, legYaw, legAverage;
    uint32_t failedAt;         /* when a junction attempt gave up */
} route;

static struct {
    TrackImuSample previous;
    int32_t milliDegrees;
    int8_t side;
    uint8_t active, haveSample, complete;
} ringTurn;

void Track_Control_ForwardDeltas(const Encoder_Sample_t *enc, int *left, int *right)
{
    if (TrackProfile_Current() == TRACK_PROFILE_STABLE) {
        StableTrack_ForwardDeltas(enc, left, right);
        return;
    }
    *left = *right = 0;
    if (route.leftSign && route.rightSign) {
        *left = route.leftSign * enc->LeftDelta;
        *right = route.rightSign * enc->RightDelta;
    }
}

uint8_t Track_Control_OnMainLine(void)
{
    if (TrackProfile_Current() == TRACK_PROFILE_STABLE) return StableTrack_OnMainLine();
    return gap.phase == GAP_IDLE && (route.phase == FIND_ENTRY || route.phase == ON_OUTER_LINE);
}

static uint8_t Ring_Selecting(void)
{
    return route.phase == SELECT_ENTRY || route.phase == SELECT_EXIT || route.phase == REJOIN_EXIT;
}

static uint8_t Track_SensorMask(uint32_t now, uint8_t bits)
{
    return TrackSensors_Hold(&sensorMemory, now, bits,
           gap.phase == GAP_IDLE && (!Ring_Selecting() ||
           ((route.phase == SELECT_ENTRY || route.phase == REJOIN_EXIT) &&
            route.travel >= RING_CLEAR_SUM)) && !route.crossing &&
           !route.candidate && !route.confirmed && !Track_AtMappedGap());
}

static struct {
    uint32_t at;
    int16_t trim;
    int16_t yawRate;
    int32_t integral;
    uint8_t active;
} follow;

static struct {
    int16_t maxBoost, boost, captureTrim, straightCommand;
    uint16_t cruiseCommand;
    uint32_t straightAt, captureAt, boostSince;
    uint8_t enabled, capturing, boostQualifying;
} speedProfile;

static TrackImuSample imuSample, previousImuSample;
static int32_t imuYawCorrection;

static uint8_t Ring_CanExit(uint32_t now)
{
    return ringTurn.active && ringTurn.complete && ringTurn.haveSample &&
           imuSample.valid && now - imuSample.at <= 36U;
}

static void Ring_OpenExit(uint32_t now)
{
    if (route.phase == ON_HEXAGON && Ring_CanExit(now)) {
        route.phase = FIND_EXIT;
        route.armed = 1U;
        route.candidate = route.confirmed = 0;
        route.spurSamples = 0;
        route.started = now;
    }
}

static void Ring_BeginTurn(uint32_t now)
{
    memset(&ringTurn, 0, sizeof(ringTurn));
    route.exitSplitSeen = 0U;
    route.exitSplitAt = 0U;
    ringTurn.active = 1U;
    ringTurn.side = route.side;
    ringTurn.previous = imuSample;
    ringTurn.haveSample = imuSample.valid && now - imuSample.at <= 36U;
}

void Track_Control_SetImu(TrackImuSample sample)
{
    if (TrackProfile_Current() == TRACK_PROFILE_STABLE) {
        StableTrack_SetImu(sample);
        return;
    }
    if (ringTurn.active) {
        if (sample.valid && ringTurn.haveSample &&
            sample.continuity == ringTurn.previous.continuity) {
            uint32_t elapsed = sample.at - ringTurn.previous.at;
            int32_t delta = sample.angleMilliDegrees - ringTurn.previous.angleMilliDegrees;
            if (elapsed && elapsed <= 36U && delta >= -16000L && delta <= 16000L) {
                ringTurn.milliDegrees += ringTurn.side * delta;
                if (ringTurn.milliDegrees >= 360000L) ringTurn.complete = 1U;
            }
        }
        ringTurn.previous = sample;
        ringTurn.haveSample = sample.valid;
    }
    imuSample = sample;
}

void Track_Control_UseSpeedProfile(uint16_t setting)
{
    int boost;
    if (TrackProfile_Current() == TRACK_PROFILE_STABLE) return;
    if (setting > TRACK_SPEED_TEST_MAX) setting = TRACK_SPEED_TEST_MAX;
    speedProfile.cruiseCommand = setting;
    boost = ((int)setting - (int)TRACK_SPEED_DEFAULT) * 3 / 2;
    speedProfile.straightCommand = setting > TRACK_SPEED_TEST_BASE_MAX ?
        (int16_t)(TRACK_PWM_MAX + (int32_t)(setting - TRACK_SPEED_TEST_BASE_MAX) *
        (TRACK_SPEED_TEST_FULL_COMMAND - TRACK_PWM_MAX) /
        (TRACK_SPEED_TEST_MAX - TRACK_SPEED_TEST_BASE_MAX)) : 0;
    speedProfile.enabled = setting != 0U;
    speedProfile.maxBoost = (int16_t)(boost < 0 ? 0 :
                              boost > TRACK_SPEED_TEST_MAX_BOOST ? TRACK_SPEED_TEST_MAX_BOOST : boost);
}

/* Positive yaw is a left turn. Preserve the wheel estimate when a sample
   is stale, or when a transfer error has interrupted gyro integration. */
static int32_t Track_FusedYaw(uint32_t now, uint32_t elapsed, int32_t wheelYaw)
{
    TrackImuSample current = imuSample;
    int32_t yaw = wheelYaw;
    uint32_t imuElapsed = current.at - previousImuSample.at;
    current.valid = current.valid && now - current.at <= 25U;
    if (current.valid && previousImuSample.valid && elapsed >= 12U && elapsed <= 100U &&
        current.continuity == previousImuSample.continuity && imuElapsed && imuElapsed <= 100U &&
        route.leftSign && route.rightSign) {
        int32_t milliDegrees = current.angleMilliDegrees - previousImuSample.angleMilliDegrees;
        /* 8.73 wheel-difference counts per degree for this chassis. */
        if (milliDegrees >= -50000L && milliDegrees <= 50000L) {
            int32_t difference = milliDegrees * 873L / 100000L - wheelYaw;
            if (difference > 105L) difference = 105L;
            if (difference < -105L) difference = -105L;
            yaw += difference * 3L / 5L;
        }
    }
    previousImuSample = current;
    return yaw;
}

static int16_t Track_ClampCommand(int16_t pwm)
{
    int limit = TRACK_SPEED_TEST_FULL_COMMAND;
    if (pwm < -limit)
    {
        return (int16_t)-limit;
    }
    if (pwm > limit)
    {
        return (int16_t)limit;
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
    int left, right;
    int32_t wheelYaw, yaw;
    lastEncoderAt = now;
    encoderInterval = elapsed;
    state->Encoder = encoder;
    state->SpeedLoop.LeftSpeed = (encoder.LeftDelta < 0) ? (int16_t)(-encoder.LeftDelta) : encoder.LeftDelta;
    state->SpeedLoop.RightSpeed = (encoder.RightDelta < 0) ? (int16_t)(-encoder.RightDelta) : encoder.RightDelta;
    Track_Control_ForwardDeltas(&encoder, &left, &right);
    /* Keep a short average of actual forward speed for the speed-test boost. */
    if (elapsed >= 12U && elapsed <= 100U && left > 0 && right > 0) {
        int counts = (left + right) * 36 / (int)elapsed;
        forwardCounts36 = forwardCounts36 > 0 ? (forwardCounts36 + counts + 1) / 2 : counts;
    } else {
        forwardCounts36 = 0;
    }
    wheelYaw = right - left;
    yaw = Track_FusedYaw(now, elapsed, wheelYaw);
    imuYawCorrection = yaw - wheelYaw;
    follow.yawRate = (elapsed >= 12U && elapsed <= 100U && left > 0 && right > 0) ?
                     (int16_t)(-yaw * 36L / (int)elapsed) : 0;
    if (elapsed < 12U || elapsed > 100U || left <= 0 || right <= 0 ||
        !(bits & 4U) || (bits & 17U) || !Track_Control_OnMainLine() ||
        state->SpeedLoop.LeftTarget <= 0 || state->SpeedLoop.RightTarget <= 0) {
        if (straightSpeedCut > 0) {
            straightSpeedCut -= TRACK_CUT_DECAY;
            if (straightSpeedCut < 0) straightSpeedCut = 0;
        }
        return;
    }
    /* The actuator speed PI now owns speed feedback. Avoid a second cruise-speed cut. */
    straightSpeedCut = 0;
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

    MotionControl_SetCommand(leftPwm, rightPwm);
}

static void Track_Stop(Car_ControlState_t *state)
{
    state->SpeedLoop.LeftTarget = 0;
    state->SpeedLoop.RightTarget = 0;
    state->SpeedLoop.BalanceCorrection = 0;
    MotionControl_Stop();
}

void Track_Control_Reset(Car_ControlState_t *state)
{
    if (TrackProfile_Current() == TRACK_PROFILE_STABLE) {
        StableTrack_Reset(state);
        return;
    }
    if (state == 0)
    {
        return;
    }

    controlSettings = *TrackProfile_Parameters();
    memset(&sensorMemory, 0, sizeof(sensorMemory));
    state->TrackState = TRACK_STATE_UNKNOWN;
    state->Track.ErrorLast = 0;
    state->Track.ErrorIntegral = 0;
    state->Track.LastDirection = 0;
    state->Track.LostRecoverCounter = 0U;
    lastEncoderAt = 0;
    encoderInterval = 0;
    previousImuSample.valid = 0;
    imuYawCorrection = 0;
    straightSpeedCut = 0;
    forwardCounts36 = 0;
    memset(&follow, 0, sizeof(follow));
    speedProfile.boost = speedProfile.captureTrim = 0;
    speedProfile.boostQualifying = 0U;
    speedProfile.straightAt = speedProfile.captureAt = 0U;
    speedProfile.capturing = 0U;
    memset(&route, 0, sizeof(route));
    memset(&ringTurn, 0, sizeof(ringTurn));
    memset(&gap, 0, sizeof(gap));
    memset(&lineHistory, 0, sizeof(lineHistory));
    memset(&spin, 0, sizeof(spin));
    Encoder_Clear();
    MotionControl_Begin(CarBoard_Millis());
}

Track_RouteStatus_t Track_Control_RouteStatus(void)
{
    if (TrackProfile_Current() == TRACK_PROFILE_STABLE) return StableTrack_RouteStatus();
    switch (route.phase) {
    case SELECT_ENTRY: case SELECT_EXIT: case REJOIN_EXIT: return TRACK_ROUTE_JUNCTION;
    case ON_OUTER_LINE: return TRACK_ROUTE_EXITED;
    case JUNCTION_LOST:
        if (spin.stopped) return TRACK_ROUTE_SPIN_LIMIT;
        return route.noPulse ? TRACK_ROUTE_NO_PULSE : TRACK_ROUTE_FAILED;
    default: return TRACK_ROUTE_FOLLOW;
    }
}

static void Track_ClearSpeedBoost(uint32_t now)
{
    speedProfile.boost = 0;
    speedProfile.boostQualifying = 0U;
    speedProfile.straightAt = now;
}

static void Track_ClearSteering(Car_ControlState_t *state)
{
    follow.active = 0;
    follow.integral = 0;
    Track_ClearSpeedBoost(gap.observed);
    speedProfile.capturing = 0U;
    memset(&state->Track, 0, sizeof(state->Track));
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

/* Sweep from the last heading to one side, then the other, about +/-20deg. */
static int32_t Track_SearchYaw(uint32_t elapsed)
{
    int32_t sweep = elapsed % 1200U;
    sweep = sweep < 300L ? sweep : sweep < 900L ? 600L - sweep : sweep - 1200L;
    return sweep * 175L / 300L;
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
    int mappedSide = Track_MapIslandSide();
    int8_t side = Ring_Spur(bits, now);
    uint32_t interval = now - route.observed;
    int8_t broad = (bits == 28U || bits == 30U) ? 1 :
                   (bits == 7U || bits == 15U) ? -1 : 0;
    Ring_OpenExit(now);
    side = Ring_Spur(bits, now);
    if (route.phase == FIND_ENTRY && mappedSide) {
        if (side != mappedSide) side = 0;
        if (broad != mappedSide) broad = 0;
    }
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
        memset(&ringTurn, 0, sizeof(ringTurn));
    }
    route.fullBarBefore = bits == 31U;
    if (route.crossing) {
        /* A square elbow can also cover the full bar. A one-sided
           trailing stripe returns control to the lane follower. */
        int elbow = bits == 16U || bits == 24U ? -1 :
                    (bits == 1U || bits == 3U ? 1 : 0);
        if (!elbow && now - route.crossAt < CROSS_CLEAR_MS) return;
        route.crossing = 0;
    }
    if (route.phase == FIND_ENTRY && (Track_SkipIslandEntry() || Track_AtMappedGap() || Track_RectangleTurn())) {
        route.candidate = route.confirmed = route.broadSide = 0;
        route.broadTravel = route.startOffset = 0;
        return;
    }
    if (!route.armed || gap.phase != GAP_IDLE ||
        (route.phase != FIND_ENTRY && route.phase != FIND_EXIT)) return;
    if (route.phase == FIND_ENTRY && mappedSide && route.entryRunup >= 1500L) {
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
        if (broad && (bits == 30U || bits == 15U) && route.broadTravel >= 36L * 150L) {
            route.confirmed = broad;
            route.confirmedAt = now;
            route.startOffset = route.broadTravel / 36L;
        }
    }
    if (route.phase == FIND_EXIT) {
        uint8_t stripe = bits;
        if (!Ring_CanExit(now)) {
            route.candidate = route.confirmed = 0;
            route.exitSplitSeen = route.spurSamples = 0;
            return;
        }
        if (stripe) {
            while (!(stripe & 1U)) stripe >>= 1;
            if (stripe & (stripe + 1U)) {
                route.exitSplitAt = now;
                route.exitSplitSeen = 1U;
                /* Preserve an unambiguous island-side branch rejection. */
                if (!side) side = -route.side;
            }
        }
    }
    /* At speed the separated fork may last only three fast polls. A clean
       center stripe may finish confirmation, using only post-360 evidence. */
    if (route.phase == FIND_EXIT && !side && bits == 4U && route.candidate == -route.side &&
        route.spurSamples >= 3U && route.exitSplitSeen && now - route.exitSplitAt <= 60U)
        side = -route.side;
    if (!side) {
        if (!(bits & 4U) || (bits & 17U) || now - route.last > (route.phase == FIND_ENTRY ? 12U : 6U))
            route.candidate = 0;
        return;
    }
    if (route.phase == FIND_ENTRY && route.entryRunup < 460L) return;
    if (route.phase == FIND_EXIT && side != -route.side) return;
    if (route.phase == FIND_EXIT && (!route.exitSplitSeen || now - route.exitSplitAt > 90U)) return;
    /* Three actual sightings of the same spur can straddle a brief return
       to the center stripe. The motor tick can repeat a poll timestamp. */
    if (route.candidate != side || now - route.last > (route.phase == FIND_ENTRY ? 12U : 8U)) {
        route.first = now;
        route.spurSamples = 1;
        route.spurTravel = 0;
    } else if (now != route.last) {
        if (route.spurSamples < 3U) ++route.spurSamples;
        route.spurTravel += route.lastStep * (int32_t)(now - route.last);
    }
    route.candidate = side;
    route.last = now;
    if (now - route.first >= (route.phase == FIND_EXIT ? 18U : 12U) &&
        route.spurSamples >= 3U && route.spurTravel >= 36L * 55L) {
        route.confirmed = side;
        route.confirmedAt = now;
        route.startOffset = 0;
    }
}

/* Position of the selected contiguous black stripe, in sensor spacings x 50.
   When both outgoing stripes are visible, the inside stripe enters the ring
   and the outside stripe exits it. Positive position is to the car's left. */
#define Ring_Stripe TrackSensors_Stripe

static uint8_t Ring_Fail(Car_ControlState_t *state)
{
    if (route.phase != JUNCTION_LOST) route.failedAt = CarBoard_Millis();
    route.phase = JUNCTION_LOST;
    state->TrackState = TRACK_STATE_LOST;
    Track_Stop(state);
    return 1;
}

static uint8_t Track_StopForSpin(Car_ControlState_t *state)
{
    spin.stopped = 1;
    return Ring_Fail(state);
}

static uint8_t Track_SpinLimit(Car_ControlState_t *state, uint8_t bits)
{
    int left, right;
    if (route.phase != FIND_ENTRY && route.phase != ON_OUTER_LINE) {
        spin.turn = spin.stripeTravel = 0;
        return 0;
    }
    Track_Control_ForwardDeltas(&state->Encoder, &left, &right);
    /* Steering corrections in opposite directions cancel. */
    spin.turn += right - left + imuYawCorrection;
    if ((gap.phase == GAP_IDLE || gap.phase == GAP_CAPTURE || gap.phase == GAP_TURN_TO_LINE) &&
        !route.crossing && bits && !(bits & 17U) && bits != 10U && left > 0 && right > 0) {
        /* On a single inner stripe both wheels can advance while the
           center probe is still white. Give the correction time to settle. */
        if (spin.stripeTravel < TRACK_REJOIN_SUM) spin.stripeTravel += left + right;
        if (spin.stripeTravel >= TRACK_REJOIN_SUM) spin.turn = 0;
        return 0;
    }
    spin.stripeTravel = 0;
    if (labs(spin.turn) < TRACK_SPIN_LIMIT) return 0;
    return Track_StopForSpin(state);
}

static uint8_t Ring_NoPulse(Car_ControlState_t *state)
{
    route.noPulse = 1;
    return Ring_Fail(state);
}

static uint8_t Ring_SingleStripe(uint8_t bits)
{
    if (!bits || bits == 31U || bits == 15U || bits == 30U) return 0;
    while (!(bits & 1U)) bits >>= 1;
    return (bits & (bits + 1U)) == 0;
}

static void Ring_StartExitCapture(Car_ControlState_t *state, uint32_t now)
{
    route.phase = REJOIN_EXIT;
    route.started = route.exitControlAt = now;
    route.exitLineAt = route.exitCenterAt = 0;
    route.exitTrim = (state->SpeedLoop.RightTarget - state->SpeedLoop.LeftTarget) / 2;
    route.centered = 0;
    Track_ClearSteering(state);
}

/* A live side stripe is valid guidance. Only total loss starts the bounded
   yaw-guided search; the center probe is not required to finish capture. */
static uint8_t Ring_RejoinExit(Car_ControlState_t *state, uint8_t bits, int32_t step)
{
    uint32_t now = CarBoard_Millis(), dt = now - route.exitControlAt;
    int single = Ring_SingleStripe(bits), live = bits && bits != 31U;
    int target, base = TRACK_CORNER_PWM;
    int32_t heading = Ring_Limit(route.exitHeadingYaw - route.yaw, -262L, 262L);
    int32_t rate = imuSample.valid && now - imuSample.at <= 36U ?
                   imuSample.yawMilliDegreesPerSec : -follow.yawRate * 3180L;
    (void)step;
    if (!ringTurn.active || !ringTurn.complete) return Ring_Fail(state);
    route.exitControlAt = now;
    if (live) {
        int position = Ring_Stripe(bits, -route.side);
        if (position * route.exitPosition < 0) route.exitCenterAt = 0;
        route.exitPosition = (int16_t)position;
        route.exitLineAt = now;
        route.exitLineTravel = route.travel;
        route.exitLineYaw = route.yaw;
        route.started = now;
    }
    if (!route.exitLineAt || now - route.exitLineAt > controlSettings.lostLineMs ||
        route.travel - route.exitLineTravel > GAP_MAX_SUM) return Ring_Fail(state);
    if (single && !(bits & 17U) && labs(rate) < 60000L &&
        route.lastStep > 0 && now - route.lastPulse <= 108U) {
        if (!route.exitCenterAt) route.exitCenterAt = now;
        if (now - route.exitCenterAt >= 48U && route.travel >= RING_CLEAR_SUM) {
            route.phase = ON_OUTER_LINE;
            ringTurn.active = 0;
            route.travel = 0;
            memset(&gap, 0, sizeof(gap));
            gap.seenLine = 1U;
            gap.observed = now;
            Track_ClearSteering(state);
            return 0;
        }
    } else route.exitCenterAt = 0;
    target = route.exitPosition * controlSettings.kp100 / (live ? 125 : 200) +
             (int)(heading / (live ? 6 : 3)) -
             (int)Ring_Limit(rate / 2000L, -60L, 60L);
    if (!live && now - route.exitLineAt > 120U) {
        uint32_t elapsed = now - route.exitLineAt - 120U;
        int direction = route.exitPosition > 0 ? 1 : route.exitPosition < 0 ? -1 : route.side;
        target = (int)((route.exitLineYaw + direction * Track_SearchYaw(elapsed) - route.yaw) * 2L / 3L) -
                 (int)Ring_Limit(rate / 2000L, -60L, 60L);
    }
    target = (int)Ring_Limit(target, -TRACK_STEER_MAX * 3L / 4L, TRACK_STEER_MAX * 3L / 4L);
    dt = dt > 12U ? 12U : dt;
    route.exitTrim += (int16_t)Ring_Limit(target - route.exitTrim, -(int32_t)dt * 4L, dt * 4L);
    if (single && abs(route.exitPosition) <= 50 && labs(rate) < 90000L && TRACK_BASE_PWM > base)
        base += (TRACK_BASE_PWM - base) * (100 - abs(route.exitPosition)) / 100;
    if (!live) base = base * 4 / 5;
    state->TrackState = TRACK_STATE_CROSSROAD;
    Track_SetPwm(state, (int16_t)(base - route.exitTrim), (int16_t)(base + route.exitTrim));
    return 1;
}

/* Only a yaw-qualified, sensor-confirmed exit may use late rejoin recovery.
   A timed-out active island cannot become an ordinary main-line hypothesis. */
static uint8_t Ring_Timeout(Car_ControlState_t *state, uint8_t bits, uint32_t now, int32_t step)
{
    if (now - route.lastPulse > 700U) return Ring_NoPulse(state);
    if (!bits) return Ring_Fail(state);
    if (route.phase == SELECT_EXIT && ringTurn.active && ringTurn.complete && Ring_SingleStripe(bits)) {
        Ring_StartExitCapture(state, now);
        return Ring_RejoinExit(state, bits, step);
    }
    if (ringTurn.active) return Ring_Fail(state);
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
    Ring_OpenExit(now);
    if (route.phase == SELECT_EXIT && (!ringTurn.active || !ringTurn.complete)) return Ring_Fail(state);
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
    route.lastStep = TrackSensors_Rate36(step, encoderInterval);
    delta = dr - dl + imuYawCorrection;
    if (route.crossing && bits) {
        Track_ClearSteering(state);
        state->TrackState = TRACK_STATE_CROSSROAD;
        Track_SetPwm(state, TRACK_CROSSING_PWM, TRACK_CROSSING_PWM);
        return 1;
    }
    if (route.phase == REJOIN_EXIT) {
        route.travel += step;
        route.yaw += delta;
        if (now - route.started > controlSettings.lostLineMs) return Ring_Fail(state);
        if (now - route.lastPulse > 700U) return Ring_NoPulse(state);
        return Ring_RejoinExit(state, bits, step);
    }
    /* A turn already past 55 degrees is too steep for the 30-degree entry. */
    if (route.phase == SELECT_ENTRY && !route.mapEntry && route.side * (route.yaw + delta) > 480L) {
        route.phase = FIND_ENTRY;
        route.armed = route.centered = 0;
        route.candidate = route.confirmed = route.broadSide = 0;
        route.broadTravel = route.startOffset = 0;
        memset(&ringTurn, 0, sizeof(ringTurn));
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
                    /* Corner counts refine odometry; yaw alone opens the exit search. */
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
        if (isExit && !Ring_CanExit(now)) return 0;
        if (!isExit && (!imuSample.valid || now - imuSample.at > 36U)) return 0;
        if (!isExit) {
            route.side = route.confirmed;
            route.mapEntry = (Track_MapIslandSide() == route.side);
            route.corners = 0;
            route.legAverage = 3240L;  /* midway between the two side lengths */
            Ring_BeginTurn(now);
        }
        if (!route.leftSign || !route.rightSign) return Ring_Fail(state);
        if (isExit) {
            int32_t remainder = ringTurn.milliDegrees % 360000L;
            if (remainder > 180000L) remainder -= 360000L;
            /* Align with the approach heading after a whole revolution.
               The old fixed +30-degree exit is wrong once search opens at 360. */
            route.exitHeadingYaw = -route.side * remainder * 873L / 100000L;
        }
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
    if (route.phase == SELECT_EXIT && route.travel >= 620L && Ring_SingleStripe(bits)) {
        Ring_StartExitCapture(state, now);
        return Ring_RejoinExit(state, bits, step);
    }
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
        if (route.side > 0) Track_SetPwm(state, -RING_REACQUIRE_INNER_PWM, RING_REACQUIRE_OUTER_PWM);
        else Track_SetPwm(state, RING_REACQUIRE_OUTER_PWM, -RING_REACQUIRE_INNER_PWM);
        return 1;
    }
    /* Ramp onto the first 30-degree side at entry. At exit, instead align
       with the original approach heading after the completed revolution. */
    target = (isExit ? route.exitHeadingYaw : route.side * RING_HALF_ANGLE) *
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
    correction = Ring_Limit(correction, -controlSettings.steerLimit * 175L / 235,
                           controlSettings.steerLimit * 175L / 235);
    if (!isExit && route.travel >= (route.mapEntry ? 1130L : RING_CLEAR_SUM) &&
        (narrow || (route.travel >= 1250L && (bits == 7U || bits == 28U))) &&
        route.side * route.yaw >= 166L && route.side * route.yaw <= 365L) {
        if (++route.centered >= 3U) {
            route.phase = ON_HEXAGON;
            route.ringTravel = route.travel;
            route.ringYaw = route.side * route.yaw;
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
    Track_SetPwm(state, (int16_t)(controlSettings.cornerSpeed * 200 / 235 - correction),
                       (int16_t)(controlSettings.cornerSpeed * 200 / 235 + correction));
    return 1;
}


/* Called from the LINE fast sensor poll as well as from the motor tick.
   A hit changes the motor command in the sample that first sees it. */
/* Side probes set direction even while the center still sees the incoming stripe.
   A positive position is to the car's left. */
static int Track_LinePosition(uint8_t bits)
{
    return TrackSensors_Position(bits);
}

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
    int steer = controlSettings.steerLimit;
    int16_t inner, outer;
    /* Ease off as the axle approaches the end of a right angle. */
    if (gap.hint * gap.yaw >= 610L) steer = steer * 3 / 4;
    inner = (int16_t)(controlSettings.cornerSpeed - steer);
    outer = (int16_t)(controlSettings.cornerSpeed + steer);
    if (gap.rectangleCreep) {
        state->TrackState = TRACK_STATE_LOST;
        Track_SetPwm(state, RECTANGLE_CREEP_PWM, RECTANGLE_CREEP_PWM);
        return;
    }
    state->TrackState = gap.hint > 0 ? TRACK_STATE_TURN_LEFT : TRACK_STATE_TURN_RIGHT;
    Track_SetPwm(state, gap.hint > 0 ? inner : outer, gap.hint > 0 ? outer : inner);
}

static void Gap_StartLaunchElbow(Car_ControlState_t *state, uint32_t now)
{
    gap.phase = GAP_SEEK;
    gap.launchTurn = 1;
    gap.hint = 1;
    gap.minTurnYaw = LAUNCH_ELBOW_MIN_YAW;
    gap.started = now;
    gap.yaw = gap.travel = 0;
    gap.firstTick = 1;
    Gap_TurnCorner(state);
}

static int Gap_LinePosition(uint8_t bits)
{
    if (route.phase == FIND_ENTRY || route.phase == ON_OUTER_LINE)
        return Track_LinePosition(bits);
    return Ring_Stripe(bits, Gap_StripeSide());
}

static int Track_SpeedProfileReady(uint32_t now)
{
    return speedProfile.enabled && imuSample.valid && now - imuSample.at <= 36U;
}

static int Track_SpeedProfileCapture(uint32_t now)
{
    return Track_SpeedProfileReady(now) && (gap.launchTurn || gap.rectangleExit || Track_OnAngularSection()) &&
           (route.phase == FIND_ENTRY || route.phase == ON_OUTER_LINE);
}

static int Track_CaptureTrim(uint32_t now, int position)
{
    /* Positive trim turns left. Subtract existing yaw before applying the optical correction. */
    int yawTrim = (int)Ring_Limit(imuSample.yawMilliDegreesPerSec / 1700, -60, 60);
    int limit = TRACK_CORNER_STEER_MAX;
    int target = position ? (int)Ring_Limit(3L * position - yawTrim, -limit, limit) : 0;
    int step;
    if (!speedProfile.capturing) {
        speedProfile.captureTrim = 0;
        speedProfile.captureAt = now - 3U;
        speedProfile.capturing = 1U;
    }
    step = (int)Ring_Limit(now - speedProfile.captureAt, 0, 24) * TRACK_SPEED_TEST_CAPTURE_SLEW;
    speedProfile.captureTrim += (int16_t)Ring_Limit(target - speedProfile.captureTrim, -step, step);
    speedProfile.captureAt = now;
    return speedProfile.captureTrim;
}

static void Gap_FollowHit(Car_ControlState_t *state, uint32_t now, uint8_t bits)
{
    int16_t trim;
    int position = Gap_LinePosition(bits);
    int side = Gap_StripeSide();
    uint8_t outer = side > 0 ? 16U : 1U;
    uint8_t inner = side > 0 ? 8U : 2U;
    int boundedCapture = Track_SpeedProfileCapture(now);
    if (!(bits & 4U) || (side && (bits & outer) && !(bits & inner))) {
        if (gap.phase != GAP_TURN_TO_LINE) {
            if (gap.phase == GAP_CAPTURE) {
                gap.started = now;
                gap.yaw = 0;
            }
            gap.phase = GAP_TURN_TO_LINE;
        }
        if (position) gap.hint = position > 0 ? 1 : -1;
        /* A visible edge contributes to a bounded wheel difference.
           Keep the stored corner command for periods of total loss. */
        trim = boundedCapture ? Track_CaptureTrim(now, position) :
                                (int16_t)Ring_Limit(3L * position, -TRACK_CORNER_STEER_MAX, TRACK_CORNER_STEER_MAX);
        state->TrackState = position > 0 ? TRACK_STATE_TURN_LEFT :
                            position < 0 ? TRACK_STATE_TURN_RIGHT : TRACK_STATE_CENTER;
        Track_SetPwm(state, GAP_CAPTURE_PWM - trim, GAP_CAPTURE_PWM + trim);
        return;
    }
    gap.phase = GAP_CAPTURE;
    gap.started = now;
    gap.travel = 0;
    gap.bearing = position;
    trim = boundedCapture ? Track_CaptureTrim(now, position) :
                            (int16_t)Ring_Limit(3L * position, -TRACK_CORNER_STEER_MAX, TRACK_CORNER_STEER_MAX);
    state->TrackState = TRACK_STATE_CENTER;
    Track_SetPwm(state, GAP_CAPTURE_PWM - trim, GAP_CAPTURE_PWM + trim);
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

/* Blend forward boost out as yaw approaches the turn threshold. */
static int Track_YawBoostPercent(int yaw, int fullYaw, int cutoffYaw)
{
    return (int)Ring_Limit((cutoffYaw - yaw) * 100L / (cutoffYaw - fullYaw), 0L, 100L);
}

static int Track_SpeedTestExtraPwm(int level, int yaw, int confidence,
                                  int angularSection, int nearFeature)
{
    int extra = 0;
    if (level <= 0) return 0;

    if (route.phase == ON_HEXAGON && route.corners <= 4U &&
        route.leg >= (route.corners ? 390L : 1240L) && route.leg <= TRACK_SPEED_TEST_RING_BRAKE) {
        /* Taper across the last 500 wheel counts of the fast part of the side. */
        int ramp = (int)Ring_Limit((TRACK_SPEED_TEST_RING_BRAKE - route.leg) / 5, 0, 100);
        int yawPercent = Track_YawBoostPercent(yaw, 20, 35);
        int maximum = level * 190 / TRACK_SPEED_TEST_EXTRA_RANGE;
        return maximum * ramp * yawPercent * confidence / 1000000;
    }
    if (!Track_Control_OnMainLine() || route.candidate || route.confirmed || nearFeature) return 0;

    if (Track_SpeedTestLongStraight()) {
        extra += 150 * Track_YawBoostPercent(yaw, 22, 35) / 100;
        if (!angularSection)
            extra += 130 * Track_YawBoostPercent(yaw, 15, 27) / 100;
    }
    if (angularSection && confidence == 100)
        extra += 100 * Track_YawBoostPercent(yaw, 14, 26) / 100;
    return extra * level * confidence / (TRACK_SPEED_TEST_EXTRA_RANGE * 100);
}

static int Track_UpdateSpeedBoost(uint32_t now, uint32_t elapsed, uint8_t bits,
                                 int angularSection, int rectangleExit)
{
    int confidence = (bits == 4U) ? 100 : ((bits == 6U || bits == 12U) ? 60 : 0);
    int yaw, requested, nearFeature, speedLimit, excess, maximumBoost, fastStraight = 0;
    if (!speedProfile.maxBoost || !Track_SpeedProfileReady(now) || !confidence || !forwardCounts36) {
        Track_ClearSpeedBoost(now);
        return 0;
    }

    yaw = abs(imuSample.yawMilliDegreesPerSec / 1000);
    nearFeature = rectangleExit || Track_AtMappedGap() || Track_MapIslandSide() ||
                  Track_AtLaunchElbow() || Track_RectangleTurn();
    requested = Track_SpeedTestExtraPwm(speedProfile.maxBoost - TRACK_SPEED_TEST_STRAIGHT_BOOST,
                                       yaw, confidence, angularSection, nearFeature);
    maximumBoost = (int)speedProfile.cruiseCommand - TRACK_BASE_PWM;
    if (maximumBoost < 0) maximumBoost = 0;
    if (bits == 4U && Track_Control_OnMainLine() && !angularSection && !nearFeature &&
        !route.candidate && !route.confirmed && yaw < 35) {
        uint32_t wait = Track_FixedCourseStraight() ? TRACK_SPEED_TEST_CLEAN_MS :
                                                     TRACK_SPEED_TEST_OTHER_STRAIGHT_MS;
        if (now - speedProfile.straightAt >= wait) {
            int limit = speedProfile.maxBoost < TRACK_SPEED_TEST_STRAIGHT_BOOST ?
                        speedProfile.maxBoost : TRACK_SPEED_TEST_STRAIGHT_BOOST;
            requested += limit * confidence * Track_YawBoostPercent(yaw, 18, 35) / 10000;
            if (speedProfile.cruiseCommand > TRACK_BASE_PWM) {
                int straightBoost = ((int)speedProfile.cruiseCommand - TRACK_BASE_PWM) *
                                    Track_YawBoostPercent(yaw, 8, 24) / 100;
                if (straightBoost > requested) requested = straightBoost;
                fastStraight = 1;
            }
        }
    } else {
        speedProfile.straightAt = now;
    }

    /* The selected test setting bounds the sum of all segment boosts. */
    if (requested > maximumBoost) requested = maximumBoost;

    if (requested <= 0) {
        speedProfile.boost = 0;
        speedProfile.boostQualifying = 0U;
        return 0;
    }

    /* Increasing drive requires continuous evidence. When a lower limit
       is measured, honor it immediately, including the mapped braking zone. */
    if (!speedProfile.boostQualifying) {
        speedProfile.boostSince = now;
        speedProfile.boostQualifying = 1U;
    }
    if (now - speedProfile.boostSince < TRACK_SPEED_TEST_BOOST_CONFIRM_MS) return 0;
    /* Match the speed allowance to the forward boost for this segment.
       Counts are the combined wheel travel over 36 ms. */
    speedLimit = fastStraight ? (TRACK_BASE_PWM + requested) * 236 / 1000 + 16 :
                               76 + (int)Ring_Limit(requested, 0, 240) / 6;
    excess = forwardCounts36 - speedLimit;
    if (excess > 0)
        requested = (int)Ring_Limit(requested - 4L * excess, 0, requested);
    speedProfile.boost = (int16_t)Ring_Limit(speedProfile.boost +
                         (int)elapsed * TRACK_SPEED_TEST_BOOST_RISE, 0, requested);
    return speedProfile.boost;
}
/* The bar is ahead of the axle. Remove steering as soon as the bar moves
   back toward center, while the caster and wheels still carry yaw momentum. */
static void Track_FollowLine(Car_ControlState_t *state, uint32_t now, uint8_t bits)
{
    int position, target, base, angularSection, bend, rectangleExit, earlyTurn;
    int mainLine, cornerLimit;
    uint32_t dt;
    if (!bits || gap.phase != GAP_IDLE || Ring_Selecting() ||
        route.phase == JUNCTION_LOST || route.crossing) return;
    position = Track_LinePosition(bits);
    if (!position && !(bits & 4U) && state->Track.LastDirection)
        position = state->Track.LastDirection < 0 ? 100 : -100;
    mainLine = Track_Control_OnMainLine();
    angularSection = mainLine && Track_OnAngularSection();
    rectangleExit = Track_SpeedProfileReady(now) && Track_Control_OnMainLine() &&
                    Track_RectangleExitApproach();
    earlyTurn = rectangleExit && gap.shoulder > 0 &&
                gap.shoulderAt - gap.shoulderFirst >= 9U && (bits == 7U || bits == 15U);
    bend = abs(position) >= (mainLine ? 50 : 75);
    target = -position * (bend ? (int)controlSettings.kp100 * 31 / 23 :
                                (int)controlSettings.kp100) / 100;
    if (bits == 16U || bits == 1U || (bits == 17U && position))
        target = position > 0 ? -TRACK_CORNER_STEER_MAX : TRACK_CORNER_STEER_MAX;
    if (earlyTurn && target < RECTANGLE_EXIT_STEER_PWM) target = RECTANGLE_EXIT_STEER_PWM;
    dt = now - follow.at;
    if (!follow.active) {
        follow.trim = 0;
        dt = 6;
        follow.active = 1;
    }
    follow.at = now;
    if (dt > 24U) {
        Track_ClearSpeedBoost(now);
        dt = 24U;
    }
    /* The inner yaw angle/rate loop supplies damping at the actuator. */
    {
        int limit = bend ? TRACK_CORNER_STEER_MAX : TRACK_STEER_MAX;
        int32_t integral = Ring_Limit(follow.integral - (int32_t)position * (int32_t)dt, -100000L, 100000L);
        int requested = target + (int)(integral * controlSettings.ki100 / 100000L);
        if (!controlSettings.ki100 || (bits & 17U)) {
            follow.integral = 0;
        } else if (!((requested > limit && position < 0) || (requested < -limit && position > 0))) {
            follow.integral = integral;
        }
        target += (int)(follow.integral * controlSettings.ki100 / 100000L);
        target = (int)Ring_Limit(target, -limit, limit);
    }
    if (!(bits & 27U)) {
        follow.integral = 0;
        follow.trim = 0;
    } else {
        if (bits & 17U) follow.trim = (int16_t)target;
        else follow.trim += (int16_t)Ring_Limit(target - follow.trim, -(int32_t)dt * 8L, dt * 8L);
    }
    base = TRACK_BASE_PWM - straightSpeedCut +
           Track_UpdateSpeedBoost(now, dt, bits, angularSection, rectangleExit);
    cornerLimit = (int)controlSettings.cornerSpeed * (mainLine ? 3 : 4) / 4;
    if (bend && base > cornerLimit) base = cornerLimit;
    if (rectangleExit && base > RECTANGLE_EXIT_APPROACH_PWM) base = RECTANGLE_EXIT_APPROACH_PWM;
    if (Track_AtLaunchElbow() && base > LAUNCH_APPROACH_PWM) base = LAUNCH_APPROACH_PWM;
    if (position == 0) {
        state->TrackState = TRACK_STATE_CENTER;
    } else {
        state->Track.LastDirection = position > 0 ? -1 : 1;
        state->TrackState = position > 0 ? TRACK_STATE_TURN_LEFT : TRACK_STATE_TURN_RIGHT;
    }
    Track_SetPwm(state, (int16_t)(base + follow.trim), (int16_t)(base - follow.trim));
    if (mainLine) MotionControl_UseSensorGuidance();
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
    } else if (!bits && gap.trackSide && !route.crossing && now - gap.whiteAt > 72U) {
        /* Follow the last side first, instead of continuing straight forever. */
        trim = Ring_Limit((gap.yaw + gap.trackSide * Track_SearchYaw(now - gap.whiteAt - 72U)) * 2L / 3L,
                          -135L, 135L);
    } else {
        trim = Ring_Limit(gap.yaw, -65L, 65L);
    }
    state->TrackState = bits ? TRACK_STATE_CENTER : TRACK_STATE_LOST;
    Track_SetPwm(state, (int16_t)(GAP_STRAIGHT_PWM + trim), (int16_t)(GAP_STRAIGHT_PWM - trim));
}

static uint8_t Gap_MappedYawExceeded(uint32_t now)
{
    if (labs(gap.yaw) >= GAP_MAP_YAW_LIMIT) return 1;
    return gap.entryHeading.valid && imuSample.valid && now - imuSample.at <= 25U &&
           gap.entryHeading.continuity == imuSample.continuity &&
           labs(imuSample.angleMilliDegrees - gap.entryHeading.angleMilliDegrees) >=
               GAP_MAP_YAW_LIMIT_MDEG;
}

static void Gap_DriveMapped(Car_ControlState_t *state, uint32_t now, uint8_t bits)
{
    int32_t trim = Ring_Limit(gap.yaw, -65L, 65L);
    uint8_t nearExit = gap.travel >= GAP_MAP_REJOIN_SUM;
    uint8_t innerStripe = nearExit && bits && !(bits & 17U) && bits != 10U;
    if (!innerStripe || !gap.centerActive) gap.centerSince = now;
    gap.centerActive = innerStripe;

    /* Keep the entry heading reference through isolated glints. Once on
       the far side, blend tape correction in while both wheels advance. */
    if (nearExit && bits) trim -= 2L * Track_LinePosition(bits);
    trim = Ring_Limit(trim, -105L, 105L);
    state->TrackState = TRACK_STATE_LOST;
    Track_SetPwm(state, (int16_t)(GAP_STRAIGHT_PWM + trim), (int16_t)(GAP_STRAIGHT_PWM - trim));
}

void Track_Control_Observe(Car_ControlState_t *state, uint32_t now, uint8_t bits)
{
    uint32_t interval = now - gap.observed;
    int rectangleTurn, mappedGap;
    if (TrackProfile_Current() == TRACK_PROFILE_STABLE) {
        StableTrack_Observe(state, now, bits);
        return;
    }
    if (!state) return;
    bits = Track_SensorMask(now, bits);
    if (speedProfile.maxBoost && (!bits || (bits & 17U))) Track_ClearSpeedBoost(now);
    rectangleTurn = ringTurn.active ? 0 : Track_RectangleTurn();
    mappedGap = ringTurn.active ? 0 : Track_AtMappedGap();
    if (bits) {
        /* Adjacent inner probes are ordinary steering. A separated pair
           or any outer probe resets the one-second approach history. */
        if (!lineHistory.seen || interval > 40U || (bits & 17U) || bits == 10U ||
            !Track_Control_OnMainLine() || route.crossing) lineHistory.cleanSince = now;
        lineHistory.seen = 1;
    }
    if (route.phase == JUNCTION_LOST) {
        if (spin.stopped) return;
        /* A failed island entry used to park the car for good. If the stripe
           is back under the bar, restart the line follower after a pause. */
        if ((bits & 4U) && CarBoard_Millis() - route.failedAt >= 500U) {
            Track_Control_Reset(state);
        } else return;
    }
    Ring_Observe(now, bits);
    gap.observed = now;
    if (bits) {
        gap.seenLine = 1;
        gap.white = 0;
    } else {
        if (!gap.white) gap.whiteAt = now;
        gap.white = 1;
    }

    if (route.phase == REJOIN_EXIT) {
        Ring_RejoinExit(state, bits, 0);
        return;
    }

    /* Use the first left shoulder while its outgoing leg is still
       under the probes. A full transverse mark still takes priority. */
    if (gap.phase == GAP_IDLE && route.phase == FIND_ENTRY && !route.crossing &&
        route.leftSign && route.rightSign && Track_AtLaunchElbow() &&
        (bits == 16U || bits == 24U) && gap.shoulder == -1 &&
        now - gap.shoulderAt <= 48U && gap.shoulderAt - gap.shoulderFirst >= 9U) {
        Gap_StartLaunchElbow(state, now);
        return;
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

    /* The confirmed straight beyond the island takes priority over an
       unresolved branch when the front bar reaches the mapped blank. */
    if (!ringTurn.active && !bits && gap.phase == GAP_IDLE && mappedGap < 0 && !route.crossing &&
        ((route.phase == SELECT_ENTRY && !route.mapEntry) ||
         route.phase == FIND_EXIT || route.phase == SELECT_EXIT ||
         (route.phase == ON_HEXAGON && route.corners >= 4U))) {
        route.phase = FIND_ENTRY;
        route.armed = route.centered = 0;
        route.candidate = route.confirmed = route.broadSide = 0;
        route.broadTravel = route.startOffset = 0;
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
        int angularSection = mainLine && Track_OnAngularSection();
        int noHeading = !route.leftSign || !route.rightSign;
        int mapped = mainLine && !route.crossing ? mappedGap : 0;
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
            now - gap.sideSince >= (angularSection ? 30U : 42U) &&
            gap.sideTurn >= (angularSection ? 42L : 66L))
            cornerSide = gap.trackSide;
        if (mapped) cornerSide = 0;
        if (!noHeading && elbow) gap.minTurnYaw = 175U; /* about 20 degrees */
        if (mainLine && !noHeading && !mapped && elbow &&
            rectangleTurn == -cornerSide) {
            cornerSide = (int8_t)-rectangleTurn;
            gap.minTurnYaw = 400U; /* ignore the incoming tape for the first 46 degrees */
            gap.rectangleCreep = !elbow;
            gap.rectangleExit = speedProfile.enabled && rectangleTurn < 0 && Track_RectangleExitApproach();
        }
        if (noHeading || (mainLine && !cornerSide)) {
            gap.phase = GAP_CROSS;
            gap.crossStart = gap.started = now;
            gap.travel = gap.yaw = 0;
            gap.centered = 0;
            gap.captureTrim = 0;
            gap.firstTick = 1;
            gap.lastLineTravel = 0;
            gap.mapped = (int8_t)mapped;
            if (mapped) {
                gap.entryHeading = imuSample;
                gap.entryHeading.valid = imuSample.valid && now - imuSample.at <= 25U;
            }
            /* Freeze eligibility at the white edge. Waiting in the blank
               cannot make a corner or a junction qualify for a sweep. */
            gap.scanPending = !mapped && mainLine && !noHeading && !route.crossing && !route.candidate &&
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
    if (gap.phase == GAP_CROSS && gap.mapped) {
        if (Gap_MappedYawExceeded(now)) Track_StopForSpin(state);
        else Gap_DriveMapped(state, now, bits);
        return;
    }
    /* A map or accumulated yaw may qualify a visible corner, but cannot
       start a turn after a plain straight-line dropout. Wait for real tape. */
    if (gap.phase == GAP_CROSS) {
        int centeredStripe = bits == 4U || bits == 6U || bits == 12U || bits == 14U ||
                             bits == 7U || bits == 15U || bits == 28U || bits == 30U ||
                             bits == 2U || bits == 8U;
        /* On this course the real blank is 120 mm. A sustained adjacent
           pair on the same edge within the first 80 mm is a visible leg. */
        int pairSide = bits == 24U ? 1 : (bits == 3U ? -1 : 0);
        if (bits || Track_AtLaunchElbow()) gap.scanPending = 0;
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
    if (gap.phase == GAP_SEEK &&
        ((gap.minTurnYaw && gap.hint * gap.yaw < gap.minTurnYaw) ||
         (gap.launchTurn && (!(bits & 4U) || (bits & 17U))))) {
        Gap_TurnCorner(state);
        return;
    }
    if (!bits) return;
    if (gap.phase == GAP_IDLE) {
        Gap_RecordCorner(now, bits);
        Track_FollowLine(state, now, bits);
    } else if (gap.phase != GAP_CAPTURE || !(bits & 4U)) {
        Gap_FollowHit(state, now, bits);
    }
}

static uint8_t Gap_Rejoin(Car_ControlState_t *state)
{
    if (gap.mapped) Track_MappedGapPassed(gap.mapped);
    memset(&gap, 0, sizeof(gap));
    gap.seenLine = 1U;
    Track_ClearSteering(state);
    return 0; /* Run the live stripe through the normal steering on this tick. */
}

static uint8_t Track_CheckGap(Car_ControlState_t *state, uint32_t now, uint8_t bits)
{
    int32_t dl = route.leftSign * (int32_t)state->Encoder.LeftDelta;
    int32_t dr = route.rightSign * (int32_t)state->Encoder.RightDelta;
    int32_t yawStep = dr - dl + imuYawCorrection, trim;
    if (gap.phase == GAP_IDLE) {
        state->TrackState = TRACK_STATE_LOST;
        Track_Stop(state);
        return 1;
    }
    /* The first encoder sample includes motion from before the white edge. */
    if (gap.firstTick) {
        gap.firstTick = 0;
        dl = dr = yawStep = 0;
    }
    if (gap.rectangleCreep) {
        uint32_t creep = gap.rectangleExit ? RECTANGLE_EXIT_CREEP_MS : RECTANGLE_CREEP_MS;
        if (now - gap.started < creep) {
            Gap_TurnCorner(state);
            return 1;
        }
        gap.rectangleCreep = 0;
        dl = dr = yawStep = 0;
    }
    gap.yaw += yawStep;
    if (Gap_IsScanning() && Gap_UpdateScan(state, now, yawStep)) return 1;
    if (gap.phase == GAP_CROSS) {
        gap.travel += dl + dr;
        if (gap.mapped) {
            if (Gap_MappedYawExceeded(now)) return Track_StopForSpin(state);
            Gap_DriveMapped(state, now, bits);
            if (gap.centerActive && now - gap.centerSince >= GAP_MAP_REJOIN_MS)
                return Gap_Rejoin(state);
            if (gap.travel >= GAP_MAX_SUM || now - gap.started >= GAP_CROSS_TIMEOUT_MS)
                return Ring_Fail(state);
            return 1;
        }
        if (gap.scanPending && !bits && now - gap.whiteAt >= GAP_WHITE_MS) {
            gap.phase = GAP_SCAN_LEFT;
            gap.started = now;
            gap.scanPending = gap.hitActive = gap.aligned = 0;
            Gap_Pivot(state, GAP_SCAN_PWM);
            return 1;
        }
        if (bits && !(bits & 17U) && bits != 10U && ++gap.centered >= 2U &&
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
            gap.bearing = Gap_LinePosition(bits);
            if (!(bits & 17U) && bits != 10U && gap.travel > 200L) return Gap_Rejoin(state);
            gap.travel += dl + dr;
        } else if (now - gap.whiteAt >= GAP_WHITE_MS) {
            /* The next elbow can arrive while the previous stripe is
               still being captured. Treat it as a new approach. */
            int rectangleTurn = ringTurn.active ? 0 : Track_RectangleTurn();
            if (rectangleTurn && gap.shoulder == -rectangleTurn &&
                now - gap.shoulderAt <= 48U && gap.shoulderAt - gap.shoulderFirst >= 18U) {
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
            int base = GAP_CAPTURE_PWM;
            int useImu = Track_SpeedProfileCapture(now);
            /* Add forward drive once the outgoing stripe is under the inner probes
               and yaw has slowed. Keep the existing steering difference. */
            if (useImu && (bits == 4U || bits == 6U || bits == 12U) &&
                gap.travel >= SPEED_TEST_EXIT_MIN_SUM &&
                labs(imuSample.yawMilliDegreesPerSec) < SPEED_TEST_EXIT_YAW_MDPS)
                base += SPEED_TEST_EXIT_EXTRA_PWM;
            trim = useImu ?
                   Track_CaptureTrim(now, Track_LinePosition(bits)) :
                   Ring_Limit(3 * gap.bearing, -TRACK_CORNER_STEER_MAX, TRACK_CORNER_STEER_MAX);
            state->TrackState = TRACK_STATE_CENTER;
            Track_SetPwm(state, (int16_t)(base - trim), (int16_t)(base + trim));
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


void Track_Control_RunMask(Car_ControlState_t *state, uint32_t now, uint8_t bits)
{
    if (TrackProfile_Current() == TRACK_PROFILE_STABLE) {
        StableTrack_RunMask(state, now, bits);
        return;
    }
    if (!state) return;

    Track_Control_Observe(state, now, bits);
    bits = Track_SensorMask(now, bits);
    Track_SampleEncoder(state, now, bits);
    if (route.phase == JUNCTION_LOST) { Ring_Fail(state); return; }
    if (state->Encoder.LeftDelta || state->Encoder.RightDelta) route.lastPulse = now;
    if (Track_SpinLimit(state, bits)) return;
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
            int32_t yaw = dr - dl + imuYawCorrection;
            /* Update the ring odometry while a corner is being reacquired. */
            if (route.phase == ON_HEXAGON || route.phase == FIND_EXIT) {
                route.leg += dl + dr;
                route.ringTravel += dl + dr;
                route.legYaw += route.side * yaw;
                route.ringYaw += route.side * yaw;
            } else if (route.phase == SELECT_ENTRY || route.phase == SELECT_EXIT) {
                route.travel += dl + dr;
                route.yaw += yaw;
            }
            return;
        }
    }
    if (Track_RunJunction(state, now, bits)) return;

    Track_FollowLine(state, now, bits);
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
