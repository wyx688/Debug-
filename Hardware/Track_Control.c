#include "Track_Control.h"
#include "Encoder.h"
#include "Motor.h"
#include "Track.h"
#include "App_Config.h"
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

/* 上一拍实际发出的 PWM（断路时保持这个差速直行）。 */
static int16_t g_TrackLastLeft = 0;
static int16_t g_TrackLastRight = 0;
static uint8_t g_TrackGapCycles = 0U;
static uint8_t g_TrackCenteredCycles = 0U;

/* 48 mm wheels, 520 counts/revolution, 145 mm track width (LapTrack.c).
   Right minus left wheel travel is positive for a left turn. */
#define ROUTE_LEFT_30_DEG          262L
#define ROUTE_RETURN_ARM           2260L   /* about 259 degrees around the hexagon */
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
    g_TrackLastLeft = leftPwm;
    g_TrackLastRight = rightPwm;

    Motor_SetSpeed(leftPwm, rightPwm);
}

static void Track_Stop(Car_ControlState_t *state)
{
    state->SpeedLoop.LeftTarget = 0;
    state->SpeedLoop.RightTarget = 0;
    state->SpeedLoop.BalanceCorrection = 0;
    g_TrackLastLeft = 0;
    g_TrackLastRight = 0;
    Motor_Stop();
}

/* =====================================================================
 * 六边形环岛（顶点事件引擎）与断路（跨缺口直行）
 *
 * 现场依据（赛道尺寸图 / 元素解析，线宽 18 mm）：
 *   六边形环岛边长 440 mm（另一处 500 mm），内角 120°，顶点贴在主线上，
 *   两条引线各与主线成 30°；官方说明为顺时针绕行，因此环岛始终在车的右侧。
 *   断路元素是直线上 120 mm 的缺口。
 *
 * 入口特征：主线中心一直黑，右侧 R1/R2 扫过两条 30° 引线时出现约 110 mm
 *   的黑窗，而左侧 L1/L2 始终白。普通右弯也会出现右侧黑窗，但那时 PID 已经
 *   打满 500/-200 在急转，两轮指令差远大于直行——用这一点区分。
 * 入口动作：右转 35°（>30°，黑窗早收晚收都能碰到引线，多转的部分由跟随纠回）。
 * 顶点动作：五路全黑 -> 右转 60°，两轮差动闭环（8.73 计数/度），中线回来即收手。
 * 出环动作：走满 5 个顶点后，在入口顶点右转 30° 驶回主线。
 * 任何一步边长/角度不对就退回通用 PID，绝不停车。
 * ===================================================================== */
#define RING_ENABLE               1     /* 0 = 关闭本模块，回到原始逻辑 */
#define RING_ON_RIGHT             1     /* 1 = 顺时针(环岛在右侧)  0 = 镜像 */

#define RING_CRUISE_PWM           200
#define RING_TURN_IN              200   /* 右转：左轮快 */
#define RING_TURN_OUT             -45   /*       右轮慢（可回退） */
#define RING_VERTEX_IN            300
#define RING_VERTEX_OUT           -60
#define RING_DIFF_PER_DEG         873L  /* 每 1° 的两轮差动计数 */
#define RING_ENTRY_DEG_CNT        301L  /* 35° 入环（>30°，多转的部分由跟随纠回） */
#define RING_EXIT_DEG_CNT         262L  /* 30° 出环 */
#define RING_VERTEX_TARGET_CNT    524L  /* 60° */
#define RING_VERTEX_MIN_CNT       454L  /* 52°：到这里才认"中线回来了" */
#define RING_VERTEX_MAX_CNT       742L  /* 85°：兜底，不再等线 */
#define RING_SIDE_MIN_CNT         1138L /* 330 mm：顶点不可能来得更早 */
#define RING_SIDE_MAX_CNT         2100L /* 609 mm：再远就不是六边形了 */
#define RING_EXIT_BACKSTOP_CNT    1950L /* 566 mm：等不到宽黑也得出环 */
#define RING_VERTEX_TOTAL         5U    /* 第一条边之外还要过 5 个顶点 */
#define RING_TURN_MAX_SAMPLES     45U
#define RING_TOTAL_MAX_SAMPLES    900U
#define RING_WIDE_MIN             4U    /* 四路以上黑 = 顶点/交叉 */
#define RING_BURST_MIN            2U    /* 右侧黑窗至少 2 拍 */
#define RING_CORNER_DIFF          380   /* 黑窗期间两轮指令差超过它 = 右弯不是环岛 */
#define RING_COOLDOWN_SAMPLES     45U
#define RING_STEER_GAIN           60L
#define RING_STEER_LIMIT          140L
#define RING_LOST_PWM             170

/* 断路：直线上 120 mm 缺口，按上一拍差速直行跨过去。
   只有"丢线前连续 5 拍都在正常压中线"才认，避免把普通瞬间丢线变成盲走。 */
#define GAP_ENABLE                1
#define TRACK_GAP_MAX_CYCLES      25U
#define TRACK_GAP_MIN_CENTERED    5U

typedef enum {
    RING_IDLE = 0,
    RING_ENTRY,
    RING_FOLLOW,
    RING_VERTEX,
    RING_LEAVE,
    RING_EXIT
} RingPhase;

static struct {
    RingPhase phase;
    uint8_t burst;
    uint8_t wide;
    uint8_t vertices;
    uint8_t samples;
    uint8_t cooldown;
    uint16_t total;
    int16_t peakDiff;
    int32_t dist;
    int32_t turn;
} ring;

static int32_t Ring_Abs(int32_t v)
{
    return (v < 0) ? -v : v;
}

/* 右转为正的两轮差动。右轮按上一拍指令方向取符号，与编码器接线极性无关。 */
static int32_t Ring_Diff(int32_t dl, int32_t dr)
{
    int32_t l = Ring_Abs(dl);
    int32_t r = Ring_Abs(dr);
    if (g_TrackLastLeft < 0) l = -l;
    if (g_TrackLastRight < 0) r = -r;
    return l - r;
}

static int16_t Ring_Position(uint8_t bits)
{
    int16_t l2 = (int16_t)((bits >> 4) & 1U);
    int16_t l1 = (int16_t)((bits >> 3) & 1U);
    int16_t c  = (int16_t)((bits >> 2) & 1U);
    int16_t r1 = (int16_t)((bits >> 1) & 1U);
    int16_t r2 = (int16_t)(bits & 1U);
    int16_t n = (int16_t)(l2 + l1 + c + r1 + r2);
    int16_t w;
    if (n == 0) return 0;
    w = (int16_t)(-2 * l2 - l1 + r1 + 2 * r2);
    return (int16_t)((w * 100) / n);
}

static void Ring_Reset(void)
{
    memset(&ring, 0, sizeof(ring));
    g_TrackGapCycles = 0U;
}

static void Ring_Begin(RingPhase phase)
{
    ring.phase = phase;
    ring.samples = 0U;
    ring.dist = 0;
    ring.turn = 0;
    ring.wide = 0U;
    ring.burst = 0U;
    ring.peakDiff = 0;
}

static void Ring_Abort(void)
{
    ring.phase = RING_IDLE;
    ring.cooldown = RING_COOLDOWN_SAMPLES;
    ring.burst = 0U;
    ring.wide = 0U;
    ring.vertices = 0U;
    ring.total = 0U;
}

/* 沿边跟线：比例跟随，不积分、不反向。 */
static void Ring_Follow(Car_ControlState_t *state, uint8_t bits, uint8_t cnt)
{
    int16_t position = Ring_Position(bits);
    int16_t correction = (int16_t)(((int32_t)position * RING_STEER_GAIN) / 100);

    if (correction > RING_STEER_LIMIT) correction = RING_STEER_LIMIT;
    if (correction < -RING_STEER_LIMIT) correction = -RING_STEER_LIMIT;

    if (cnt == 0U)
    {
        /* 整个探头都没压到线：环岛在右侧，线一定在车的左边，向左找。 */
        state->TrackState = TRACK_STATE_LOST;
        Track_SetPwm(state, (int16_t)(RING_LOST_PWM - 60), (int16_t)(RING_LOST_PWM + 60));
        return;
    }
    if (position < -70)
    {
        state->TrackState = TRACK_STATE_TURN_LEFT;
    }
    else if (position > 70)
    {
        state->TrackState = TRACK_STATE_TURN_RIGHT;
    }
    else
    {
        state->TrackState = TRACK_STATE_CENTER;
    }
    Track_SetPwm(state, (int16_t)(RING_CRUISE_PWM + correction),
                      (int16_t)(RING_CRUISE_PWM - correction));
}

/* 返回 1 表示本拍由环岛模块接管，返回 0 交回通用 PID。 */
static uint8_t Track_RunRing(Car_ControlState_t *state, uint8_t bits)
{
    int32_t dist;
    int32_t diff;
    int16_t cmdDiff;
    uint8_t c, r1, r2, l1, l2, cnt, narrow, side;

    dist = (Ring_Abs(state->Encoder.LeftDelta) + Ring_Abs(state->Encoder.RightDelta)) / 2;
    diff = Ring_Diff(state->Encoder.LeftDelta, state->Encoder.RightDelta);
    cmdDiff = (int16_t)(g_TrackLastLeft - g_TrackLastRight);
    if (cmdDiff < 0) cmdDiff = (int16_t)(-cmdDiff);

    c  = (uint8_t)((bits >> 2) & 1U);
    r1 = (uint8_t)((bits >> 1) & 1U);
    r2 = (uint8_t)(bits & 1U);
    l1 = (uint8_t)((bits >> 3) & 1U);
    l2 = (uint8_t)((bits >> 4) & 1U);
    cnt = (uint8_t)(c + r1 + r2 + l1 + l2);
    narrow = (uint8_t)((c != 0U) && (cnt <= 2U));

#if (RING_ON_RIGHT != 0)
    side = (uint8_t)((c != 0U) && ((r1 != 0U) || (r2 != 0U)) &&
                     (l1 == 0U) && (l2 == 0U));
#else
    side = (uint8_t)((c != 0U) && ((l1 != 0U) || (l2 != 0U)) &&
                     (r1 == 0U) && (r2 == 0U));
#endif

    if (ring.cooldown > 0U)
    {
        ring.cooldown--;
    }
    if (ring.phase != RING_IDLE)
    {
        if (ring.total < 65000U) ring.total++;
        if (ring.total > RING_TOTAL_MAX_SAMPLES)
        {
            Ring_Abort();
            return 0U;
        }
    }

    switch (ring.phase)
    {
    case RING_IDLE:
        /* 黑窗结束且整段都在直行 => 这就是贴在主线上的环岛入口。 */
        if (ring.cooldown > 0U)
        {
            ring.burst = 0U;
            ring.peakDiff = 0;
            return 0U;
        }
        if (side != 0U)
        {
            if (ring.burst < 255U) ring.burst++;
            if (cmdDiff > ring.peakDiff) ring.peakDiff = cmdDiff;
            return 0U;
        }
        /* 关键：黑窗必须"干净地收回中线"才算入口。
           普通右弯的黑窗是被整排全黑打断的（cnt>=4），环岛入口的黑窗是
           右侧引线扫完、中心那条主线还在（cnt<=2），两者不会混淆。 */
        if ((ring.burst >= RING_BURST_MIN) && (cnt <= 2U) && (c != 0U) &&
            (ring.peakDiff < RING_CORNER_DIFF))
        {
            ring.vertices = 0U;
            ring.total = 0U;
            Ring_Begin(RING_ENTRY);
            return 0U;
        }
        ring.burst = 0U;
        ring.peakDiff = 0;
        return 0U;

    case RING_ENTRY:
        ring.samples++;
        ring.turn += diff;
        /* 刚转两拍就撞上整排全黑：这是右弯的拐点，不是环岛入口，立刻退回 PID。 */
        if ((ring.samples <= 2U) && (cnt >= RING_WIDE_MIN))
        {
            Ring_Abort();
            return 0U;
        }
        if ((ring.turn >= RING_ENTRY_DEG_CNT) || (ring.samples >= RING_TURN_MAX_SAMPLES))
        {
            Ring_Begin(RING_FOLLOW);
            return 0U;
        }
        state->TrackState = TRACK_STATE_TURN_RIGHT;
        Track_SetPwm(state, RING_TURN_IN, RING_TURN_OUT);
        return 1U;

    case RING_FOLLOW:
        ring.samples++;
        ring.dist += dist;
        if (cnt >= RING_WIDE_MIN)
        {
            if (ring.wide < 255U) ring.wide++;
        }
        else if (ring.wide > 0U)
        {
            ring.wide--;
        }
        if ((ring.wide >= 2U) && (ring.dist >= RING_SIDE_MIN_CNT))
        {
            ring.vertices++;
            if (ring.vertices >= RING_VERTEX_TOTAL)
            {
                Ring_Begin(RING_LEAVE);
            }
            else
            {
                Ring_Begin(RING_VERTEX);
            }
            return 0U;
        }
        if (ring.dist > RING_SIDE_MAX_CNT)
        {
            Ring_Abort();                 /* 边长不对，说明判错了，交回 PID */
            return 0U;
        }
        Ring_Follow(state, bits, cnt);
        return 1U;

    case RING_VERTEX:
        ring.samples++;
        ring.turn += diff;
        if ((ring.turn >= RING_VERTEX_MAX_CNT) ||
            (ring.samples >= RING_TURN_MAX_SAMPLES) ||
            ((ring.turn >= RING_VERTEX_MIN_CNT) && (narrow != 0U)))
        {
            Ring_Begin(RING_FOLLOW);
            return 0U;
        }
        state->TrackState = TRACK_STATE_TURN_RIGHT;
        Track_SetPwm(state, RING_VERTEX_IN, RING_VERTEX_OUT);
        return 1U;

    case RING_LEAVE:
        /* 第六条边：走回入口顶点。等宽黑，等不到就按里程硬出。 */
        ring.samples++;
        ring.dist += dist;
        if (cnt >= RING_WIDE_MIN)
        {
            if (ring.wide < 255U) ring.wide++;
        }
        else if (ring.wide > 0U)
        {
            ring.wide--;
        }
        if (((ring.wide >= 2U) && (ring.dist >= RING_SIDE_MIN_CNT)) ||
            (ring.dist >= RING_EXIT_BACKSTOP_CNT))
        {
            Ring_Begin(RING_EXIT);
            return 0U;
        }
        Ring_Follow(state, bits, cnt);
        return 1U;

    case RING_EXIT:
        ring.samples++;
        ring.turn += diff;
        if ((ring.turn >= RING_EXIT_DEG_CNT) || (ring.samples >= RING_TURN_MAX_SAMPLES))
        {
            Ring_Abort();
            return 0U;
        }
        state->TrackState = TRACK_STATE_TURN_RIGHT;
        Track_SetPwm(state, RING_TURN_IN, RING_TURN_OUT);
        return 1U;

    default:
        Ring_Abort();
        return 0U;
    }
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
    Ring_Reset();
    Encoder_Clear();
}

Track_RouteStatus_t Track_Control_RouteStatus(void)
{
    if (ring.phase != RING_IDLE)
    {
        return TRACK_ROUTE_JUNCTION;   /* 环岛期间页面显示 FORK */
    }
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

static uint8_t Track_RunJunction(Car_ControlState_t *state, uint8_t bits)
{
    int32_t dl, dr, correction;
    uint8_t narrow = (bits & 4U) && !(bits & 17U);
    uint8_t split;
    if (route.phase == ON_OUTER_LINE) return 0;
    if (route.phase == FIND_ENTRY && narrow &&
        state->SpeedLoop.LeftTarget > 0 && state->SpeedLoop.RightTarget > 0) {
        if (!route.leftSign)
            route.leftSign = Track_EncoderSign(&route.leftCalibration, state->Encoder.LeftDelta);
        if (!route.rightSign)
            route.rightSign = Track_EncoderSign(&route.rightCalibration, state->Encoder.RightDelta);
    }
    dl = route.leftSign * (int32_t)state->Encoder.LeftDelta;
    dr = route.rightSign * (int32_t)state->Encoder.RightDelta;
    if (route.phase == ON_HEXAGON) {
        route.turn += dr - dl;
        /* The five ordinary corners are left turns of about 60 degrees each. */
        if (route.turn < ROUTE_RETURN_ARM || !narrow) return 0;
        route.phase = FIND_EXIT;
        route.returning = 1;
        route.armed = route.centered = route.candidates = 0;
    }
    if (route.phase == FIND_ENTRY || route.phase == FIND_EXIT) {
        if (!route.armed) {
            route.centered = narrow ? route.centered + 1U : 0U;
            if (route.centered >= 3U) route.armed = 1;
            return 0;
        }
        /* The extra stripe approaches from the left on entry, right on return. */
        split = route.returning ? ((bits & 1U) && (bits & 12U))
                                : ((bits & 16U) && (bits & 6U));
        if ((bits & 17U) == 17U) split = 0;  /* full-width start/finish mark */
        if (!split) { route.candidates = 0; return 0; }
        if (++route.candidates < 2U) {
            state->TrackState = TRACK_STATE_CROSSROAD;
            Track_SetPwm(state, 195, 195);
            return 1;
        }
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
    route.centered = (route.travelSum >= ROUTE_CLEAR_SUM && narrow) ? route.centered + 1U : 0U;
    if (route.centered >= 2U) {
        route.phase = route.returning ? ON_OUTER_LINE : ON_HEXAGON;
        route.turn = 0;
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

void Track_Control_Run(Car_ControlState_t *state)
{
    Track_SensorFrame_t frame;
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

    frame = Track_ReadSensors();
    left = Track_IsBlack(frame.Left);
    midLeft = Track_IsBlack(frame.MidLeft);
    center = Track_IsBlack(frame.Center);
    midRight = Track_IsBlack(frame.MidRight);
    right = Track_IsBlack(frame.Right);
    Track_SampleEncoder(state);
    {
        uint8_t bits = (uint8_t)((left << 4) | (midLeft << 3) | (center << 2) |
                                 (midRight << 1) | right);
#if (RING_ENABLE != 0)
        if (Track_RunRing(state, bits)) return;
#else
        if (Track_RunJunction(state, bits)) return;
#endif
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
        /* 断路：缺口 120 mm，先按上一拍差速直行跨过去，跨不过再搜索。
           必须"丢线前一直在正常压中线"才这么做，否则瞬间丢线会被拖成盲走。 */
        if ((GAP_ENABLE != 0) && (g_TrackCenteredCycles >= TRACK_GAP_MIN_CENTERED) &&
            (g_TrackGapCycles < TRACK_GAP_MAX_CYCLES))
        {
            g_TrackGapCycles++;
            state->TrackState = TRACK_STATE_LOST;
            state->Track.ErrorLast = 0;
            state->Track.ErrorIntegral = 0;
            Track_SetPwm(state, g_TrackLastLeft, g_TrackLastRight);
            return;
        }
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
    g_TrackGapCycles = 0U;
    if ((center != 0U) && (blackCount <= 2))
    {
        if (g_TrackCenteredCycles < 250U) g_TrackCenteredCycles++;
    }
    else
    {
        g_TrackCenteredCycles = 0U;
    }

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
