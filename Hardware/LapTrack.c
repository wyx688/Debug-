#include "LapTrack.h"
#include "Track_Control.h"
#include "Motor.h"
#include <math.h>
#include <stdlib.h>
#include <string.h>

#define MM_PER_TICK (150.796f / 520.0f)  /* 48 mm �֣�ÿת 520 ������ */
#define WHEEL_SPACING_MM 145.0f
#define LINE_BLACK_HOLD_MS    240U
#define LINE_SAMPLE_GAP_MS    12U
#define PI_F 3.14159265f

/* Wheel travel difference of 30 mm is about 12 degrees with this axle. */
#define CORNER_MIN_DIFFERENCE_MM 30.0f
#define CORNER_MEMORY_MS 100U
#define CORNER_CENTER_SAMPLES 2U

/* PD input is the mean sensor position in sensor spacings; time is in ms. */
#define FOLLOW_KP 0.85f
#define FOLLOW_KD_MS 3.0f
#define FOLLOW_D_FILTER_MS 12.0f

static struct {
    LapStatus status;
    TrackMotion motion;
    uint16_t speed;
    uint8_t target, laps, onStartBar, armed, marks;
    uint8_t blackActive;
    uint32_t blackSince, blackLast;
    int8_t forkSide;
    uint32_t firstFork, firstMark;
    int side, lastEdgeSide;
    uint32_t lastEdgeTime;
    float cornerDifference;
    uint8_t centered, singleCenter;
    uint8_t haveFollowSample, followBits;
    uint32_t followTime;
    float followError, followRate;
    uint32_t start, elapsed, lastPulse, maneuverTime;
    float distance, lapStart, maneuverStart, nextFork, x, y, heading;
} run;

/* The LINE course returns to the launch bar after the second island.
   Keep the two rectangular crossing passes distinct by wheel travel. */
static struct {
    unsigned exits;
    int atExit, shortReturn;
    float firstExit, lastExit, lastBar, scale;
} bar;

void Track_Ready(void)
{
    memset(&run, 0, sizeof(run));
    memset(&bar, 0, sizeof(bar));
    Motor_Stop();
}
LapStatus Track_Status(void) { return run.status; }
TrackMotion Track_Motion(void) { return run.motion; }
uint8_t Track_Laps(void) { return run.laps; }
uint32_t Track_Time(uint32_t now) { return run.status == LAP_RUNNING ? now - run.start : run.elapsed; }

static void stop(LapStatus reason, uint32_t now)
{
    run.elapsed = now - run.start;
    run.status = reason;
    Motor_Stop();
}

static int wideBar(uint8_t bits)
{
    /* ���˾��ڣ��м��������������ڡ� */
    unsigned inner = (bits >> 1) & 7U;
    return (bits & 17U) == 17U && (inner & (inner - 1U)) != 0;
}

void Track_BeginRun(uint32_t now, uint8_t bits, uint8_t target)
{
    Track_Ready();
    run.status = LAP_RUNNING;
    run.start = run.lastPulse = now;
    run.target = target;
    run.onStartBar = wideBar(bits) || bits == 15U || bits == 30U;
}

void Track_Start(uint32_t now, uint8_t bits, uint8_t target, uint16_t speed)
{
    Track_BeginRun(now, bits, target);
    run.onStartBar = wideBar(bits);
    run.speed = speed;
    Motor_SetSpeed(speed, speed);
}

void Track_Halt(uint32_t now)
{
    if (run.status == LAP_RUNNING) stop(LAP_STOP, now);
    else Motor_Stop();
}

/* �Է�����Ϊԭ�㣬��������̹���λ�ã�������;ʮ�ֺ����յ���ߡ� */
static void updatePosition(int left, int right)
{
    float dl = left * MM_PER_TICK, dr = right * MM_PER_TICK;
    float step = (dr + dl) * 0.5f, turn = (dr - dl) / WHEEL_SPACING_MM;
    float middleHeading = run.heading + turn * 0.5f;
    run.x += step * cosf(middleHeading);
    run.y += step * sinf(middleHeading);
    run.distance += step;
    run.heading += turn;
    if (run.heading > PI_F) run.heading -= 2 * PI_F;
    if (run.heading < -PI_F) run.heading += 2 * PI_F;
}

static void checkLap(uint32_t now, int wide)
{
    float radius2 = run.x * run.x + run.y * run.y;
    if (!run.onStartBar || run.laps >= run.target) return;
    if (!wide && radius2 > 180.0f * 180.0f) run.armed = 1;
    if (!run.armed || !wide || run.distance - run.lapStart < 600.0f ||
        radius2 > 150.0f * 150.0f || fabsf(run.heading) > 0.85f) {
        run.marks = 0;
        return;
    }
    if (!run.marks) { run.marks = 1; run.firstMark = now; return; }
    if (now - run.firstMark < 10U) return;
    run.armed = run.marks = 0;
    run.lapStart = run.distance;
    if (++run.laps >= run.target) {
        stop(LAP_DONE, now);
    }
    else run.x = run.y = run.heading = 0; /* ��ȷ�ϵĺ���У����һȦ����㡣 */
}

static void lineProgress(Track_RouteStatus_t route)
{
    float d = run.distance;
    if (route == TRACK_ROUTE_EXITED && !bar.atExit && bar.exits < 2U) {
        if (!bar.exits) bar.firstExit = d;
        else {
            float between = d - bar.firstExit;
            bar.shortReturn = bar.firstExit > 1.50f * between;
            bar.scale = between / (bar.shortReturn ? 6150.0f : 6510.0f);
            if (bar.scale < 0.80f) bar.scale = 0.80f;
            if (bar.scale > 1.20f) bar.scale = 1.20f;
            bar.lastExit = d;
        }
        ++bar.exits;
    }
    bar.atExit = route == TRACK_ROUTE_EXITED;
}

void Track_LineMark(uint32_t now, uint8_t bits)
{
    float remaining, interval;
    int expected;
    if (run.status != LAP_RUNNING) return;
    if (bits != 31U || !run.blackActive || now - run.blackLast > LINE_SAMPLE_GAP_MS)
        run.blackSince = now;
    run.blackLast = now;
    run.blackActive = bits == 31U;
    if (run.blackActive && now - run.blackSince >= LINE_BLACK_HOLD_MS) {
        stop(LAP_BLACK, now);
        return;
    }
    if (bar.exits != 2U) return;
    if (!wideBar(bits)) return;
    interval = run.distance - bar.lastBar;
    if (interval < 90.0f) return;
    bar.lastBar = run.distance;
    remaining = (run.distance - bar.lastExit) / bar.scale;
    /* On the short return a transverse intersection precedes the start
       bar by 190 mm. The long return approaches it from the Omega bend. */
    expected = bar.shortReturn ?
        (remaining > 3850.0f && remaining < 5200.0f &&
         interval > 125.0f * bar.scale && interval < 255.0f * bar.scale) :
        (remaining > 7600.0f && remaining < 9650.0f);
    if (expected && ++run.laps >= run.target) stop(LAP_DONE, now);
}

void Track_ObserveLine(uint32_t now, Track_State_t state, const Encoder_Sample_t *enc)
{
    Track_RouteStatus_t route = Track_Control_RouteStatus();
    int left, right;
    if (run.status != LAP_RUNNING) return;
    Track_Control_ForwardDeltas(enc, &left, &right);
    updatePosition(left, right);
    lineProgress(route);
    if (route == TRACK_ROUTE_NO_PULSE) {
        stop(LAP_ENCODER, now);
        return;
    }
    if (route == TRACK_ROUTE_FAILED) {
        stop(LAP_LOST, now);
        return;
    }
    if (route == TRACK_ROUTE_JUNCTION) run.motion = FORK;
    else if (state == TRACK_STATE_LOST) run.motion = GAP;
    else if (state == TRACK_STATE_TURN_LEFT || state == TRACK_STATE_TURN_RIGHT) run.motion = CORNER;
    else run.motion = FOLLOW;
}

static void maneuver(TrackMotion motion, int side, uint32_t now)
{
    run.motion = motion;
    run.side = side;
    run.haveFollowSample = 0;
    run.maneuverStart = run.distance;
    run.maneuverTime = now;
    run.centered = run.singleCenter = 0;
    run.cornerDifference = 0.0f;
    run.lastEdgeSide = 0;
}

static void turn(int side)
{
    int inner = run.motion == FORK ? run.speed / 3 : 0;
    int outer = run.motion == FORK ? run.speed * 3 / 2 : run.speed * 7 / 4;
    if (side < 0) Motor_SetSpeed(inner, outer);
    else Motor_SetSpeed(outer, inner);
}

static int followCorrection(uint32_t now, float error, int base)
{
    int correction;
    int limit = base * 9 / 10;
    if (run.haveFollowSample) {
        uint32_t elapsed = now - run.followTime;
        /* Low-pass the derivative of the discrete five-sensor position. */
        run.followRate = (FOLLOW_D_FILTER_MS * run.followRate + (error - run.followError)) /
                         (FOLLOW_D_FILTER_MS + elapsed);
    } else {
        run.followRate = 0.0f;
    }
    run.haveFollowSample = 1;
    run.followTime = now;
    run.followError = error;
    correction = (int)(run.speed * (FOLLOW_KP * error + FOLLOW_KD_MS * run.followRate));
    if (correction > limit) return limit;
    if (correction < -limit) return -limit;
    return correction;
}

void Track_Step(uint32_t now, uint8_t bits, int16_t left, int16_t right)
{
    int fl = (bits >> 4) & 1, nl = (bits >> 3) & 1, center = (bits >> 2) & 1;
    int nr = (bits >> 1) & 1, fr = bits & 1;
    int count = fl + nl + center + nr + fr, offset = 2 * (fr - fl) + nr - nl;
    int wide = wideBar(bits), correction, base;
    float travel;
    if (run.status != LAP_RUNNING) return;
    if (left || right) { run.lastPulse = now; updatePosition(abs(left), abs(right)); }
    if (now - run.lastPulse > 1200U) { stop(LAP_ENCODER, now); return; }
    checkLap(now, wide);
    if (run.status != LAP_RUNNING) return;

    travel = run.distance - run.maneuverStart;
    if (run.motion == GAP) {
        if (travel > 180.0f || now - run.maneuverTime > 2200U) { stop(LAP_LOST, now); return; }
        if (!bits) { Motor_SetSpeed(run.speed, run.speed); return; }
        run.motion = FOLLOW;
    }
    if (run.motion == CORNER) {
        /* Both wheels are commanded forward or stopped, so magnitudes
           also work with mirrored encoder wiring. Only count the intended turn. */
        run.cornerDifference += -run.side * (abs(right) - abs(left)) * MM_PER_TICK;
        if (travel > 240.0f || now - run.maneuverTime > 1500U) {
            stop(LAP_LOST, now);
            return;
        }
        if (run.cornerDifference >= CORNER_MIN_DIFFERENCE_MM && center && !fl && !fr)
            ++run.centered;
        else
            run.centered = 0;
        if (run.centered < CORNER_CENTER_SAMPLES) { turn(run.side); return; }
        run.motion = FOLLOW;
        run.nextFork = run.distance + 110.0f;
    }
    if (run.motion == FORK) {
        if (travel > 240.0f || now - run.maneuverTime > 1500U) { stop(LAP_LOST, now); return; }
        if (!center || wide || travel < 65.0f) { turn(run.side); return; }
        run.motion = FOLLOW;
        run.nextFork = run.distance + 110.0f;
    }
    /* A separated strip on the same side must persist for 20 ms. */
    if ((bits == 20U || bits == 5U) && run.distance >= run.nextFork) {
        int side = fl ? -1 : 1;
        if (run.forkSide != side) { run.forkSide = side; run.firstFork = now; }
        if (now - run.firstFork >= 20U) {
            run.forkSide = 0;
            maneuver(FORK, fl ? -1 : 1, now);
            turn(run.side);
            return;
        }
    } else run.forkSide = 0;
    if (!count) {
        if (run.lastEdgeSide && now - run.lastEdgeTime <= CORNER_MEMORY_MS) {
            maneuver(CORNER, run.lastEdgeSide, now);
            turn(run.side);
        } else {
            maneuver(GAP, 0, now);
            Motor_SetSpeed(run.speed, run.speed);
        }
        return;
    }
    /* One centered sample can be the tip of the incoming stripe. Continue
       the indicated turn for that sample; a second centered sample clears it. */
    if (bits == 4U && run.lastEdgeSide && !run.singleCenter &&
        now - run.lastEdgeTime <= CORNER_MEMORY_MS) {
        run.singleCenter = 1;
        run.haveFollowSample = 0;
        turn(run.lastEdgeSide);
        return;
    }
    run.singleCenter = 0;
    /* A contiguous black strip from middle to one edge is a possible elbow.
       Slow while the middle still sees the incoming line. A cross stays straight. */
    if (center && fl != fr && ((fl && nl) || (fr && nr))) {
        run.lastEdgeSide = fl ? -1 : 1;
        run.lastEdgeTime = now;
        run.haveFollowSample = 0;
        /* Apply the turn immediately while the centre still sees the
           incoming line. A following cross can cancel it at the next sample. */
        turn(run.lastEdgeSide);
        return;
    }
    /* Keep a recent edge through same-side inner readings. A narrow stripe
       can also move from center+inner to inner alone before disappearing. */
    if (!fl && !fr && nl != nr) {
        int side = nl ? -1 : 1;
        if (side != run.lastEdgeSide) run.lastEdgeSide = 0;
        if (!center && run.haveFollowSample && now - run.followTime <= CORNER_MEMORY_MS &&
            run.followBits == (bits | 4U)) {
            run.lastEdgeSide = side;
            run.lastEdgeTime = now;
        }
    } else {
        run.lastEdgeSide = 0;
    }
    if (!center && abs(offset) >= 2) { maneuver(CORNER, offset < 0 ? -1 : 1, now); turn(run.side); return; }
    /* Graduated steering for shallow bends. At a 120/135 degree vertex
       a narrow stripe can move to an inner sensor well before an outside
       sensor sees it. Keep both wheels rolling while that stripe is visible. */
    base = run.speed;
    if (!center && abs(offset) == 1) base = base * 7 / 8;
    if (count >= 4 || bits == 20U || bits == 5U) {
        /* Crossings and split strips do not give a single line position. */
        run.haveFollowSample = 0;
        correction = count >= 4 ? 0 : (int)run.speed * 70 * offset / (100 * count);
    } else {
        run.followBits = bits;
        correction = followCorrection(now, (float)offset / count, base);
    }
    Motor_SetSpeed(base + correction, base - correction);
}
