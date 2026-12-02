#include "LapTrack.h"
#include "Track_Control.h"
#include "Motor.h"
#include <math.h>
#include <stdlib.h>
#include <string.h>

#define MM_PER_TICK (150.796f / 520.0f)  /* 48 mm 轮，每转 520 个计数 */
#define WHEEL_SPACING_MM 145.0f
#define LINE_MARK_CONFIRM_MS  6U
#define LINE_BLACK_HOLD_MS    240U
#define LINE_SAMPLE_GAP_MS    12U
#define PI_F 3.14159265f

static struct {
    LapStatus status;
    TrackMotion motion;
    uint8_t mainCourse;
    uint8_t target, laps, onStartBar, armed, marks;
    uint8_t blackActive;
    uint32_t blackSince, blackLast;
    uint32_t firstMark;
    uint32_t start, elapsed, lastPulse;
    float distance, lapStart, x, y, heading;
} run;

/* Local distances between transverse marks are independent of accumulated yaw. */
static struct {
    uint8_t active, seenBits, fourBlack, fromCenter, sawCenter, qualified;
    uint8_t haveMark, crossFirst, consumed;
    uint8_t exits, onExit, shortReturn, pending;
    float firstExit, lastExit, remaining, scale;
    float turnDiff, turnWindow, lastTurn, pendingDistance, pendingHeading;
    uint32_t pendingAt;
    uint32_t first, last, centerAt;
    float previousMark, expectedFinish, tolerance;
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
    /* 两端均黑，中间三个至少两个黑。 */
    unsigned inner = (bits >> 1) & 7U;
    return (bits & 17U) == 17U && (inner & (inner - 1U)) != 0;
}

void Track_BeginRun(uint32_t now, uint8_t bits, uint8_t target, uint8_t mainCourse)
{
    Track_Ready();
    run.status = LAP_RUNNING;
    run.start = run.lastPulse = now;
    run.target = target;
    run.mainCourse = mainCourse;
    run.onStartBar = wideBar(bits) || (mainCourse && (bits == 15U || bits == 30U));
}

void Track_Halt(uint32_t now)
{
    if (run.status == LAP_RUNNING) stop(LAP_STOP, now);
    else Motor_Stop();
}

/* 以发车点为原点，用两轮里程估计位置，区分沿途十字和起终点横线。 */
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
    else run.x = run.y = run.heading = 0; /* 以确认的横线校正下一圈的起点。 */
}

/* The dimensioned course crosses the same junction twice around each
   rectangular loop. The 225 x 280 loop measures 1010 mm, the 400 x 380
   loop 1560 mm. The remaining main line from the last such pair is about
   5990 mm in one direction, or 190 mm in the reverse direction. */
static void lineProgress(Track_RouteStatus_t route, int left, int right)
{
    float distance = run.distance - run.lapStart;
    float step = (left + right) * (MM_PER_TICK * 0.5f);
    /* Keep a local heading-change observation across about 45 mm. Unlike
       the absolute pose, it does not accumulate error around the islands. */
    bar.turnWindow += fabsf(step);
    bar.turnDiff += (right - left) * MM_PER_TICK;
    if (fabsf(bar.turnDiff) >= 65.0f) {
        bar.lastTurn = distance;
        bar.turnWindow = bar.turnDiff = 0;
    } else if (bar.turnWindow >= 45.0f) {
        bar.turnWindow = bar.turnDiff = 0;
    }
    if (route == TRACK_ROUTE_EXITED && !bar.onExit) {
        if (!bar.exits) {
            bar.firstExit = distance;
            bar.exits = 1;
        } else if (bar.exits == 1 && distance - bar.firstExit > 4100.0f) {
            /* From the course drawing, the first exit is around 7.5 m or
               11.9 m from launch. The latter direction ends near the cross. */
            bar.shortReturn = !bar.crossFirst && bar.firstExit > 9300.0f;
            bar.scale = (distance - bar.firstExit) / (bar.shortReturn ? 6150.0f : 6510.0f);
            if (bar.scale < 0.80f) bar.scale = 0.80f;
            if (bar.scale > 1.20f) bar.scale = 1.20f;
            bar.remaining = bar.scale * (bar.shortReturn ? 4550.0f : 8620.0f);
            bar.lastExit = distance;
            bar.exits = 2;
        }
    }
    bar.onExit = route == TRACK_ROUTE_EXITED;
}

static int inReturnSection(float distance)
{
    if (bar.exits != 2) return 0;
    return fabsf(distance - bar.lastExit - bar.remaining) <=
           (bar.shortReturn ? 650.0f : 1100.0f) * bar.scale;
}

static int nearLaunch(void)
{
    return run.x * run.x + run.y * run.y <= 150.0f * 150.0f &&
           fabsf(run.heading) <= 0.85f;
}

static int finishAfterIslands(float distance, float interval)
{
    float sinceTurn;
    if (!inReturnSection(distance)) return 0;
    if (!bar.shortReturn) return 1;
    /* In this direction the last ordinary cross is 190 mm before the bar.
       If it was missed, the finish is 570 mm beyond the last right angle,
       while that cross is only 380 mm beyond it. */
    sinceTurn = (distance - bar.lastTurn) / bar.scale;
    return (bar.haveMark && interval >= 115.0f * bar.scale && interval <= 265.0f * bar.scale) ||
           (sinceTurn >= 475.0f && sinceTurn <= 730.0f);
}

static void lineCrossing(uint32_t now)
{
    float distance = run.distance - run.lapStart;
    float interval = distance - bar.previousMark;
    int nearHome, expected, penultimate = 0;
    if (!run.onStartBar) {
        if (distance < 450.0f && bar.seenBits == 31U && Track_Control_OnMainLine()) {
            run.onStartBar = 1;
            run.x = run.y = run.heading = 0;
            run.lapStart = run.distance;
            return;
        }
        /* Launch can straddle a narrow part of the start mark. Only a
           verified return after both islands may use this alternate origin. */
        if (!inReturnSection(distance)) return;
        run.onStartBar = 1;
    }
    if (distance < 65.0f || (bar.haveMark && interval < 65.0f)) return;
    if (distance >= 100.0f && distance <= 280.0f) bar.crossFirst = 1;
    nearHome = nearLaunch();
    expected = bar.expectedFinish > 0 &&
               fabsf(distance - bar.expectedFinish) <= bar.tolerance;
    if (!expected && bar.haveMark) {
        if (distance > 9500.0f && interval >= 845.0f && interval <= 1175.0f) {
            bar.expectedFinish = distance + interval * (5990.0f / 1010.0f);
            bar.tolerance = 800.0f;
            penultimate = 1;
        } else if (distance > 14200.0f && !bar.crossFirst &&
                   interval >= 1300.0f && interval <= 1820.0f) {
            bar.expectedFinish = distance + interval * (190.0f / 1560.0f);
            bar.tolerance = 65.0f;
            penultimate = 1;
        }
    }
    if (bar.exits == 2) {
        nearHome = 0;
        if (finishAfterIslands(distance, interval)) {
            expected = 1;
            penultimate = 0;
        } else if (!inReturnSection(distance)) expected = 0;
    }
    bar.haveMark = 1;
    bar.previousMark = distance;
    if (!run.armed || distance < 600.0f || penultimate || !(expected || nearHome)) return;
    if (++run.laps >= run.target) {
        stop(LAP_DONE, now);
    } else {
        run.lapStart = run.distance;
        run.x = run.y = run.heading = 0;
        run.armed = 0;
        memset(&bar, 0, sizeof(bar));
    }
}

static void checkMainCourseMark(uint32_t now, uint8_t bits)
{
    int full = bits == 31U;
    int four = wideBar(bits) || bits == 15U || bits == 30U;
    float distance = run.distance - run.lapStart;
    int returning = inReturnSection(distance);
    int near = run.armed && distance >= 600.0f && nearLaunch();
    Track_RouteStatus_t route = Track_Control_RouteStatus();
    int shoulder = four || bits == 28U || bits == 7U ||
                   (returning && (bits == 24U || bits == 3U));
    int narrow = (bits & 4U) && !(bits & 17U);
    if (run.status != LAP_RUNNING) return;
    if (!full || !run.blackActive || now - run.blackLast > LINE_SAMPLE_GAP_MS)
        run.blackSince = now;
    run.blackLast = now;
    run.blackActive = full;

    if (bar.pending) {
        float yaw = fabsf(run.heading - bar.pendingHeading);
        if (yaw > PI_F) yaw = 2 * PI_F - yaw;
        if (yaw > 0.12f || now - bar.pendingAt > 500U) bar.pending = 0;
        else if (narrow && distance - bar.pendingDistance >= 15.0f) {
            bar.pending = 0;
            lineCrossing(now);
            if (run.status != LAP_RUNNING) return;
        }
    }
    if (narrow) {
        bar.sawCenter = 1;
        bar.centerAt = now;
        if (run.distance - run.lapStart > 350.0f) run.armed = 1;
    }
    if (bar.active && now - bar.last > (returning ? 45U : 24U)) bar.active = 0;
    if (shoulder) {
        int strongReturn;
        if (!bar.active) {
            bar.active = 1;
            bar.consumed = bar.qualified = bar.fourBlack = bar.seenBits = 0;
            bar.first = now;
            bar.fromCenter = bar.sawCenter && now - bar.centerAt <= 72U;
        }
        bar.last = now;
        bar.seenBits |= bits;
        if (four) bar.fourBlack = 1;
        int atStart = near && (route == TRACK_ROUTE_FOLLOW ||
                      (bar.exits == 1 && run.x * run.x + run.y * run.y < 50.0f * 50.0f));
        strongReturn = (returning || atStart) &&
                       (bar.seenBits & 17U) == 17U;
        if (!bar.qualified &&
            (bar.fourBlack || ((bar.seenBits & 17U) == 17U && now - bar.first <= 90U)) &&
            (strongReturn || now - bar.first >= LINE_MARK_CONFIRM_MS) &&
            (strongReturn || returning || bar.fromCenter || (run.distance < 65.0f && Track_Control_OnMainLine())) &&
            (strongReturn || (route != TRACK_ROUTE_JUNCTION &&
                              route != TRACK_ROUTE_EXITED))) {
            bar.qualified = 1;
        }
    }
    if (bar.active && bar.qualified && !bar.consumed &&
        (narrow || (returning && bar.fourBlack) || (full && ((near || returning) ||
          now - run.blackSince >= LINE_MARK_CONFIRM_MS)))) {
        /* Partial marks need the normal stripe to reappear on the far side. */
        bar.consumed = 1;
        if (returning && (bar.seenBits & 17U) != 17U) {
            /* A wide one-sided elbow turns here. A chipped transverse bar
               leaves the vehicle rolling straight on the centered stripe. */
            bar.pending = 1;
            bar.pendingDistance = distance;
            bar.pendingHeading = run.heading;
            bar.pendingAt = now;
        } else lineCrossing(now);
    }
    if (run.status == LAP_RUNNING && full && now - run.blackSince >= LINE_BLACK_HOLD_MS)
        stop(LAP_BLACK, now);
}

void Track_LineMark(uint32_t now, uint8_t bits)
{
    if (run.status != LAP_RUNNING) return;
    if (run.mainCourse) checkMainCourseMark(now, bits);
    else checkLap(now, wideBar(bits));
}

void Track_ObserveLine(uint32_t now, Track_State_t state, const Encoder_Sample_t *enc)
{
    Track_RouteStatus_t route = Track_Control_RouteStatus();
    int left, right;
    if (run.status != LAP_RUNNING) return;
    Track_Control_ForwardDeltas(enc, &left, &right);
    if (!run.mainCourse) {
        if (enc->LeftDelta || enc->RightDelta) run.lastPulse = now;
        else if (now - run.lastPulse > 1200U) {
            stop(LAP_ENCODER, now);
            return;
        }
        /* Before the shared controller learns encoder polarity at launch,
           the lap odometer can still count forward travel as before. */
        if (!left && !right) {
            left = abs(enc->LeftDelta);
            right = abs(enc->RightDelta);
        }
    }
    updatePosition(left, right);
    if (run.mainCourse) lineProgress(route, left, right);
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
