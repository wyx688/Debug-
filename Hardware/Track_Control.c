#include "Track_Control.h"
#include "Motor.h"
#include "CourseMap.h"
#include <math.h>
#include <stdlib.h>
#include <string.h>

#include "Settings.h"
#define MM_PER_TICK (PI_F * WHEEL_DIAMETER_MM / COUNTS_PER_TURN)
#define PI_F 3.14159265f

/* Wheel travel difference of 30 mm is about 12 degrees with this axle. */
#define CORNER_MIN_DIFFERENCE_MM 30.0f
#define CORNER_MEMORY_MS 100U
#define CORNER_CENTER_SAMPLES 2U

static struct {
    LapStatus status;
    TrackMotion motion;
    uint16_t speed;
    uint8_t target, laps, onStartBar, armed, marks, forks;
    int side, lastEdgeSide;
    uint32_t lastEdgeTime;
    float cornerDifference;
    uint8_t centered, fixedMap, approachingStart;
    uint32_t start, elapsed, lastPulse, maneuverTime;
    float distance, lapStart, maneuverStart, nextFork, x, y, heading;
} run;

void Track_Ready(void) { memset(&run, 0, sizeof(run)); Motor_Stop(); }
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

void Track_Start(uint32_t now, uint8_t bits, uint8_t target, uint16_t speed)
{
    Track_Ready();
    run.status = LAP_RUNNING;
    run.start = run.lastPulse = now;
    run.target = target;
    run.speed = speed;
    run.onStartBar = wideBar(bits);
    Motor_SetSpeed(speed, speed);
}

int Track_StartMap(uint32_t now, uint8_t bits, uint16_t speed, int arcTest)
{
    if (!wideBar(bits)) { Track_Ready(); return 0; }
    CourseMap_Reset(now, arcTest);
    Track_Start(now, bits, 1, speed);
    run.fixedMap = 1;
    return 1;
}

void Track_Halt(uint32_t now)
{
    if (run.status == LAP_RUNNING) stop(LAP_STOP, now);
    else Motor_Stop();
}

/* 以发车点为原点，用两轮里程估计位置，区分沿途十字和起终点横线。 */
static void updatePosition(int left, int right)
{
    float dl = abs(left) * MM_PER_TICK, dr = abs(right) * MM_PER_TICK;
    float step = (dr + dl) * 0.5f, turn = (dr - dl) / WHEEL_SPACING_MM;
    float middleHeading = run.heading + turn * 0.5f;
    run.x += step * cosf(middleHeading);
    run.y += step * sinf(middleHeading);
    run.distance += step;
    run.heading += turn;
    if (run.heading > PI_F) run.heading -= 2 * PI_F;
    if (run.heading < -PI_F) run.heading += 2 * PI_F;
}

static void checkLap(uint32_t now, int wide, int center)
{
    float radius2 = run.x * run.x + run.y * run.y;
    int atFinish;
    if (!wide && radius2 > 180.0f * 180.0f) run.armed = 1;
    if (!run.armed || run.distance - run.lapStart < 600.0f ||
        radius2 > 150.0f * 150.0f || fabsf(run.heading) > 0.85f) {
        run.marks = run.approachingStart = 0;
        return;
    }
    /* 有横线时用探头确认。没有横线时，需以发车方向从后方穿过起点截面。 */
    if (run.x < -12.0f && fabsf(run.y) < 65.0f) run.approachingStart = 1;
    atFinish = run.onStartBar ? wide :
        (run.approachingStart && run.x >= 0 && fabsf(run.y) < 65.0f && center);
    if (!atFinish) {
        run.marks = 0;
        return;
    }
    if (++run.marks < 2U) return;
    run.armed = run.marks = run.approachingStart = 0;
    run.lapStart = run.distance;
    if (++run.laps >= run.target) stop(LAP_DONE, now);
    else run.x = run.y = run.heading = 0; /* 以确认的横线校正下一圈的起点。 */
}

static void maneuver(TrackMotion motion, int side, uint32_t now)
{
    run.motion = motion;
    run.side = side;
    run.maneuverStart = run.distance;
    run.maneuverTime = now;
    run.centered = 0;
    run.cornerDifference = 0.0f;
    run.lastEdgeSide = 0;
}

static void turn(void)
{
    int inner = run.motion == FORK ? run.speed / 3 : 0;
    int outer = run.speed + run.speed / 2;
    if (run.side < 0) Motor_SetSpeed(inner, outer);
    else Motor_SetSpeed(outer, inner);
}

void Track_Step(uint32_t now, uint8_t bits, int16_t left, int16_t right)
{
    int fl = (bits >> 4) & 1, nl = (bits >> 3) & 1, center = (bits >> 2) & 1;
    int nr = (bits >> 1) & 1, fr = bits & 1;
    int count = fl + nl + center + nr + fr, offset = 2 * (fr - fl) + nr - nl;
    int wide = wideBar(bits), correction;
    float travel;
    if (run.status != LAP_RUNNING) return;
    if (left || right) {
        run.lastPulse = now;
        if (run.fixedMap) run.distance += (abs(left) + abs(right)) * (MM_PER_TICK * 0.5f);
        else updatePosition(left, right);
    }
    if (now - run.lastPulse > 1200U) { stop(LAP_ENCODER, now); return; }
    if (run.fixedMap) {
        float difference = (abs(right) - abs(left)) * MM_PER_TICK;
        LapStatus result = CourseMap_Step(now, bits, run.speed, run.distance, difference, &run.motion);
        if (result == LAP_DONE) run.laps = 1;
        if (result != LAP_RUNNING) stop(result, now);
        return;
    }
    checkLap(now, wide, center);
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
        if (run.centered < CORNER_CENTER_SAMPLES) { turn(); return; }
        run.motion = FOLLOW;
        run.nextFork = run.distance + 110.0f;
    }
    if (run.motion == FORK) {
        if (travel > 240.0f || now - run.maneuverTime > 1500U) { stop(LAP_LOST, now); return; }
        if (!center || wide || travel < 65.0f) { turn(); return; }
        run.motion = FOLLOW;
        run.nextFork = run.distance + 110.0f;
    }
    /* 中心和单侧外探头见黑，中间隔白，连续三次才按分岔处理。 */
    if ((bits == 20U || bits == 5U) && run.distance >= run.nextFork) {
        if (++run.forks >= 3U) {
            run.forks = 0;
            maneuver(FORK, fl ? -1 : 1, now);
            turn();
            return;
        }
    } else run.forks = 0;
    if (!count) {
        if (run.lastEdgeSide && now - run.lastEdgeTime <= CORNER_MEMORY_MS) {
            maneuver(CORNER, run.lastEdgeSide, now);
            turn();
        } else {
            maneuver(GAP, 0, now);
            Motor_SetSpeed(run.speed, run.speed);
        }
        return;
    }
    /* A contiguous black strip from middle to one edge is a possible elbow.
       Slow while the middle still sees the incoming line. A cross stays straight. */
    if (center && fl != fr && ((fl && nl) || (fr && nr))) {
        run.lastEdgeSide = fl ? -1 : 1;
        run.lastEdgeTime = now;
        if (fl) Motor_SetSpeed(run.speed / 3, run.speed);
        else Motor_SetSpeed(run.speed, run.speed / 3);
        return;
    }
    /* Carry the hint through a brief same-side inner reading, without
       treating an ordinary small steering correction as an elbow. */
    if (center || !offset || (offset < 0 ? -1 : 1) != run.lastEdgeSide) {
        run.lastEdgeSide = 0;
    }
    if (!center && abs(offset) >= 2) { maneuver(CORNER, offset < 0 ? -1 : 1, now); turn(); return; }
    correction = count >= 4 ? 0 : (int)run.speed * 46 * offset / (100 * count);
    Motor_SetSpeed(run.speed + correction, run.speed - correction);
}
