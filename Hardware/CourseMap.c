#include "CourseMap.h"
#include "Motor.h"
#include "Settings.h"
#include <stdlib.h>
#include <string.h>

/* Sensor bar on the start stripe, pointing toward the crossing 190 mm away.
   Each distance window starts at the previous observed feature. */
enum Feature { UPPER_CROSS, UPPER_RETURN, ROAD_BREAK, TOP_ENTRY, TOP_EXIT,
               BOTTOM_ENTRY, BOTTOM_EXIT, LOWER_CROSS, LOWER_RETURN, FINISH };
static const struct { unsigned min, max; } windows[] = {
    {90,310}, {1100,1980}, {1750,2680}, {380,820}, {2220,3050},
    {2840,4150}, {2500,3500}, {1330,2140}, {690,1300}, {4600,7350}
};
enum Action { TRACK_LINE, CROSSING, BRIDGE, SEEK_CORNER, TAKE_BRANCH };
static struct {
    enum Feature next;
    enum Action action;
    float anchor, start, turnMm, lastSight, lastSideAt, leftMark, rightMark;
    uint32_t since;
    int previousError, lastSide, confirmations, arcTest;
} map;

void CourseMap_Reset(uint32_t now, int arcTest)
{
    memset(&map, 0, sizeof map);
    if (arcTest) {
        map.next = ROAD_BREAK;
        map.arcTest = 1;
        map.action = CROSSING;
        map.since = now;
    }
}

static int bound(int n, int low, int high)
{
    return n < low ? low : (n > high ? high : n);
}

static void wheels(int base, int correction)
{
    Motor_SetSpeed(bound(base + correction, 0, 950), bound(base - correction, 0, 950));
}

static void begin(enum Action action, float distance, uint32_t now)
{
    map.action = action;
    map.start = distance;
    map.turnMm = 0;
    map.since = now;
    map.confirmations = 0;
}

static void nextFeature(float distance)
{
    map.next = (enum Feature)(map.next + 1);
    map.anchor = distance;
    map.confirmations = 0;
}

/* Negative error puts the line on the left. Units are 1/100 sensor pitch. */
static int lineError(uint8_t bits)
{
    int total = 0, count = 0, i;
    for (i = 0; i < 5; ++i) {
        if (bits & (16U >> i)) { total += (i - 2) * 100; ++count; }
    }
    return count ? total / count : 0;
}

static void follow(int speed, int error, int arc)
{
    int base = speed * (100 - abs(error) / 9) / 100;
    int change = bound(error - map.previousError, -100, 100);
    int correction = base * (error * 4 + change) / 800;
    /* R300 left turn: v_left/right = v * (1 -/+ 145/(2*300)).
       Keep optical feedback active across both tangent transitions. */
    if (arc) correction -= (int)(base * WHEEL_SPACING_MM / 600.0f);
    map.previousError = error;
    wheels(base, correction);
}

static int crossing(uint8_t bits)
{
    unsigned middle = (bits >> 1) & 7U;
    return (bits & 17U) == 17U && (middle & (middle - 1U));
}

LapStatus CourseMap_Step(uint32_t now, uint8_t bits, unsigned setting,
                        float distance, float wheelDifference, TrackMotion *motion)
{
    float segment = distance - map.anchor, travel = distance - map.start;
    int speed = (int)setting;
    int error = lineError(bits);
    int inWindow = segment >= windows[map.next].min && segment <= windows[map.next].max;
    int arc = map.next == ROAD_BREAK && segment >= 470 && segment <= 1412;
    int ring = map.next >= TOP_ENTRY && map.next <= BOTTOM_EXIT;
    int entry = map.next == TOP_ENTRY || map.next == BOTTOM_ENTRY;
    int wide = crossing(bits);
    *motion = arc ? ARC : FOLLOW;
    if (bits) map.lastSight = distance;
    map.turnMm += wheelDifference; /* right travel minus left, mm */
    if (bits & 16U) map.leftMark = distance;
    if (bits & 1U) map.rightMark = distance;
    if (map.arcTest && map.next == TOP_ENTRY && segment >= 80 && (bits & 14U)) return LAP_DONE;
    if (segment > windows[map.next].max) return LAP_LOST;

    if (map.action == CROSSING || map.action == BRIDGE) {
        int bridge = map.action == BRIDGE;
        int base = bridge ? speed * 4/5 : speed;
        int found = bridge ? bits != 0 : (bits && !wide && travel > 28);
        *motion = bridge ? GAP : FOLLOW;
        if (travel > (bridge ? 185 : 95) || now - map.since > 2200U) return LAP_LOST;
        map.confirmations = found ? map.confirmations + 1 : 0;
        if (map.confirmations < 2) {
            wheels(base, bound((int)(3.0f * map.turnMm), -base/3, base/3));
            return LAP_RUNNING;
        }
        if (bridge && travel >= 65) nextFeature(distance);
        begin(TRACK_LINE, distance, now);
        map.lastSide = 0;
    }
    if (map.action == TAKE_BRANCH) {
        /* Both rings touch the main line at one vertex. For this start
           direction the selected outgoing tangent is 30 degrees to the left
           of the incoming heading, on entry and on exit. */
        int target = (int)(WHEEL_SPACING_MM * 0.523599f + 0.5f); /* 145 mm axle x pi/6 */
        int base = speed * 3/4;
        *motion = FORK;
        if (travel > 240 || now - map.since > 2400U) return LAP_LOST;
        /* The outside sensor sees the incoming diagonal before the vertex.
           Clear this first arm before turning onto the outgoing one. */
        if (travel < 82) {
            wheels(base, bound((int)(map.turnMm * 3), -base/3, base/3));
            return LAP_RUNNING;
        }
        /* On the outgoing side the loop is left of the through line.
           At a split use only the cluster for the chosen road. */
        if (bits) {
            uint8_t cluster = 0;
            int entering = map.next == TOP_EXIT || map.next == BOTTOM_EXIT;
            int i;
            for (i = 0; i < 5; ++i) {
                uint8_t channel = entering ? (16U >> i) : (1U << i);
                if (bits & channel) cluster |= channel;
                else if (cluster) break;
            }
            error = lineError(cluster);
            if (travel > 145 && cluster == bits && abs(error) <= 100 && !wide) {
                begin(TRACK_LINE, distance, now);
            }
        }
        if (map.action == TRACK_LINE) {
            map.previousError = error;
        } else {
            int correction = bound((int)((map.turnMm-target)*3), -base, base/2);
            if (travel > 125 && bits && !wide) correction = error * base / 190;
            wheels(base, correction);
            return LAP_RUNNING;
        }
    }
    if (map.action == SEEK_CORNER) {
        *motion = CORNER;
        if (travel > 175 || now - map.since > 1500U) return LAP_LOST;
        if (bits && (bits & 14U) && !wide) {
            begin(TRACK_LINE, distance, now);
        } else {
            wheels(speed * 2/3, map.lastSide * (speed * 2/3));
            return LAP_RUNNING;
        }
    }
    if (map.action == TRACK_LINE && inWindow && map.next != ROAD_BREAK) {
        int splitLeft = (bits & 28U) == 20U;
        int splitRight = (bits & 7U) == 5U;
        /* An angled stripe can reach its two outside sensors on different
           samples. Require a central sighting and both edges within 16 mm. */
        int stripe = wide || ((bits & 4U) && distance - map.leftMark <= 16 &&
                              distance - map.rightMark <= 16);
        int seen = ring ? (splitLeft || (!entry && splitRight)) : stripe;
        map.confirmations = seen ? map.confirmations + 1 : 0;
        if (map.confirmations >= 2) {
            if (map.next == FINISH) return LAP_DONE;
            nextFeature(distance);
            begin(ring ? TAKE_BRANCH : CROSSING, distance, now);
            *motion = ring ? FORK : FOLLOW;
            wheels(speed * 3/4, 0);
            return LAP_RUNNING;
        }
    }
    if (!bits) {
        if (map.next == ROAD_BREAK && inWindow) {
            begin(BRIDGE, distance, now);
            *motion = GAP;
            wheels(speed * 4/5, 0);
        } else if (arc && distance - map.lastSight < 35) {
            follow(speed * 3/4, map.previousError, 1);
        } else if (map.lastSide && distance - map.lastSideAt < 65) {
            begin(SEEK_CORNER, distance, now);
            *motion = CORNER;
            wheels(speed * 2/3, map.lastSide * (speed * 2/3));
        } else if (distance - map.lastSight < 24) {
            wheels(speed * 3/4, 0);
        } else return LAP_LOST;
        return LAP_RUNNING;
    }
    if (abs(error) >= 50 && !wide) {
        map.lastSide = error < 0 ? -1 : 1;
        map.lastSideAt = distance;
    }
    follow(arc ? speed * 4/5 : speed, wide ? 0 : error, arc);
    return LAP_RUNNING;
}
