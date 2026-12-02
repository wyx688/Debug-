#include "LapTrack.h"
#include "Track_Control.h"
#include "Motor.h"
#include <math.h>
#include <stdlib.h>
#include <string.h>

#define MM_PER_TICK (150.796f / 520.0f)  /* 48 mm �֣�ÿת 520 ������ */
#define WHEEL_SPACING_MM 145.0f
#define LINE_MARK_CONFIRM_MS  6U
#define LINE_BLACK_HOLD_MS    240U
/* A whole-black bar is also produced by a junction vertex and by a wide
   transverse mark. Giving up needs the black to stay for far longer. */
#define LINE_BLACK_STOP_MS    2600U
#define LINE_SAMPLE_GAP_MS    12U

/* A completed lap is recognised by a verified transverse mark that is
   either near the launch point (loose radius: the dead-reckoned position
   drifts) or simply far enough away that one lap must be over. */
/* Distance based finish.  The geometric mark detection needs the bar to
   recognise the start stripe and the home area, and on a wobbling car that
   is exactly what fails: the car then runs on past the line.  The wheels
   already know how long the lap is, so that is the primary criterion now.
   0 = only the original mark logic, 1 = distance only,
   2 = distance and one more stripe crossing under the bar. */
#ifndef LAP_STOP_MODE
#define LAP_STOP_MODE        2U
#endif
#ifndef LAP_LENGTH_MM
#define LAP_LENGTH_MM        14000.0f
#endif
#ifndef LAP_LENGTH_TOL
#define LAP_LENGTH_TOL       0.05f
#endif

#ifndef LAP_HOME_RADIUS_MM
#define LAP_HOME_RADIUS_MM    600.0f
#endif
#ifndef LAP_HOME_HEADING_RAD
#define LAP_HOME_HEADING_RAD  1.2f
#endif
#ifndef LAP_FALLBACK_MM
#define LAP_FALLBACK_MM       16000.0f
#endif
/* Hard safety stop so a lost car cannot drive the field forever. */
#ifndef LAP_ABORT_MM
#define LAP_ABORT_MM          40000.0f
#endif
/* The search needs the run to come back as soon as the stripe is found. */
#ifndef LAP_RESUME_MS
#define LAP_RESUME_MS         180U
#endif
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
    uint32_t blackSince, blackLast, resumeSince;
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
/* Live odometer, in millimetres, since the run started. */
float Track_Distance(void)
{
    return run.distance;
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
        radius2 > LAP_HOME_RADIUS_MM * LAP_HOME_RADIUS_MM ||
        fabsf(run.heading) > LAP_HOME_HEADING_RAD) {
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
               11.9 m from launch; scale against the measured inter-island distance. */
            bar.shortReturn = bar.firstExit > 1.50f * (distance - bar.firstExit);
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
    return run.x * run.x + run.y * run.y <= LAP_HOME_RADIUS_MM * LAP_HOME_RADIUS_MM &&
           fabsf(run.heading) <= LAP_HOME_HEADING_RAD;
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
    if (!run.armed || distance < 600.0f || penultimate) return;
    if (!(expected || nearHome || distance >= LAP_FALLBACK_MM)) return;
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
#if LAP_STOP_MODE
    {
        float target = LAP_LENGTH_MM;
        float tol = target * LAP_LENGTH_TOL;
        if (distance >= target - tol) {
            int stripe = (LAP_STOP_MODE == 1U) || full || four || narrow;
            if (stripe) {
                if (++run.laps >= run.target) {
                    stop(LAP_DONE, now);
                } else {
                    run.lapStart = run.distance;
                    run.x = run.y = run.heading = 0;
                    run.armed = 0;
                    memset(&bar, 0, sizeof(bar));
                }
                return;
            }
        }
    }
#endif
    if (!full || !run.blackActive || now - run.blackLast > LINE_SAMPLE_GAP_MS)
        run.blackSince = now;
    run.blackLast = now;
    run.blackActive = full;

    if (bar.pending) {
        float yaw = fabsf(run.heading - bar.pendingHeading);
        if (yaw > PI_F) yaw = 2 * PI_F - yaw;
        if (yaw > 0.12f || !bits || now - bar.pendingAt > 500U) bar.pending = 0;
        else if (wideBar(bits)) {
            bar.pending = 0;
            lineCrossing(now);
            if (run.status != LAP_RUNNING) return;
        } else if (!narrow || bar.pending == 1U) {
            bar.pendingDistance = distance;
            bar.pending = narrow ? 2U : 1U;
        } else if (distance - bar.pendingDistance >= 15.0f) {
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
            /* The one-sided shoulder on the last approach turn can narrow
               briefly before the axle turns. The bar follows that turn by 196 mm. */
            if (!bar.shortReturn && distance - bar.lastTurn > 310.0f * bar.scale) return;
            bar.pending = 1;
            bar.pendingDistance = distance;
            bar.pendingHeading = run.heading;
            bar.pendingAt = now;
        } else lineCrossing(now);
    }
    if (run.status == LAP_RUNNING && full && now - run.blackSince >= LINE_BLACK_STOP_MS &&
        Track_Control_RouteStatus() == TRACK_ROUTE_FOLLOW)
        stop(LAP_BLACK, now);
}

/* A stopped run used to park the car for the rest of the lap: the caller only
   drives while LAP_RUNNING. If the stripe shows up again, keep going. */
static void tryResume(uint32_t now, uint8_t bits)
{
    uint8_t narrow;
    if (run.status != LAP_BLACK && run.status != LAP_LOST && run.status != LAP_ENCODER) return;
    narrow = bits == 4U || bits == 6U || bits == 12U;
    if (!narrow) { run.resumeSince = 0; return; }
    if (!run.resumeSince) { run.resumeSince = now; return; }
    if (now - run.resumeSince < LAP_RESUME_MS) return;
    run.elapsed = now - run.start;
    run.start = now - run.elapsed;
    run.status = LAP_RUNNING;
    run.lastPulse = now;
    run.blackSince = run.resumeSince = 0;
    run.blackActive = 0;
}

void Track_LineMark(uint32_t now, uint8_t bits)
{
    if (run.status == LAP_RUNNING) checkMainCourseMark(now, bits);
    else tryResume(now, bits);
}

void Track_ObserveLine(uint32_t now, Track_State_t state, const Encoder_Sample_t *enc)
{
    Track_RouteStatus_t route = Track_Control_RouteStatus();
    int left, right;
    if (run.status != LAP_RUNNING) return;
    Track_Control_ForwardDeltas(enc, &left, &right);
    updatePosition(left, right);
    if (run.distance >= LAP_ABORT_MM) {
        stop(LAP_DONE, now);
        return;
    }
    lineProgress(route, left, right);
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
