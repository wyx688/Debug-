#include "LapTrack.h"
#include "Track_Control.h"
#include "TrackSettings.h"
#include "TrackProfile.h"
#include "Motor.h"
#include "MotionControl.h"
#include "ChassisConfig.h"
#include <math.h>
#include <stdlib.h>
#include <string.h>

#define MM_PER_TICK CHASSIS_MM_PER_TICK  /* 48 mm �֣�ÿת 520 ������ */
#define WHEEL_SPACING_MM CHASSIS_WHEEL_SPACING_MM
#define LINE_MARK_CONFIRM_MS  6U
#define LINE_BLACK_HOLD_MS    240U
/* A whole-black bar is also produced by a junction vertex and by a wide
   transverse mark. Giving up needs the black to stay for far longer. */
#define LINE_BLACK_STOP_MS    2600U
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
    uint32_t blackSince, blackLast, resumeSince;
    int8_t forkSide;
    uint32_t firstFork, firstMark;
    int side, lastEdgeSide;
    uint32_t lastEdgeTime;
    float cornerDifference;
    uint8_t centered;
    uint8_t haveFollowSample, followBits;
    uint32_t followTime;
    float followError, followRate, followIntegral;
    TrackParameters parameters;
    uint32_t start, elapsed, lastPulse, maneuverTime;
    float distance, lapStart, maneuverStart, nextFork, x, y, heading;
} run;

/* Local distances between transverse marks are independent of accumulated yaw. */
static struct {
    uint8_t active, seenBits, fourBlack, fromCenter, sawCenter, qualified;
    uint8_t haveMark, crossFirst, consumed;
    uint8_t exits, onExit, shortReturn, pending;
    int8_t mapSide;
    float bendYaw, bendWeight, bendMoment, bendLast, bendStart;
    float pivot[3], angle[3];
    float homeBar, rectangleCross, reverseGapExit;
    float firstExit, lastExit, remaining, scale;
    float turnDiff, turnWindow, lastTurn, pendingDistance, pendingHeading;
    uint8_t weakActive;
    uint32_t weakAt, weakLast, pendingAt;
    uint32_t first, last, centerAt;
    float previousMark, expectedFinish, tolerance;
} bar;

void Track_Ready(void)
{
    memset(&run, 0, sizeof(run));
    memset(&bar, 0, sizeof(bar));
    MotionControl_Stop();
}
LapStatus Track_Status(void) { return run.status; }
TrackMotion Track_Motion(void) { return run.motion; }
uint8_t Track_Laps(void) { return run.laps; }
uint32_t Track_Time(uint32_t now) { return run.status == LAP_RUNNING ? now - run.start : run.elapsed; }

static void stop(LapStatus reason, uint32_t now)
{
    run.elapsed = now - run.start;
    run.status = reason;
    MotionControl_Stop();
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
    run.parameters = *TrackProfile_Parameters();
    run.status = LAP_RUNNING;
    if (TrackProfile_Current() != TRACK_PROFILE_STABLE) MotionControl_Begin(now);
    run.start = run.lastPulse = now;
    run.target = target;
    run.onStartBar = wideBar(bits) || bits == 15U || bits == 30U;
}

void Track_Start(uint32_t now, uint8_t bits, uint8_t target, uint16_t speed)
{
    Track_BeginRun(now, bits, target);
    run.onStartBar = wideBar(bits);
    run.speed = speed;
    MotionControl_SetCommand(speed, speed);
}

void Track_Halt(uint32_t now)
{
    if (run.status == LAP_RUNNING) stop(LAP_STOP, now);
    else MotionControl_Stop();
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

/* The dimensioned course crosses the same junction twice around each
   rectangular loop. The 225 x 280 loop measures 1010 mm, the 400 x 380
   loop 1560 mm. The remaining main line from the last such pair is about
   5990 mm in one direction, or 190 mm in the reverse direction. */
/* Measure the center of a physical bend from wheel travel. Group steering
   pulses until the axle has gone straight for 60 mm, or starts the next bend. */
static void courseBend(float distance, float yaw)
{
    float weight = fabsf(yaw);
    if (bar.bendWeight > 0.0f && (distance - bar.bendLast > 60.0f ||
        (bar.bendYaw * yaw < 0.0f && weight > 0.055f))) {
        if (fabsf(bar.bendYaw) >= 0.40f) {
            int i;
            for (i = 2; i > 0; --i) {
                bar.pivot[i] = bar.pivot[i - 1];
                bar.angle[i] = bar.angle[i - 1];
            }
            bar.pivot[0] = bar.bendStart + bar.bendMoment / bar.bendWeight;
            bar.angle[0] = bar.bendYaw;
            if (distance > 14500.0f && bar.angle[0] < -0.92f && bar.angle[0] > -2.65f) {
                float last = bar.pivot[0] - bar.pivot[1];
                float prior = bar.pivot[1] - bar.pivot[2];
                /* From the Omega, two 220 mm sides end in a right 45 then
                   a right 90. In reverse the final rectangle has three right
                   angles separated by 380 and 400 mm sides. */
                if (bar.mapSide > 0 && last > 140 && last < 305 && prior > 140 && prior < 400 &&
                    bar.angle[1] < -0.38f && bar.angle[1] > -1.14f && bar.angle[2] > 0.36f)
                    bar.homeBar = bar.pivot[0] + 197.0f * last / 229.0f;
                else if (bar.mapSide > 0 && bar.angle[0] < -1.72f && bar.angle[1] > 0.35f &&
                         bar.angle[2] > 0.35f && last > 270 && last < 470 && prior > 140 && prior < 315)
                    /* The last 45 and 90 degree turns can merge at the axle.
                       Their yaw-weighted center is about 75 mm before the last bend. */
                    bar.homeBar = bar.pivot[0] + 272.0f * prior / 220.0f;
                else if (bar.mapSide < 0 && last > 255 && last < 495 && prior > 250 && prior < 495 &&
                         bar.angle[1] < -1.0f && bar.angle[2] < -1.0f)
                    bar.homeBar = bar.pivot[0] + 570.0f * (last + prior) / 780.0f;
            }
        }
        bar.bendWeight = bar.bendYaw = bar.bendMoment = 0.0f;
    }
    if (weight >= 0.018f) {
        if (bar.bendWeight == 0.0f) bar.bendStart = distance;
        bar.bendMoment += (distance - bar.bendStart) * weight;
        bar.bendWeight += weight;
        bar.bendLast = distance;
        bar.bendYaw += yaw;
    }
}

static void lineProgress(Track_RouteStatus_t route, int left, int right)
{
    float distance = run.distance - run.lapStart;
    float step = (left + right) * (MM_PER_TICK * 0.5f);
    /* Keep a local heading-change observation across about 45 mm. Unlike
       the absolute pose, it does not accumulate error around the islands. */
    if (!bar.mapSide && run.onStartBar && distance >= 110.0f && distance <= 810.0f &&
        fabsf(run.heading) >= 0.78f) {
        if (distance < 325.0f) bar.mapSide = -1;
        else if (distance > 420.0f) bar.mapSide = 1;
    }
    courseBend(distance, (right - left) * (MM_PER_TICK / WHEEL_SPACING_MM));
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

/* The first corner is about 570 mm from the launch bar in the drawing's
   upward direction, and 197 mm away in the opposite direction. The two
   hexagons are on the same side of the trunk within a given lap. */
int Track_MapIslandSide(void)
{
    float d = run.distance - run.lapStart;
    if (!bar.mapSide || bar.exits >= 2) return 0;
    if (bar.exits == 1) {
        d -= bar.firstExit;
        return (d >= 2600.0f && d <= 4250.0f) ? bar.mapSide : 0;
    }
    if (bar.mapSide > 0) return d >= 3800.0f && d <= 5300.0f ? 1 : 0;
    /* Reverse launch approaches the first island 650 mm after turning
       right onto the lower tangent. The earlier right angle is not a fork. */
    return d >= 7050.0f && d <= 9400.0f && bar.angle[0] < -0.80f &&
           d - bar.pivot[0] >= 330.0f && d - bar.pivot[0] <= 820.0f ? -1 : 0;
}

/* The upper straight has a 120 mm gap. From the semicircle it is
   about 3980 mm into the lap, before either island. In reverse it is
   582 mm from the second island's tangent, measured after exit capture. */
int Track_AtMappedGap(void)
{
    float distance = run.distance - run.lapStart;
    float sinceBend = distance - bar.pivot[0];
    if (bar.mapSide > 0 && bar.exits == 0)
        return distance >= 3480.0f && distance <= 4430.0f ? 1 : 0;
    if (bar.reverseGapExit || bar.mapSide > 0 || (!bar.mapSide && bar.crossFirst)) return 0;

    if (bar.exits == 2 && (bar.mapSide < 0 || bar.shortReturn) && bar.scale > 0.0f) {
        float sinceExit = (distance - bar.lastExit) / bar.scale;
        if (sinceExit >= 200.0f && sinceExit <= 780.0f) return -1;
    }

    /* The reverse gap starts around 18.5 m from launch after the smaller
       island. Its exit onto the main line is a gentle right turn. In
       this distance window the full-width straight starts 582 mm before
       the gap, so the recent bend can locate it even if an exit was missed. */
    if (run.onStartBar && distance >= 16300.0f && distance <= 20700.0f &&
        sinceBend >= 435.0f && sinceBend <= 775.0f &&
        bar.angle[0] >= -0.94f && bar.angle[0] <= -0.25f)
        return -1;
    return 0;
}

/* Locate the Omega and the consecutive bends from the launch or second exit.
   The encoder windows only enable stronger correction when probes see a turn. */
int Track_OnAngularSection(void)
{
    float distance = run.distance - run.lapStart;
    if (bar.mapSide < 0 && !bar.exits)
        return (distance >= 150.0f && distance <= 2300.0f) ||
               (distance >= 3430.0f && distance <= 5320.0f);
    if (bar.mapSide > 0 && bar.exits == 2 && bar.scale > 0.0f) {
        float sinceExit = (distance - bar.lastExit) / bar.scale;
        return (sinceExit >= 3280.0f && sinceExit <= 5300.0f) ||
               (sinceExit >= 6150.0f && sinceExit <= 8750.0f);
    }
    return 0;
}

/* The long left straight is between the two islands in either direction.
   The first exit is the local distance reference and the final approach stays slow. */
int Track_FixedCourseStraight(void)
{
    float sinceExit;
    if (bar.exits != 1U || !bar.mapSide) return 0;
    sinceExit = run.distance - run.lapStart - bar.firstExit;
    return sinceExit >= (bar.mapSide > 0 ? 1150.0f : 950.0f) && sinceExit <= 2250.0f;
}

/* Leave a braking margin before each bend or island contact. Distances are
   measured from launch, the last island exit, or the far side of the gap. */
int Track_SpeedTestLongStraight(void)
{
    float distance = run.distance - run.lapStart;
    if (!bar.mapSide) return 0;
    if (bar.exits == 1U) {
        float sinceExit = distance - bar.firstExit;
        return sinceExit > 1020.0f && sinceExit < 2350.0f;
    }
    if (bar.mapSide > 0) {
        float sinceExit = distance - bar.lastExit;
        return bar.exits == 2U &&
               ((sinceExit > 920.0f && sinceExit < 1540.0f) ||
                (sinceExit > 2370.0f && sinceExit < 3010.0f));
    }
    if (bar.exits == 2U) {
        float sinceGap = distance - bar.reverseGapExit;
        return bar.reverseGapExit > 0.0f && sinceGap > 130.0f && sinceGap < 450.0f;
    }
    return (distance > 2400.0f && distance < 3160.0f) ||
           (distance > 4920.0f && distance < 5550.0f) ||
           (distance > 6900.0f && distance < 7360.0f);
}

void Track_MappedGapPassed(int direction)
{
    if (direction < 0 && bar.reverseGapExit <= 0.0f)
        bar.reverseGapExit = run.distance - run.lapStart;
}

/* Toward the Omega the first left elbow is 197 mm from the start bar.
   In the other direction a transverse cross comes first at 190 mm. */
int Track_AtLaunchElbow(void)
{
    float distance = run.distance - run.lapStart;
    return run.onStartBar && !bar.crossFirst && !bar.mapSide &&
           distance >= 95.0f && distance <= 255.0f && fabsf(run.heading) < 0.48f;
}

int Track_SkipIslandEntry(void)
{
    float distance = run.distance - run.lapStart;
    if (run.onStartBar && distance < 900.0f) return 1;
    if (!bar.mapSide) return 0;
    if (bar.exits == 2) return 1;
    /* The upper semicircle can look like a fork before the 120 mm gap.
       Both approach distances leave room for wheel slip before the island. */
    return !bar.exits && distance < (bar.mapSide > 0 ? 3350.0f : 6100.0f);
}

/* Use the last completed bends as local distance references. At the end of
   the 225 and 280 mm legs the forward sensor bar is ahead of the axle.
   Return the expected turn sign only inside this rectangle. */
int Track_RectangleTurn(void)
{
    float d = run.distance - run.lapStart;
    float pivot = bar.pivot[0], previous = bar.pivot[1], earlier = bar.pivot[2];
    float angle = bar.angle[0], previousAngle = bar.angle[1];
    float since, leg, prior;
    float sinceCross = d - bar.rectangleCross;
    int side = bar.mapSide;
    /* The reverse approach crosses the same junction just before the
       rectangle. Use that local marker when wheel slip changes the length
       measured from the previous bend. */
    int fromRectangleCross = !bar.exits && side <= 0 && bar.rectangleCross > 0.0f &&
                             sinceCross >= 255.0f && sinceCross <= 650.0f;
    if (fromRectangleCross) side = -1;
    if (!side) return 0;

    /* Consecutive elbows can start before the previous bend has been
       published. Include a strong bend while its axle odometry is fresh. */
    if (bar.bendWeight > 0.0f && side * bar.bendYaw >= 0.98f &&
        side * bar.bendYaw <= 2.25f) {
        float pending = bar.bendStart + bar.bendMoment / bar.bendWeight;
        if (d - pending >= 35.0f && d - pending <= 160.0f) {
            earlier = previous;
            previous = pivot;
            previousAngle = angle;
            pivot = pending;
            angle = bar.bendYaw;
        }
    }
    since = d - pivot;
    leg = pivot - previous;
    prior = previous - earlier;
    if (since < 35.0f || since > 310.0f || side * angle < 0.82f ||
        side * angle > 2.25f) return 0;
    if (fromRectangleCross && since >= 35.0f && since <= 260.0f &&
        pivot - bar.rectangleCross >= 155.0f && pivot - bar.rectangleCross <= 380.0f)
        return -1;
    if (side < 0 && !bar.exits && d >= 5000.0f && d <= 7450.0f) {
        if (leg >= 880.0f && leg <= 1470.0f) return -1;
        if (leg >= 145.0f && leg <= 260.0f && prior >= 880.0f && prior <= 1470.0f &&
            previousAngle < -0.82f) return -1;
    }
    if (side > 0 && bar.exits == 2 && d - bar.lastExit > 750.0f &&
        d - bar.lastExit < 3800.0f) {
        if (leg >= 335.0f && leg <= 510.0f && prior >= 690.0f && prior <= 1020.0f &&
            previousAngle < -0.82f) return 1;
        if (leg >= 190.0f && leg <= 320.0f && prior >= 335.0f && prior <= 510.0f &&
            previousAngle > 0.82f) return 1;
    }
    return 0;
}

int Track_RectangleExitApproach(void)
{
    float distance = run.distance - run.lapStart;
    float since = distance - bar.pivot[0];
    float shortLeg = bar.pivot[0] - bar.pivot[1];
    float entryLeg = bar.pivot[1] - bar.pivot[2];
    if (bar.mapSide >= 0 || bar.exits || distance < 5000.0f || distance > 7450.0f)
        return 0;
    /* The outgoing corner follows two right turns and the short upper leg. */
    return since >= 120.0f && since <= 285.0f &&
           shortLeg >= 145.0f && shortLeg <= 275.0f &&
           entryLeg >= 850.0f && entryLeg <= 1470.0f &&
           bar.angle[0] < -0.82f && bar.angle[1] < -0.82f;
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

static int nearMappedBar(float distance)
{
    /* The sensor bar is ahead of the axle. The bend center also shifts
       when the caster cuts a corner. Limit partial marks to this final strip. */
    float sincePivot = distance - bar.pivot[0];
    float gapReturn = distance - bar.reverseGapExit;
    /* From the far edge of the gap to the launch bar is about 4.36 m.
       On the final leg the cross precedes the bar by 190 mm. A missed
       cross can instead be handled using the last right-angle turn. */
    if (bar.reverseGapExit > 0.0f && gapReturn >= 3870.0f && gapReturn <= 4840.0f &&
        bar.angle[0] <= -0.85f && bar.angle[0] >= -2.3f && sincePivot >= 465.0f &&
        (sincePivot <= 660.0f ||
         (sincePivot <= 745.0f && bar.haveMark &&
          distance - bar.previousMark >= 115.0f && distance - bar.previousMark <= 275.0f)))
        return 1;
    if (bar.homeBar > 0.0f && distance >= bar.homeBar - 125.0f &&
        distance <= bar.homeBar + 45.0f) return 1;
    if (!inReturnSection(distance) || bar.angle[0] > -0.95f || bar.angle[0] < -2.2f)
        return 0;
    /* Wheel slip can split an earlier bend into two events. The known
       return section and its last right angle supply a second local anchor. */
    if (bar.mapSide > 0) return sincePivot >= 45.0f && sincePivot <= 225.0f &&
                               bar.angle[1] < -0.30f && bar.angle[1] > -1.16f;
    return bar.mapSide < 0 && sincePivot >= 400.0f && sincePivot <= 630.0f;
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
    if (!bar.exits && bar.mapSide <= 0 && distance >= 4550.0f && distance <= 7450.0f &&
        bar.fourBlack && (bar.seenBits & 17U) == 17U && !bar.rectangleCross)
        bar.rectangleCross = distance;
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
    if (nearMappedBar(distance)) {
        expected = 1;
        penultimate = 0;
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

    if (nearMappedBar(distance) && run.armed && run.onStartBar &&
        (bits & 17U) && (bits & 14U)) {
        /* A weak finish stripe may only reach one outside probe and its
           neighbor. Two distinct fast samples reject a single reflection. */
        if (!bar.weakActive || now - bar.weakLast > LINE_SAMPLE_GAP_MS) bar.weakAt = now;
        bar.weakActive = 1;
        bar.weakLast = now;
        if (now - bar.weakAt >= LINE_MARK_CONFIRM_MS) {
            lineCrossing(now);
            if (run.status != LAP_RUNNING) return;
        }
    } else bar.weakActive = 0;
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
    narrow = bits == 4U || bits == 6U || bits == 12U ||
             (run.status == LAP_LOST && (bits == 7U || bits == 28U));
    if (!narrow) { run.resumeSince = 0; return; }
    if (!run.resumeSince) { run.resumeSince = now; return; }
    if (now - run.resumeSince < (run.status == LAP_LOST ? 500U : 400U)) return;
    run.elapsed = now - run.start;
    run.start = now - run.elapsed;
    run.status = LAP_RUNNING;
    MotionControl_Begin(now);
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
    lineProgress(route, left, right);
    if (route == TRACK_ROUTE_NO_PULSE) {
        stop(LAP_ENCODER, now);
        return;
    }
    if (route == TRACK_ROUTE_FAILED || route == TRACK_ROUTE_SPIN_LIMIT) {
        stop(route == TRACK_ROUTE_SPIN_LIMIT ? LAP_SPIN : LAP_LOST, now);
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
    run.centered = 0;
    run.cornerDifference = 0.0f;
    run.lastEdgeSide = 0;
}

static void turn(int side)
{
    int base = run.parameters.cornerSpeed;
    int steer = run.parameters.steerLimit;
    int inner, outer;
    if (run.motion == FORK) steer = steer * 2 / 3;
    inner = base > steer ? base - steer : 0;
    outer = base + steer;
    if (side < 0) MotionControl_SetCommand(inner, outer);
    else MotionControl_SetCommand(outer, inner);
}

static int followCorrection(uint32_t now, float error, int base)
{
    int correction;
    int limit = run.parameters.steerLimit;
    uint32_t elapsed = run.haveFollowSample ? now - run.followTime : 0U;
    float integral, proportional, derivative;
    (void)base;
    if (run.haveFollowSample && elapsed <= 100U) {
        run.followRate = (FOLLOW_D_FILTER_MS * run.followRate + (error - run.followError)) /
                         (FOLLOW_D_FILTER_MS + elapsed);
    } else {
        run.followRate = run.followIntegral = 0.0f;
        elapsed = 0U;
    }
    integral = run.followIntegral + error * elapsed / 1000.0f;
    if (integral > 2.0f) integral = 2.0f;
    if (integral < -2.0f) integral = -2.0f;
    if (!run.parameters.ki100) integral = 0.0f;
    proportional = FOLLOW_KP * run.parameters.kp100 / 230.0f * error;
    derivative = FOLLOW_KD_MS * run.parameters.kd100 / 200.0f * run.followRate;
    correction = (int)(run.speed * (proportional + run.parameters.ki100 * integral / 100.0f + derivative));
    if (!((correction > limit && error > 0) || (correction < -limit && error < 0)))
        run.followIntegral = integral;
    run.haveFollowSample = 1;
    run.followTime = now;
    run.followError = error;
    if (correction > limit) return limit;
    if (correction < -limit) return -limit;
    return correction;
}

void Track_Step(uint32_t now, uint8_t bits, int16_t left, int16_t right)
{
    int fl = (bits >> 4) & 1, nl = (bits >> 3) & 1, center = (bits >> 2) & 1;
    int nr = (bits >> 1) & 1, fr = bits & 1;
    int sideCount = fl + nl + nr + fr;
    int count = sideCount ? sideCount : center, offset = 2 * (fr - fl) + nr - nl;
    int wide = wideBar(bits), correction, base;
    int forwardLeft, forwardRight;
    float travel;
    if (run.status != LAP_RUNNING) return;
    MotionControl_WheelDeltas(left, right, &forwardLeft, &forwardRight);
    if (left || right) { run.lastPulse = now; updatePosition(forwardLeft, forwardRight); }
    if (now - run.lastPulse > 1200U) { stop(LAP_ENCODER, now); return; }
    checkLap(now, wide);
    if (run.status != LAP_RUNNING) return;

    travel = run.distance - run.maneuverStart;
    if (run.motion == GAP) {
        if (travel > 180.0f || now - run.maneuverTime > run.parameters.lostLineMs) { stop(LAP_LOST, now); return; }
        if (!bits) { MotionControl_SetCommand(run.speed, run.speed); return; }
        run.motion = FOLLOW;
    }
    if (run.motion == CORNER) {
        /* Strong turns can reverse the inside wheel. Use calibrated signed travel. */
        run.cornerDifference += -run.side * (forwardRight - forwardLeft) * MM_PER_TICK;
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
            MotionControl_SetCommand(run.speed, run.speed);
        }
        return;
    }
    /* The center-only reading removes the old steering command immediately. */
    if (bits == 4U) {
        run.lastEdgeSide = 0;
        run.haveFollowSample = 0;
        run.followIntegral = 0;
        MotionControl_SetCommand(run.speed, run.speed);
        MotionControl_UseSensorGuidance();
        return;
    }
    if (bits == 17U && (run.lastEdgeSide || run.side)) {
        turn(run.lastEdgeSide ? run.lastEdgeSide : run.side);
        return;
    }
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
    if (wide || bits == 20U || bits == 5U) {
        /* Crossings and split strips do not give a single line position. */
        run.haveFollowSample = 0;
        correction = wide ? 0 : (int)run.speed * 70 * offset / (100 * count);
    } else {
        run.followBits = bits;
        correction = followCorrection(now, (float)offset / count, base);
    }
    MotionControl_SetCommand(base + correction, base - correction);
    MotionControl_UseSensorGuidance();
}
