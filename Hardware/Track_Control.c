#include "Track_Control.h"
#include "CarBoard.h"
#include "Motor.h"
#include <string.h>
#include <stdlib.h>

/* Distances use the sum of wheel ticks (~6.9/mm). Heading uses right
   minus left ticks (~8.7/degree). Positive steering is to the left. */
#define MM(mm) ((int32_t)((mm) * 69L / 10L))
#define CRUISE_PWM 260
#define BRIDGE_PWM 170

typedef enum { ROAD, ENTERING, ISLAND, EXITING, DEPARTED } Route;
typedef enum { ON_LINE, BRIDGE, TURNING } Motion;
static struct {
    Route route;
    Motion motion;
    Track_RouteStatus_t fault;
    int leftSign, rightSign, leftSum, rightSum;
    int32_t distance, heading, branchStart, branchHeading;
    int32_t entryAfter, legAt, legHeading, straightHeading, exitAt, blankStart, blankHeading, edgeHeading, edgeAt;
    int32_t contactAt, holeLimitFrom;
    uint32_t contactSince;
    int inContact, pairSide, farBank, captureSteer, captureSide;
    int32_t captureHeading;
    uint32_t captureAt;
    int32_t markHeading, wideAt, straightFrom, curveAt, sampleDistance, sampleHeading;
    int wideSide;
    uint32_t lastTick, lastPulse, lastBlack, markAt;
    uint32_t candidateAt, centeredAt;
    int side, islands, vertices, direction, candidate, edge, lastError, lastMask;
    int left, right, crossing, seen, active, centered;
    int yawRate;
    int32_t dampUntil;
} line;

static int clamp(int x, int lo, int hi)
{
    return x < lo ? lo : (x > hi ? hi : x);
}

static int stripe(uint8_t bits, int side)
{
    int i, count = 0, sum = 0;
    for (i = 0; i < 5; ++i) {
        int position = side < 0 ? i - 2 : 2 - i;
        if (bits & (1U << (position + 2))) {
            ++count;
            sum += 100 * position;
        } else if (side && count) break;
    }
    return count ? sum / count : 0;
}

void Track_Control_Reset(Car_ControlState_t *car)
{
    if (!car) return;
    memset(&line, 0, sizeof(line));
    memset(&car->Track, 0, sizeof(car->Track));
    memset(&car->SpeedLoop, 0, sizeof(car->SpeedLoop));
    car->TrackState = TRACK_STATE_UNKNOWN;
    Encoder_Clear();
}

void Track_Control_ForwardDeltas(const Encoder_Sample_t *enc, int *left, int *right)
{
    *left = enc->LeftDelta * line.leftSign;
    *right = enc->RightDelta * line.rightSign;
}

Track_RouteStatus_t Track_Control_RouteStatus(void)
{
    if (line.fault) return line.fault;
    if (line.route == ENTERING || line.route == EXITING) return TRACK_ROUTE_JUNCTION;
    if (line.route == DEPARTED) return TRACK_ROUTE_EXITED;
    return TRACK_ROUTE_FOLLOW;
}

uint8_t Track_Control_OnMainLine(void)
{
    return !line.fault && line.motion == ON_LINE && (line.route == ROAD || line.route == DEPARTED);
}

static void measure(Car_ControlState_t *car, uint32_t now, uint32_t dt)
{
    int left, right;
    car->Encoder = Encoder_GetSampleAndClear();
    car->SpeedLoop.LeftSpeed = abs(car->Encoder.LeftDelta);
    car->SpeedLoop.RightSpeed = abs(car->Encoder.RightDelta);
    if (line.left > 0 && line.right > 0) {
        if (!line.leftSign) {
            line.leftSum += car->Encoder.LeftDelta;
            if (abs(line.leftSum) >= 6) line.leftSign = line.leftSum > 0 ? 1 : -1;
        }
        if (!line.rightSign) {
            line.rightSum += car->Encoder.RightDelta;
            if (abs(line.rightSum) >= 6) line.rightSign = line.rightSum > 0 ? 1 : -1;
        }
    }
    Track_Control_ForwardDeltas(&car->Encoder, &left, &right);
    line.distance += left + right;
    line.heading += right - left;
    if (dt && dt <= 36U)
        line.yawRate += ((right - left) * 36 / (int)dt - line.yawRate) / 3;
    if (left || right) line.lastPulse = now;
    if (line.distance - line.sampleDistance >= MM(30)) {
        if (labs(line.heading - line.sampleHeading) > 68) line.curveAt = line.distance;
        line.sampleDistance = line.distance;
        line.sampleHeading = line.heading;
    }
    if (line.route == DEPARTED && line.distance - line.exitAt > MM(180)) line.route = ROAD;
    /* The two start directions differ at the first 190 mm landmark:
       one crosses it straight, the other turns into the Omega approach. */
    if (!line.direction && line.distance >= MM(320))
        line.direction = labs(line.heading) > 350 ? -1 : 1;
}

static int ringWindow(void)
{
    int32_t d = line.distance;
    if (!line.direction || line.islands >= 2 || d < line.entryAfter ||
        d - line.curveAt < MM(160)) return 0;
    if (line.islands) {
        d -= line.exitAt;
        return d >= MM(2810) && d <= MM(4000);
    }
    return line.direction > 0 ? d >= MM(4050) && d <= MM(5300) :
                                d >= MM(7450) && d <= MM(9400);
}

static int forkOnSide(uint8_t bits, int side)
{
    int outer = side > 0 ? 16 : 1;
    int otherSide = side > 0 ? 7 : 28;
    return bits != 31 && (bits & outer) && (bits & otherSide);
}

static void observeFork(uint32_t now, uint8_t bits)
{
    int exit = line.route == ISLAND;
    int side = exit ? -line.side : line.direction;
    if (exit) {
        int32_t leg = line.distance - line.legAt;
        if (leg < MM(165)) line.legHeading = line.heading;
        if (line.vertices < 5 && leg > MM(275) &&
            line.side * (line.heading - line.legHeading) > 352) {
            ++line.vertices;
            line.legAt = line.distance;
        }
    }
    if ((exit && (line.vertices < 5 || line.distance - line.legAt < MM(215))) ||
        (!exit && (line.route != ROAD || line.motion != ON_LINE || !ringWindow()))) return;
    if (!forkOnSide(bits, side)) { line.candidate = 0; return; }
    if (!line.candidate) { line.candidateAt = now; line.candidate = 1; }
    if (now - line.candidateAt < 6U) return;
    line.candidate = 0;
    line.route = exit ? EXITING : ENTERING;
    line.branchStart = line.distance;
    line.branchHeading = line.heading;
    if (!exit) {
        line.side = side;
        line.vertices = 0;
        line.legAt = line.distance;
    }
    line.crossing = 0;
    line.motion = ON_LINE;
}

/* Fast polling records what passed under the bar. Only RunMask drives. */
void Track_Control_Observe(Car_ControlState_t *car, uint32_t now, uint8_t bits)
{
    int pos;
    if (!car || line.fault) return;
    if (bits) {
        line.seen = 1;
        line.lastBlack = now;
        observeFork(now, bits);
    } else line.candidate = 0;
    if (bits == 31 && !line.crossing) {
        line.crossing = 1;
        line.markHeading = line.heading;
        line.markAt = now;
    }
    if (line.crossing && (now - line.markAt > 135U || bits == 24 || bits == 16 ||
                          bits == 3 || bits == 1)) line.crossing = 0;
    if (bits == 28 || bits == 30 || bits == 7 || bits == 15) {
        line.wideSide = (bits & 16) ? 1 : -1;
        line.wideAt = line.distance;
    }
    pos = stripe(bits, 0);
    if (bits && abs(pos) >= 50 && bits != 31) {
        int side = pos > 0 ? 1 : -1;
        if (line.edge != side || line.distance - line.edgeAt > MM(14)) line.edgeHeading = line.heading;
        line.edge = side;
        line.edgeAt = line.distance;
    } else if (bits && (bits & 4) && line.distance - line.edgeAt > MM(15)) line.edge = 0;
    int central = (bits & 4U) && !(bits & 17U);
    int wideContact = bits == 28U || bits == 7U || bits == 30U || bits == 15U;
    if (central || (line.motion == BRIDGE && wideContact)) {
        if (!line.centered) line.centeredAt = now;
        line.centered = 1;
    } else line.centered = 0;
    if (bits) line.lastMask = bits;
}

static void branchDrive(uint8_t bits, int *base, int *steer)
{
    int travel = line.distance - line.branchStart;
    int turned = line.heading - line.branchHeading;
    int target = line.side * 262 * clamp(travel - MM(32), 0, MM(80)) / MM(80);
    int exit = line.route == EXITING;
    int sensed = travel >= MM(32) ? stripe(bits, exit ? -line.side : line.side) : 0;
    *base = 151;
    *steer = clamp((target - turned) / 2 + sensed / 2, -138, 138);
    int acquired = travel >= MM(178) && line.centered && line.side * turned >= 180;
    /* Past the contact the outgoing stripes are separated by more than the
       bar width. A sustained single stripe and a measured turn can finish
       capture even with unequal wheel scales. */
    if (travel >= MM(215) && line.centered && line.side * turned >= 95)
        acquired = 1;
    if (travel >= MM(238) && (bits == 8U || bits == 2U || line.centered) &&
        line.side * turned >= 85)
        acquired = 1;
    if (acquired) {
        line.route = exit ? DEPARTED : ISLAND;
        if (exit) { ++line.islands; line.exitAt = line.distance; }
        else line.legHeading = line.heading;
        line.edge = 0;
    } else if (travel > MM(340)) line.fault = TRACK_ROUTE_FAILED;
}

static int bridgeDrive(Car_ControlState_t *car, uint32_t now, uint8_t bits,
                       int *base, int *steer)
{
    int side = bits == 24 ? 1 : (bits == 3 ? -1 : 0);
    if (line.distance - line.holeLimitFrom > MM(78)) line.farBank = 1;
    if (bits) {
        if (!line.inContact) line.contactSince = now;
        if (now - line.contactSince >= 12U) line.holeLimitFrom = line.distance;
        line.blankHeading = line.heading;
        if (side && side != line.pairSide) line.contactAt = line.distance;
        if (side && line.distance - line.contactAt >= MM(2)) {
            line.captureSide = side;
            line.captureHeading = line.heading;
            if (!line.farBank) {
                line.edge = side;
                line.motion = TURNING;
            }
        }
    }
    line.inContact = bits != 0;
    line.pairSide = side;
    /* An elbow can briefly disappear between two probes. If it widens
       again before the expected far bank, follow the visible outgoing leg. */
    if (!line.farBank && line.wideAt >= line.blankStart && line.wideSide &&
        (side || bits == 1 || bits == 16)) {
        line.edge = line.wideSide;
        line.motion = TURNING;
    }
    if (line.motion == TURNING) return 0;

    *base = BRIDGE_PWM;
    if (bits) {
        line.captureSteer = clamp(stripe(bits, 0), -125, 125);
        line.captureAt = now;
        *steer = line.captureSteer;
    } else if (line.captureSide && line.captureSide * line.captureSteer > 0 &&
               line.captureSide * (line.heading - line.captureHeading) < 605 &&
               now - line.captureAt < 600U) {
        *steer = line.captureSide * 143;
    } else if (line.captureSteer && now - line.captureAt < 120U) {
        *steer = line.captureSteer * (int)(120U - (now - line.captureAt)) / 120;
        line.blankHeading = line.heading;
    } else {
        *steer = clamp((int)(line.blankHeading - line.heading), -64, 64);
    }
    car->TrackState = TRACK_STATE_LOST;
    if (line.distance - line.holeLimitFrom > MM(205) || now - line.lastBlack > 1900U)
        line.fault = TRACK_ROUTE_FAILED;
    return 1;
}

static void driveLine(Car_ControlState_t *car, uint32_t now, uint8_t bits, int *base, int *steer)
{
    int error, strength;
    if (line.route == ENTERING && !bits && line.distance - line.branchStart < MM(34)) {
        /* A perpendicular elbow has no through stripe at the trailing edge.
           Release the tentative choice while the original edge is still known. */
        line.route = ROAD;
        line.entryAfter = line.distance + MM(260);
        line.edge = line.side;
        line.motion = TURNING;
        line.blankStart = line.distance;
        line.blankHeading = line.heading;
    }
    if (line.route == ENTERING || line.route == EXITING) {
        branchDrive(bits, base, steer);
        car->TrackState = TRACK_STATE_CROSSROAD;
        return;
    }
    if (!bits && line.motion == ON_LINE) {
        int edge = line.edge && line.distance - line.edgeAt < MM(20);
        int corner = edge && (abs(stripe(line.lastMask, 0)) >= 145 ||
                              (abs(stripe(line.lastMask, 0)) >= 50 && line.edge * (line.heading - line.edgeHeading) > 48) ||
                              line.lastMask == 7 || line.lastMask == 28 ||
                              line.lastMask == 15 || line.lastMask == 30);
        if (line.wideSide && (line.distance - line.wideAt < MM(12) ||
            (line.distance - line.wideAt < MM(32) &&
             line.wideSide * stripe(line.lastMask, 0) >= 95))) {
            corner = 1;
            line.edge = line.wideSide;
        }
        line.motion = corner ? TURNING : BRIDGE;
        line.blankHeading = corner ? line.heading : line.straightHeading;
        line.blankStart = line.holeLimitFrom = line.distance;
        line.inContact = 0;
        line.pairSide = line.farBank = line.captureSteer = line.captureSide = 0;
        line.straightFrom = line.distance;
    }
    if (line.motion != ON_LINE && line.centered && now - line.centeredAt >= 9U) {
        /* The closest island contact is 582 mm beyond the straight gap. */
        if (line.motion == BRIDGE && line.farBank)
            line.entryAfter = line.distance + MM(220);
        line.motion = ON_LINE;
        line.dampUntil = line.distance + MM(85);
    }
    if (line.motion == BRIDGE && bridgeDrive(car, now, bits, base, steer)) return;
    if (line.motion == TURNING) {
        if (bits && abs(stripe(bits, 0)) <= 100) {
            line.motion = ON_LINE;
            line.dampUntil = line.distance + MM(85);
        } else {
            *base = 74;
            *steer = 185 * line.edge;
            car->TrackState = line.edge > 0 ? TRACK_STATE_TURN_LEFT : TRACK_STATE_TURN_RIGHT;
            if ((!bits && labs(line.heading - line.blankHeading) > 925) || now - line.lastBlack > 1400U)
                line.fault = TRACK_ROUTE_FAILED;
            return;
        }
    }
    if (line.crossing) {
        *base = 185;
        *steer = clamp((int)(line.markHeading - line.heading), -55, 55);
        car->TrackState = TRACK_STATE_CROSSROAD;
        return;
    }
    if (line.distance - line.straightFrom > MM(60))
        line.straightHeading += (line.heading - line.straightHeading) / 14;
    else line.straightHeading = line.heading;
    error = stripe(bits, 0);
    strength = abs(error);
    if (strength >= 95) line.straightFrom = line.distance;
    *base = 171 + clamp((int)(line.distance - line.straightFrom - MM(100)) / 12, 0, CRUISE_PWM - 171)
            - strength / 3;
    *steer = error + clamp((error - line.lastError) / 3, -22, 22);
    if (line.distance < line.dampUntil)
        *steer -= clamp(line.yawRate / 2, -46, 46);
    car->TrackState = strength < 50 ? TRACK_STATE_CENTER :
                      (error > 0 ? TRACK_STATE_TURN_LEFT : TRACK_STATE_TURN_RIGHT);
    line.lastError = error;
}

void Track_Control_RunMask(Car_ControlState_t *car, uint32_t now, uint8_t bits)
{
    int base = 0, steer = 0, limit, left, right;
    uint32_t dt;
    if (!car) return;
    if (!line.active) {
        line.active = 1;
        line.lastTick = line.lastPulse = now;
    }
    dt = now - line.lastTick;
    line.lastTick = now;
    measure(car, now, dt);
    Track_Control_Observe(car, now, bits & 31U);
    if (line.seen && !line.fault) {
        driveLine(car, now, bits & 31U, &base, &steer);
        if (now - line.lastPulse > 800U) line.fault = TRACK_ROUTE_NO_PULSE;
    } else if (!line.seen) line.lastPulse = now;
    limit = (line.motion == TURNING ? 5 : 2) * clamp((int)dt, 1, 16);
    left = clamp(base - steer, -140, 340);
    right = clamp(base + steer, -140, 340);
    line.left += clamp(left - line.left, -limit, limit);
    line.right += clamp(right - line.right, -limit, limit);
    if (line.fault || !line.seen) {
        line.left = line.right = 0;
        car->TrackState = TRACK_STATE_LOST;
        Motor_Stop();
    } else Motor_SetSpeed(line.left, line.right);
    car->SpeedLoop.LeftTarget = line.left;
    car->SpeedLoop.RightTarget = line.right;
    car->SpeedLoop.BalanceCorrection = line.left - line.right;
}

void Track_Control_Run(Car_ControlState_t *car)
{
    Track_SensorFrame_t f = Track_ReadSensors();
    uint8_t raw = (f.Left << 4) | (f.MidLeft << 3) | (f.Center << 2) | (f.MidRight << 1) | f.Right;
    Track_Control_RunMask(car, CarBoard_Millis(), TRACK_ACTIVE_LEVEL == Bit_SET ? raw : (raw ^ 31U));
}

