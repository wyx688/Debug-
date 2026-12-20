#include "Pilot.h"
#include "Drive.h"
#include "Lap.h"
#include <math.h>
#include <string.h>

/* 只有当前五路、两轮增量和陀螺角速度参与决策。
 * 左外到右外是 16,8,4,2,1。朝右为正，单位 mm、s、rad。 */
static Report run;
static Setup cfg;
static struct {
    float dt, lastBlack, lastEdge, previousError, slope, leftAt, rightAt;
    float phaseStart, approachYaw, rearm, whiteYaw, blackAt, coastTo;
    float partialAt, lastWing, missingAt, recentWing, lastCenter, departAt;
    float edgeOff, innerOff, steerAt, ringYaw, cornerYaw, curvature;
    float turnEnd, gyroSweep;
    uint32_t partialMs, since, whiteMs, blackMs, settle;
    int8_t side, ringSide, edgeSide;
    uint8_t leftHits, rightHits, partial, clean, consumed;
    uint8_t quiet, stable, wide, splitFrames, centerOnly;
    uint8_t frontFrames, wingFrames, broadFrames, earlyNarrow, innerPair, abrupt, recentWide;
    uint8_t pendingCross, lastLine, centeredWide, pastCenter, innerHold;
    uint8_t testingWidth;
    uint8_t confirmed, haveOuterOff, sharp, whiteFrames, barSeen, shoulder, farFrames;
} s;

static float clip(float x, float a, float b) { return x < a ? a : (x > b ? b : x); }
static float smaller(float a, float b) { return a < b ? a : b; }
static float larger(float a, float b) { return a > b ? a : b; }
static uint8_t inc(uint8_t n) { return n < 255U ? (uint8_t)(n + 1U) : n; }
static float travel(void) { return run.distance - s.phaseStart; }
static uint32_t age(void) { return run.elapsed - s.since; }
static float straightSpeed(void) { return (float)cfg.tune.cruise; }
static float bendSpeed(void) { return smaller(cfg.tune.bend, straightSpeed()); }
static float ringSpeed(void) { return smaller(cfg.tune.ring, bendSpeed()); }
static int core(uint8_t b) { return (b & 4U) != 0; }
static int bar(uint8_t b)
{
    /* 两个最外探头均压线，中间三路允许任意一路短暂漏读。 */
    return b == 31U || b == 27U || b == 29U || b == 23U;
}
static uint8_t outer(int side) { return side > 0 ? 1U : 16U; }
static uint8_t inner(int side) { return side > 0 ? 2U : 8U; }

/* 斜着压横线时可能先后读到 11100、01110、00111。只在同一小段
   位移内把连续两拍的左、右肩线合并，不把单边扩宽当成横线。 */
static int across(uint8_t b)
{
    int wide = bar(b);
    if (run.phase == PH_FORK || run.inRing ||
        (run.phase == PH_CORNER && (travel() > 30.0f || fabsf(run.yaw - s.cornerYaw) > 0.21f))) {
        s.leftHits = s.rightHits = 0U;
        return wide;
    }
    if (run.distance - s.leftAt > 14.0f) s.leftHits = 0U;
    if (run.distance - s.rightAt > 14.0f) s.rightHits = 0U;
    /* 一侧先见线时延续观察。白色缝隙本身绝不能让左右记录同时失效。 */
    if (run.phase == PH_FOLLOW && run.distance < s.rearm) {
        s.leftHits = s.rightHits = 0U;
        return wide;
    }
    if ((b & 17U) == 17U && (b & 14U) && run.phase != PH_CORNER) wide = 1;
    if ((b & 24U) == 24U) { s.leftAt = run.distance; s.leftHits = inc(s.leftHits); }
    if ((b & 3U) == 3U) { s.rightAt = run.distance; s.rightHits = inc(s.rightHits); }
    if (s.leftHits >= 2U && s.rightHits >= 2U && (b & 14U) && (b & 17U) &&
        (core(b) || run.phase != PH_CORNER)) wide = 1;
    return wide;
}

Setup Pilot_Defaults(void)
{
    Setup a = { NOMINAL_MM_TICK, WHEEL_TRACK_MM, SENSOR_LEAD_MM,
                SENSOR_PITCH_MM, LINE_DEFAULTS };
    return a;
}

const Report *Pilot_Report(void) { return &run; }

const char *Pilot_ResultName(Result result)
{
    static const char *const names[] = { "READY", "RUN", "DONE", "STOP", "ENC",
        "LOST", "BLACK", "LOOP", "TURN", "RING", "TIME", "DRIVE", "SETUP" };
    if ((unsigned)result >= sizeof(names) / sizeof(names[0])) return "FAULT";
    return names[result];
}

const char *Pilot_Action(void)
{
    if (run.result != RUN) return Pilot_ResultName(run.result);
    switch (run.phase) {
    case PH_SCAN: return "SCAN";
    case PH_FORK: return run.entering ? "IN" : "OUT";
    case PH_CORNER: return s.side > 0 ? "RIGHT" : "LEFT";
    case PH_BAR: return "CROSS";
    case PH_BRIDGE: return "GAP";
    case PH_ROLL: return "HOME";
    default: return run.inRing ? "RING" : "LINE";
    }
}

void Pilot_Stop(Result result, uint32_t now)
{
    if (result == IDLE) memset(&run, 0, sizeof(run));
    if (run.result == RUN) {
        run.elapsed = now - run.start;
        run.result = result;
    }
    run.leftPwm = run.rightPwm = 0;
    run.aimV = run.aimW = 0.0f;
    Drive_Reset();
}

static void fail(Result why) { Pilot_Stop(why, run.lastTime); }

static void clearError(void)
{
    s.previousError = s.slope = run.error = 0.0f;
}

static void phase(Phase next)
{
    run.phase = next;
    s.phaseStart = run.distance;
    s.since = run.elapsed;
    s.stable = 0;
    clearError();
}

Result Pilot_Start(const Setup *settings, uint32_t now, uint8_t bits)
{
    memset(&run, 0, sizeof(run));
    memset(&s, 0, sizeof(s));
    Drive_Reset();
    if (!settings) return run.result = BAD_SETUP;
    cfg = *settings;
    if (!(cfg.lead >= 35.0f && cfg.lead <= 125.0f && cfg.pitch >= 6.0f &&
          cfg.pitch <= 22.0f && cfg.track >= 80.0f && cfg.track <= 225.0f &&
          cfg.mmTick >= 0.08f && cfg.mmTick <= 0.95f &&
          cfg.tune.cruise >= 140 && cfg.tune.cruise <= 360 &&
          cfg.tune.bend >= 100 && cfg.tune.bend <= 230 &&
          cfg.tune.ring >= 100 && cfg.tune.ring <= 210 && cfg.tune.delay <= 24 &&
          cfg.tune.gain >= 60 && cfg.tune.gain <= 150 && cfg.tune.damping <= 180 &&
          cfg.tune.gap <= 195 && cfg.tune.laps <= 2)) return run.result = BAD_SETUP;
    Lap_Reset(cfg.lead);
    run.start = run.lastTime = now;
    run.mask = bits & 31U;
    s.lastCenter = s.lastEdge = -100.0f;
    return run.result = RUN;
}

/* 分离的两束黑线不做跨空白平均。通常只跟中间连通的一束。 */
static float position(uint8_t b)
{
    int i, sum = 0, n = 0;
    if (core(b)) {
        if (!(b & 8U)) b &= (uint8_t)~16U;
        if (!(b & 2U)) b &= (uint8_t)~1U;
    }
    for (i = 0; i < 5; ++i) {
        if (b & (1U << i)) { sum += 2 - i; ++n; }
    }
    return n ? cfg.pitch * sum / n : 0.0f;
}

static float filtered(float raw)
{
    run.error += s.dt / (0.018f + s.dt) * (raw - run.error);
    s.slope += s.dt / (0.035f + s.dt) *
               ((run.error - s.previousError) / s.dt - s.slope);
    s.previousError = run.error;
    return run.error;
}

static void command(float speed, float rate)
{
    if (run.result == RUN) Drive_Output(&run, &cfg, s.dt, speed, clip(rate, -4.4f, 4.4f));
}

static float hold(float yaw)
{
    return clip(7.0f * (yaw - run.yaw) - 0.23f * run.yawRate, -1.1f, 1.1f);
}

static void cruise(void)
{
    float p = position(run.mask);
    float v = straightSpeed(), e, w, factor;
    if (run.mask == 6U || run.mask == 12U) p *= 0.78f;
    if ((run.mask == 4U || run.mask == 14U) && fabsf(run.yawRate) < 0.38f)
        s.lastCenter = run.distance;
    if (run.mask == 14U) s.centeredWide = inc(s.centeredWide);
    else if (run.mask == 4U && s.centeredWide) --s.centeredWide;
    /* 窄间距探头经过断线边缘时，最末一帧可能只剩一个内探头。
       单帧残影不能把直道断路变成转弯。 */
    s.farFrames = fabsf(p) >= 0.9f * cfg.pitch ? inc(s.farFrames) : 0U;
    if (s.farFrames >= 4U) {
        s.lastEdge = run.distance;
        s.edgeSide = p > 0.0f ? 1 : -1;
    }
    /* 直道上只减轻内侧 L1/R1 的小幅纠偏，偏向判断仍用原始位置。
       遇到急弯、进出环岛以及刚找回线时，保留原来的转向力度。 */
    if (!run.inRing && run.elapsed >= s.settle) {
        if (run.mask == 6U || run.mask == 12U) p *= 0.80f;
        if (run.mask == 2U || run.mask == 8U) p *= 0.82f;
    }
    e = filtered(p);
    if (run.inRing) v = smaller(v, ringSpeed() + 38.0f);
    if (s.settle > run.elapsed || fabsf(e) > 0.55f * cfg.pitch ||
        fabsf(run.yawRate) > 0.86f) v = smaller(v, bendSpeed());
    factor = (0.050f + v * 0.00024f) * (70.0f / cfg.lead);
    w = (factor * e + clip(s.slope * 0.00135f, -0.35f, 0.35f)) * (0.01f * cfg.tune.gain);
    w -= 0.0015f * cfg.tune.damping * run.yawRate;
    command(v, clip(w, -3.0f, 3.0f));
}

/* 已经回到窄线才解除找线。短距离内抑制重复识别刚才的肩线。 */
static void rejoin(void)
{
    if (run.phase == PH_CORNER || run.phase == PH_FORK) s.turnEnd = run.distance;
    phase(PH_FOLLOW);
    s.rearm = run.distance + 0.45f * cfg.lead;
    s.settle = run.elapsed + 155U;
    s.farFrames = 0U;
    s.lastEdge = run.distance - 55.0f;
    cruise();
}

static void bend(int side, int sharp)
{
    s.side = (int8_t)side;
    s.sharp = (uint8_t)sharp;
    s.cornerYaw = run.yaw;
    s.pastCenter = s.whiteFrames = 0U;
    s.curvature = sharp ? 1.0f / (0.81f * cfg.lead) : 1.0f / (1.34f * cfg.lead);
    run.bends = inc(run.bends);
    phase(PH_CORNER);
}

static void turn(void)
{
    float progress = (run.yaw - s.cornerYaw) * s.side;
    float p = position(run.mask) * s.side;
    float v = run.inRing ? ringSpeed() : bendSpeed();
    float rate;
    int narrow = run.mask && !(run.mask & 17U) && (run.mask != 14U || progress > 0.27f);
    /* 偏着进入直角时，可能先只有两个侧探头，晚几拍才出现三连黑和白区。
       在转角初段用这次连续丢线补判，避免一直按缓弯半径向外冲。 */
    if (!run.mask) {
        s.whiteFrames = inc(s.whiteFrames);
        if (!s.sharp && s.whiteFrames >= 3U && progress < 0.54f && travel() < 0.76f * cfg.lead) {
            s.sharp = 1U;
            s.curvature = 1.0f / (0.81f * cfg.lead);
        }
    } else s.whiteFrames = 0U;
    s.pastCenter = (run.mask == 14U || run.mask == 4U) ? inc(s.pastCenter) : 0U;
    if (narrow && p <= 0.5f * cfg.pitch &&
        (!s.sharp || progress > 0.75f || p < -1.0f))
        s.stable = inc(s.stable);
    else s.stable = 0;
    /* 小转角时多看几帧。车刚过折点的一瞬间也会短暂压中线，
       持续居中则直接恢复，不强迫车身转够某个角度。 */
    if ((s.pastCenter >= 6U && travel() > 0.74f * cfg.lead) ||
        (run.mask == 14U && travel() > 0.91f * cfg.lead && !s.sharp) ||
        s.stable >= (progress < 0.49f && p >= -1.0f ? 12U : 3U)) { rejoin(); return; }
    if (age() > 1900U || progress > 2.37f || progress < -0.48f ||
        travel() > 3.75f * cfg.lead || run.distance - s.lastBlack > 2.40f * cfg.lead) {
        fail(TURN_FAIL);
        return;
    }
    if (!run.mask) {
        rate = v * s.curvature;
        if (s.sharp && progress < 0.86f) {
            /* 白区中限制前移，车头转动滞后时仍保留差速。 */
            float lag = travel() / (0.66f * cfg.lead) - progress;
            v *= 1.0f - clip(0.10f + 0.76f * lag, 0.0f, 0.51f);
            rate *= 1.06f;
        }
        if (progress > 1.63f) { rate *= 0.65f; v *= 0.78f; }
    } else {
        float e = filtered(p);
        rate = clip(e * 0.095f + 0.002f * s.slope, -1.85f, 3.4f);
        if (p >= 1.38f * cfg.pitch) rate = larger(rate, v * s.curvature);
        if (s.sharp && progress < 0.92f && p >= -1.0f) rate = larger(rate, 0.82f * v * s.curvature);
        if (p < -0.55f * cfg.pitch) { rate = smaller(rate, -0.9f); v *= 0.9f; }
    }
    command(v, s.side * rate);
}

static void startScan(int side)
{
    s.side = (int8_t)side;
    s.splitFrames = s.haveOuterOff = s.centerOnly = s.confirmed = 0;
    s.quiet = s.frontFrames = s.wingFrames = s.broadFrames = s.earlyNarrow = s.innerPair = 0U;
    s.missingAt = run.distance - 1.0f;
    s.abrupt = (uint8_t)(!core(run.mask) && run.distance - s.lastCenter <= 7.0f);
    s.recentWide = s.pendingCross = s.testingWidth = 0U;
    s.lastWing = run.distance;
    s.approachYaw = run.yaw;
    phase(PH_SCAN);
}

/* 只沿接点之后的斜线转向。第一次接近时，斜边在外侧向中央并拢，
 * 看见它不能直接切弯。回到原接点时，来线在另一侧汇合，应接回主线。 */
static void chooseFork(int leaving)
{
    if (!leaving) {
        s.ringSide = s.side;
        s.ringYaw = s.approachYaw;
        s.gyroSweep = run.ringTurn = 0.0f;
        run.inRing = 1U;
    }
    run.entering = (uint8_t)!leaving;
    s.steerAt = run.distance + (leaving ? 2.0f : cfg.tune.delay);
    run.reference = s.approachYaw + s.ringSide * (30.0f * DEG_TO_RAD);
    phase(PH_FORK);
}

/* 两束黑线分离后只取目标分支的连续探头，不能把两条线平均到白底中间。 */
static uint8_t selectedLine(uint8_t b, int side)
{
    uint8_t line = 0, bit = outer(side);
    unsigned i;
    for (i = 0; i < 5U; ++i) {
        if (b & bit) line |= bit;
        else if (line) break;
        bit = (uint8_t)(side > 0 ? bit << 1 : bit >> 1);
    }
    return line;
}

static void fork(void)
{
    float progress = (run.yaw - s.approachYaw) * s.ringSide;
    float left = (run.reference - run.yaw) * s.ringSide;
    float v = ringSpeed();
    float span = run.distance - s.steerAt;
    uint8_t group = selectedLine(run.mask, run.entering ? s.ringSide : -s.ringSide);
    float pos = position(group) * s.ringSide;
    float limit, rate, fine = 0.0f;
    int narrow = group == run.mask && group && (group & (group - 1U)) == 0;
    if (group == run.mask && (group == 3U || group == 6U || group == 12U || group == 24U || group == 14U))
        narrow = 1;
    if (age() > 2200U || travel() > 3.6f * cfg.lead || progress > 1.18f ||
        progress < -0.45f || run.distance - s.lastBlack > 0.92f * cfg.lead) {
        fail(RING_FAIL);
        return;
    }
    if (span < 0) { command(v, hold(s.approachYaw)); return; }
    /* 斜边开始时只给缓弯曲率，不允许左右轮相反方向。在接到
       单条窄线后，由五路决定是否释放转向，角度不能单独触发完成。 */
    limit = clip(v / ((run.entering && (group & outer(s.ringSide)) ? 1.83f : 2.32f) * cfg.lead), 0.60f, 1.65f);
    if (run.entering) {
        /* 轮胎滑动或低电量时，实际转角可能明显落后于前进距离。
           减少前进量，保持朝选定分支的转向。此时反侧窄线仍可能是主线。 */
        float lag = clip(span * 0.50f / cfg.lead, 0.0f, 0.49f) - progress;
        float rescue = clip((lag - 0.060f) * 3.6f, 0.0f, 0.65f);
        v *= 1.0f - 0.60f * rescue;
        limit = smaller(limit + rescue, smaller(1.60f, 1.94f * v / cfg.track));
    }
    if (group && progress > (run.entering ? 0.34f : 0.19f) && span > 0.64f * cfg.lead) {
        float weight = clip((span / cfg.lead - 0.64f) * 2.2f, 0.0f, 1.0f);
        fine = weight * clip(pos * 0.010f, -0.215f, 0.215f);
    }
    rate = clip(9.0f * (left + fine) - 0.22f * run.yawRate * s.ringSide,
                -0.65f, limit);
    if (narrow && progress > (run.entering ? 0.36f : 0.30f) &&
        span > (group == 14U ? 1.48f : 1.13f) * cfg.lead &&
        (fabsf(pos) <= 1.10f * cfg.pitch || span > 1.38f * cfg.lead)) s.stable = inc(s.stable);
    else s.stable = 0U;
    if (s.stable >= 3U) {
        if (!run.entering) {
            run.rings = inc(run.rings);
            run.inRing = 0U;
        }
        run.entering = 0U;
        rejoin();
        return;
    }
    command(v, rate * s.ringSide);
}

/* 记录扩宽、收窄与短暂失读的顺序。这里仅积累证据，不改变电机指令。 */
static void recordScan(int inn, int ext, int front, float dx)
{
    int side = s.side;
    float wingLength;
    if (ext) {
        s.lastWing = run.distance;
        s.earlyNarrow = 0U;
        s.wingFrames = inc(s.wingFrames);
        if (inn) s.broadFrames = inc(s.broadFrames);
        if (inn && (run.mask & inner(-side))) s.innerPair = inc(s.innerPair);
    }
    s.recentWide = (uint8_t)((s.recentWide << 1) | (inn && ext && core(run.mask) && (run.mask & inner(-side)) ? 1U : 0U));
    if (front && !ext && !(run.mask & outer(-side))) s.frontFrames = inc(s.frontFrames);
    else s.frontFrames = 0U;
    if (s.frontFrames && run.distance - s.lastWing <= 11.0f &&
        (!inn || run.mask == 14U)) s.earlyNarrow = inc(s.earlyNarrow);
    if (!front) {
        s.stable = 0U;
        if (!s.quiet) s.missingAt = run.distance;
    }
    wingLength = s.lastWing - s.phaseStart;
    /* 连续扫过一条短的宽线才恢复巡线。不完整十字可作为穿越记录，
       必须另有完整横线或有效四路横线才能启动计圈。 */
    if (!run.inRing && s.splitFrames < 3U && s.broadFrames >= 3U &&
        wingLength >= (s.innerPair >= 3U ? 4.8f : 10.5f) &&
        wingLength < 30.0f && s.frontFrames >= 7U &&
        ((s.earlyNarrow >= 2U && s.splitFrames < 2U) || s.innerPair >= 3U || s.missingAt >= s.phaseStart ||
         (core(run.mask) && wingLength >= (s.splitFrames ? 17.0f : 14.0f))) &&
        run.distance - s.lastWing > 15.5f && dx < 57.0f)
        s.pendingCross = 1U;
}

/* 扩宽后前方消失。复核横线尾部和短暂失读，剩下的才交给弯道控制。 */
static void resolveMissingFront(int ext, float dx)
{
    float lostAt = s.missingAt - s.phaseStart;
    float waitMm;
    int waitFrames, shortGap;
    if (!run.mask && s.confirmed &&
        (lostAt > 48.0f || s.edgeOff - s.phaseStart > 31.0f)) {
        s.quiet = inc(s.quiet);
        /* 已确认来线汇入，白底不能作为入环信号。只允许短距等回线。 */
        if (run.distance - s.lastBlack > smaller(0.70f * cfg.lead, cfg.tune.gap))
            fail(LOST);
        else command(ringSpeed(), hold(s.approachYaw));
        return;
    }
    /* 见到两侧、分离的线束或突然发白时，给另一侧多留几毫米。 */
    waitMm = (s.innerPair >= 2U || s.splitFrames || s.abrupt ||
              (lostAt < 18.0f && s.broadFrames && (ext || s.quiet > 2U))) ? 13.0f : 5.0f;
    if (lostAt > 24.0f && !s.splitFrames && s.innerPair < 2U) waitMm = 5.0f;
    s.quiet = inc(s.quiet);
    shortGap = !run.mask || (!core(run.mask) && (s.wingFrames >= 2U || s.abrupt) &&
                             (ext || (s.quiet >= 2U && lostAt < 17.0f)));
    waitFrames = s.confirmed || (s.splitFrames && dx < 1.10f * cfg.pitch) ? 7 : 2;
    if (s.quiet < waitFrames ||
        (shortGap && run.distance - s.missingAt < waitMm && s.quiet < 19U)) {
        command(bendSpeed(), hold(s.approachYaw));
        return;
    }
    bend(s.side, (dx < 2.5f * cfg.pitch || (!run.mask && dx < 0.86f * cfg.lead)) &&
                 (dx >= 0.86f * cfg.pitch || !run.mask));
    turn();
}

/* 前方仍有线。依次检查外侧消失、斜线汇合、斜线再次分出。 */
static void traceBranch(int inn, int ext, int leaving, float dx)
{
    s.quiet = 0;
    /* 分岔前的斜线在探头下连续经过一段距离，短毛刺不算斜线。
       前进量由编码器测量，不依赖发车后的总路程。 */
    if (ext && !inn && core(run.mask) && !s.broadFrames) s.splitFrames = inc(s.splitFrames);
    if (!ext && !s.haveOuterOff) { s.edgeOff = run.distance; s.haveOuterOff = 1U; }
    if (ext && !s.confirmed && s.haveOuterOff &&
        (dx < 37.0f || (s.edgeOff - s.phaseStart < 32.0f && dx < 48.0f && run.distance - s.edgeOff < 0.45f * cfg.pitch)))
        s.haveOuterOff = s.centerOnly = 0U;
    if (!s.confirmed && !s.pendingCross && s.haveOuterOff && s.edgeOff - s.phaseStart < 0.72f * cfg.pitch &&
        run.distance - s.edgeOff >= (s.wingFrames >= 3U ? 40.0f : 10.0f) && !ext && !inn) {
        phase(PH_FOLLOW);
        cruise();
        return;
    }
    /* 外探头被反光遮住时，汇入段可能很短。允许三帧相邻的内外探头
       同时见线作为候选。仍需通过后续独立的再分叉判断才能打方向。 */
    if (dx >= 36.0f && s.haveOuterOff &&
        run.distance - s.edgeOff >= 0.45f * cfg.pitch &&
        s.wingFrames >= 3U && (s.edgeOff - s.phaseStart >= 0.72f * cfg.pitch ||
        (s.broadFrames >= 3U && s.edgeOff - s.phaseStart >= 3.0f) ||
        (s.splitFrames && (inn || s.broadFrames >= 2U))))
        s.confirmed = 1U;
    if (s.haveOuterOff && !ext && !inn) {
        if (!s.centerOnly) s.innerOff = run.distance;
        if (run.distance - s.edgeOff > 5.0f) s.centerOnly = 1U;
    }
    /* 探头间距窄时，合流线和分流线在光斑上相连。单侧扩宽必须
       长于一条斜线扫过的宽度，且中线仍在，才认可连续分支。 */
    if (!run.inRing && !s.splitFrames && !s.haveOuterOff && s.recentWide == 255U &&
        s.innerPair >= 35U && dx >= 53.0f && s.centeredWide > 17U) {
        /* 探头间距很小时，中间三路在普通直道也常亮。单侧第四路持续压黑，
           小角度修正后如果消失，说明只是偏线。分支持续存在再选择斜边。 */
        float probeYaw = s.approachYaw + s.side * (2.7f * DEG_TO_RAD);
        s.testingWidth = 1U;
        if (dx > 75.0f && (run.yaw - s.approachYaw) * s.side >= 0.022f) {
            chooseFork(0);
            fork();
        } else command(ringSpeed(), clip(hold(probeYaw), -0.32f, 0.32f));
        return;
    }
    if (s.testingWidth && !ext) { rejoin(); return; }
    if (!run.inRing && !s.splitFrames && s.haveOuterOff &&
        s.broadFrames >= 31U && dx > 66.0f && ext && inn && core(run.mask) &&
        ((s.innerPair >= 40U && s.recentWide == 255U) ||
         (s.edgeOff - s.phaseStart > 32.0f && run.distance - s.edgeOff > 10.0f))) {
        if (++s.stable >= 3U) {
            chooseFork(0);
            fork();
            return;
        }
    } else if (s.confirmed && (!run.inRing || leaving)) {
        /* 入环必须再次看见同侧外探头，只有中心和内探头时继续等。
           离开环岛则找另一侧分出的主线。内探头没有白隙时，留更大间隔。 */
        int newEdge = (run.mask & (inner(s.ringSide) | outer(s.ringSide))) != 0;
        int opened = s.centerOnly && run.distance - s.innerOff > 2.0f;
        int depart = leaving ? (newEdge && !ext) : ext;
        float clearance = (opened ? 0.85f : 1.45f) * cfg.pitch;
        /* 外路反光闪断时在短距离窗口内累计多帧。单个毛刺不足以发出转向。 */
        if (s.stable && run.distance - s.departAt > 18.0f) s.stable = 0U;
        if (depart && run.distance - s.edgeOff > clearance &&
            (leaving || dx >= (s.innerPair >= 6U ? 54.0f : 61.0f))) {
            if (!s.stable) s.departAt = run.distance;
            s.stable = inc(s.stable);
        }
        if (s.stable >= 3U || (!leaving && s.stable >= 2U && ext &&
            s.wingFrames >= 14U && run.distance - s.edgeOff > 2.15f * cfg.pitch)) {
            chooseFork(leaving);
            fork();
            return;
        }
    }
    if (!s.confirmed && !s.pendingCross && s.haveOuterOff && !ext && run.distance - s.edgeOff > 2.20f * cfg.pitch &&
        (!s.splitFrames && s.edgeOff - s.phaseStart < 1.40f * cfg.pitch)) {
        rejoin();
        return;
    }
    if (s.pendingCross && !ext && dx > 50.0f) {
        float w = clip(0.028f * position(run.mask), -0.29f, 0.29f);
        command(bendSpeed(), w - 0.15f * run.yawRate);
    } else command(ringSpeed(), hold(s.approachYaw));
}

static void scan(void)
{
    int side = s.side;
    int inn = (run.mask & inner(side)) != 0;
    int ext = (run.mask & outer(side)) != 0;
    int front = core(run.mask) || (run.mask & inner(-side));
    int leaving = run.inRing && side == -s.ringSide && run.ringTurn > 218.0f;
    float dx = travel();
    /* 环内回到接点时，斜着进入的主线会从环的同侧分出。
       对侧外探头漏读时，利用接近出发方向且出现新分支的先后关系补判。 */
    if (run.inRing && run.gyroGood && run.ringTurn > 305.0f && run.ringTurn < 382.0f &&
        s.gyroSweep > 301.0f && s.gyroSweep < 371.0f &&
        s.phaseStart - s.turnEnd > 1.35f * cfg.lead &&
        side == s.ringSide && s.broadFrames >= 7U && dx >= 11.0f &&
        ext && inn && (core(run.mask) || s.quiet < 4U)) {
        chooseFork(1);
        fork();
        return;
    }
    /* 长直线曾稳定读到中间三路，说明有效黑带较宽。外侧半幅
       持续压黑且对侧内探头已离开时，优先拉回主线，不死守原航向。 */
    if (s.centeredWide > 17U && !s.splitFrames && !s.haveOuterOff &&
        dx > 66.0f && inn && ext && core(run.mask) && !(run.mask & inner(-side))) {
        rejoin();
        return;
    }
    if (age() > 1740U || dx > 13.4f * cfg.pitch) {
        if (run.mask && !ext) rejoin();
        else fail(RING_FAIL);
        return;
    }
    /* 分支靠拢期间，主线可能从中探头移到同侧内探头。仅在已经
       观察到成段的汇合证据后保留原航向，不把这次换位当直角。 */
    if ((s.confirmed || s.pendingCross) && inn && dx < 12.7f * cfg.pitch) front = 1;
    if (s.partial >= 3U && !ext && inn && dx < 46.0f) front = 1;
    /* 骑到弯外侧也会出现单边加宽。黑线全部移至对侧，及时按当前
       探头修正方向，旧的肩线不能决定下一次转弯。 */
    if (!leaving && !core(run.mask) && !ext && !inn && (run.mask & outer(-side))) {
        bend(-side, 0);
        turn();
        return;
    }
    recordScan(inn, ext, front, dx);
    /* 单边横线也可能是入口的前半段。保留短距离观察，若同侧再分叉，
       交给分支筛选。只有前方仍然只有一条线才登记弱十字。 */
    if (s.pendingCross && dx > 121.0f && s.frontFrames >= 4U &&
        run.distance - s.lastWing > 18.0f) {
        if (s.phaseStart >= 65.0f) run.crosses = inc(run.crosses);
        rejoin();
        return;
    }
    if (!front) resolveMissingFront(ext, dx);
    else traceBranch(inn, ext, leaving, dx);
}

static void follow(void);

/* 直行时中心线整体中断才允许过断路。弯道侧向扫白由 turn 接管。 */
static void bridge(void)
{
    uint8_t live = run.mask != 0 && !bar(run.mask);
    s.stable = live ? inc(s.stable) : 0U;
    if (s.stable >= 2U) {
        /* 短暂掉帧不能盖住紧接着出现的真实岔口。 */
        if (travel() < 13.0f) { phase(PH_FOLLOW); follow(); return; }
        if (travel() > 40.0f) run.gaps = inc(run.gaps);
        rejoin();
        return;
    }
    if (travel() > cfg.tune.gap || age() > 2350U || fabsf(run.yaw - s.whiteYaw) > 0.38f) {
        fail(LOST);
        return;
    }
    command(smaller(straightSpeed(), 205.0f), hold(s.whiteYaw));
}

/* 整条横线上若最外一路漏黑，先看四路宽度，再看窄线。
   从斜边逐渐合拢的宽线不能作为候选，避免在环岛处提前停车。 */
static int partialStripe(uint8_t b)
{
    if (run.inRing || (run.phase != PH_FOLLOW && run.phase != PH_SCAN) ||
        (run.phase == PH_SCAN && travel() > 48.0f)) {
        s.partial = s.clean = 0U;
        return 0;
    }
    if (b == 15U || b == 30U) {
        if (!s.partial) {
            if (run.phase == PH_SCAN && travel() > 9.0f) return 0;
            s.partialAt = run.distance;
            s.partialMs = run.elapsed;
        }
        s.partial = inc(s.partial);
        s.clean = 0U;
    } else if (s.partial && run.distance - s.partialAt < 53.0f &&
               run.elapsed - s.partialMs < 400U) {
        s.clean = b && !(b & 17U) ? inc(s.clean) : 0U;
        /* 单侧探头失效时，横线离开后中心可能偏在内侧。先复核前方
           确有连续线，再由计圈模块核对起点位置、航向和相邻十字。 */
        if (s.clean >= 8U && run.distance - s.lastWing > 11.5f) {
            /* 同侧外路亮很长的一段通常是斜边合流。 */
            int good = s.partial >= 4U && run.distance - s.partialAt >= 5.5f &&
                       s.lastWing - s.partialAt <= 30.0f;
            s.partial = s.clean = 0U;
            return good && Lap_Approaching();
        }
    } else s.partial = s.clean = 0U;
    return 0;
}

static void transverse(void)
{
    uint8_t b = run.mask;
    if (s.wide >= 2U && !s.consumed) s.barSeen = 1U;

    /* 斜着压到直角内侧也可能短暂出现 11111。若一侧连续退到外探头
       随后全白，转入相应的直角找线。通常等到回到窄线才记横线。
       已到发车处时，完整横线稳定四拍后即可提前确认，避免因出线抖动错过停车。 */
    if ((b & 17U) == 1U || (b & 17U) == 16U) {
        int8_t side = (b & 1U) ? 1 : -1;
        s.shoulder = s.side == side ? inc(s.shoulder) : 1;
        s.side = side;
        s.recentWing = run.distance;
    } else if (bar(b)) s.shoulder = 0;
    if (!b && s.shoulder >= 3U && travel() < 1.05f * cfg.lead &&
        run.distance - s.recentWing < 26.0f && run.distance - s.lastBlack > 9.0f) {
        bend(s.side, 1);
        turn();
        return;
    }
    /* 交叉线后缘单侧亮得较久，也不跟随横向支路。等前方窄线连续
       回到中间三路，才交还纠偏，防止小方框被横穿。 */
    if (b && ((!(b & 17U) && (core(b) || b == 2U || b == 8U)) ||
              (travel() > 26.0f && !bar(b) && (b & 14U)) ||
              (travel() > 36.0f && (b == 1U || b == 16U)))) s.stable = inc(s.stable);
    else s.stable = 0;
    if ((s.stable >= 4U && travel() > 15.0f) ||
        (!s.consumed && s.wide >= 4U && travel() > 2.0f && Lap_Approaching())) {
        if (s.barSeen) {
            uint8_t marker = Lap_Mark(&run, s.phaseStart);
            if (marker == 2U) {
                run.laps = inc(run.laps);
                if (cfg.tune.laps && run.laps >= cfg.tune.laps) {
                    run.stripeTime = s.since;
                    s.coastTo = s.phaseStart + cfg.lead + 26.0f;
                    phase(PH_ROLL);
                    command(smaller(152.0f, bendSpeed()), hold(s.approachYaw));
                    return;
                }
            } else if (!marker && !run.inRing) run.crosses = inc(run.crosses);
        }
        s.consumed = 1U;
        s.barSeen = 0U;
        if (s.stable >= 4U) { s.leftHits = s.rightHits = 0U; rejoin(); return; }
    }
    if (travel() > 78.0f || age() > 980U) { fail(run.mask ? BLACK : LOST); return; }
    command(bendSpeed(), hold(s.approachYaw));
}

static void follow(void)
{
    uint8_t b = run.mask;
    if (!b) {
        /* 车头向线内纠偏时，内侧单路与中心之间可能有短白隙。
           短距保持小幅纠偏，不把内侧信号直接升级为直角转向。 */
        if (s.innerHold >= 3U && run.distance - s.lastBlack < 18.0f &&
            run.elapsed - s.whiteMs < 130U) {
            int side = s.lastLine == 2U ? 1 : -1;
            command(bendSpeed(), 0.53f * side - 0.16f * run.yawRate);
            return;
        }
        if (run.distance - s.lastEdge < 24.0f && s.edgeSide) {
            bend(s.edgeSide, 0);
            turn();
        } else {
            s.whiteYaw = run.yaw;
            phase(PH_BRIDGE);
            command(smaller(straightSpeed(), 205.0f), hold(s.whiteYaw));
        }
        return;
    }
    if (b & 17U) {
        int side = (b & 1U) ? 1 : -1;
        if (run.distance >= s.rearm && (core(b) || (b & inner(-side)) ||
            ((!run.inRing || (run.ringTurn > 242.0f && side != s.ringSide)) &&
             run.distance - s.lastCenter <= 7.0f))) {
            startScan(side);
            scan();
        } else if (!core(b)) {
            bend(side, 0);
            turn();
        } else cruise();
        return;
    }
    cruise();
}

Result Pilot_Tick(const Frame *f)
{
    float before;
    uint32_t dt;
    Result valid;
    if (run.result != RUN) return run.result;
    if (f->stop) { Pilot_Stop(USER_STOP, f->ms); return run.result; }
    dt = f->ms - run.lastTime;
    if (!dt) return run.result;
    run.lastTime = f->ms;
    run.elapsed = f->ms - run.start;
    if (dt > LOOP_TIMEOUT_MS) { fail(TIMING); return run.result; }
    if (run.elapsed >= MAX_RUN_MS) { fail(TIME_LIMIT); return run.result; }
    if (dt > run.maxStep) run.maxStep = (uint16_t)dt;
    s.dt = dt * 0.001f;
    before = run.distance;
    valid = Drive_Sense(f, &run, &cfg, s.dt);
    if (valid != RUN) { fail(valid); return run.result; }
    Lap_Move(&run, run.distance - before);
    run.mask = f->bits & 31U;
    if (run.mask) {
        s.innerHold = run.mask == 2U || run.mask == 8U ?
                      (run.mask == s.lastLine ? inc(s.innerHold) : 1U) : 0U;
        s.lastLine = run.mask;
        s.lastBlack = run.distance;
        s.whiteMs = run.elapsed;
    }
    if (!run.mask && run.elapsed - s.whiteMs > (Drive_Tracking() ? 2300U : 140U)) {
        fail(LOST);
        return run.result;
    }
    if (across(run.mask)) {
        if (!s.wide) { s.blackAt = run.distance; s.blackMs = run.elapsed; }
        s.wide = inc(s.wide);
        if (run.distance - s.blackAt > 66.0f || run.elapsed - s.blackMs > 680U) {
            fail(BLACK);
            return run.result;
        }
        /* 回接点时两条斜线与主线重叠，可能瞬间全黑。
           先前已在对侧见到汇入边才能选出口，入口和环内不记横线。 */
        if (s.wide >= 2U && run.phase == PH_SCAN && run.inRing &&
            s.side == -s.ringSide && run.ringTurn > 240.0f &&
            s.wingFrames >= 6U && travel() > 22.0f) {
            chooseFork(1);
        } else if ((s.wide >= 2U || !Drive_Tracking()) && run.phase != PH_BAR &&
            run.phase != PH_ROLL && run.phase != PH_FORK) {
            s.consumed = s.barSeen = s.shoulder = 0U;
            if (run.phase != PH_SCAN) s.approachYaw = run.yaw;
            phase(PH_BAR);
        }
    } else if (!(s.wide == 1U && run.elapsed - s.blackMs < 27U &&
                 run.distance - s.blackAt < 5.0f && run.mask)) s.wide = 0;
    if (partialStripe(run.mask)) {
        s.consumed = 0U;
        s.barSeen = 1U;
        s.shoulder = 0U;
        s.approachYaw = run.yaw;
        phase(PH_BAR);
        s.phaseStart = s.partialAt;
        s.since = s.partialMs;
    }
    if (run.inRing) {
        run.ringTurn = (run.yaw - s.ringYaw) * RAD_TO_DEG * s.ringSide;
        s.gyroSweep += run.imuStep * RAD_TO_DEG * s.ringSide;
    }
    if (run.inRing && (run.ringTurn > (run.gyroGood ? 447.0f : 510.0f) || run.ringTurn < -55.0f)) {
        fail(RING_FAIL);
        return run.result;
    }
    if (!Drive_Tracking()) {
        /* 原测速版已经验证过的同向起步，先辨认两个编码器的正负号。
           全白起步不给 PWM，横线用较低的起步脉宽。 */
        int16_t start = !run.mask ? 0 : bar(run.mask) ? 205 : 280;
        Drive_ObserveStart(start, start);
        if (!start) { run.leftPwm = run.rightPwm = 0; return run.result; }
    }
    switch (run.phase) {
    case PH_FOLLOW: follow(); break;
    case PH_SCAN: scan(); break;
    case PH_CORNER: turn(); break;
    case PH_FORK: fork(); break;
    case PH_BRIDGE: bridge(); break;
    case PH_BAR: transverse(); break;
    case PH_ROLL:
        if (run.distance - s.lastBlack > 32.0f) fail(LOST);
        else if (run.distance >= s.coastTo)
            Pilot_Stop(DONE, run.lastTime);
        else if (age() > 1100U) fail(LOST);
        else if (!bar(run.mask) && run.mask) {
            float e = filtered(position(run.mask));
            command(smaller(152.0f, bendSpeed()), clip(e * 0.08f, -0.95f, 0.95f));
        } else command(smaller(152.0f, bendSpeed()), hold(s.approachYaw));
        break;
    default: fail(BAD_SETUP); break;
    }
    return run.result;
}
