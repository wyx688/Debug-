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
    float partialAt;
    float edgeOff, innerOff, steerAt, ringYaw, cornerYaw, curvature;
    uint32_t partialMs, since, whiteMs, blackMs, settle;
    int8_t side, ringSide, edgeSide;
    uint8_t leftHits, rightHits, partial, clean, consumed;
    uint8_t quiet, stable, wide, haveSplit, centerOnly;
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
    if (!b || run.phase == PH_FORK || run.inRing ||
        (run.phase == PH_CORNER && (travel() > 30.0f || fabsf(run.yaw - s.cornerYaw) > 0.21f))) {
        s.leftHits = s.rightHits = 0U;
        return wide;
    }
    if (run.distance - s.leftAt > 14.0f) s.leftHits = 0U;
    if (run.distance - s.rightAt > 14.0f) s.rightHits = 0U;
    if ((b & 24U) == 24U) { s.leftAt = run.distance; s.leftHits = inc(s.leftHits); }
    if ((b & 3U) == 3U) { s.rightAt = run.distance; s.rightHits = inc(s.rightHits); }
    if (s.leftHits >= 2U && s.rightHits >= 2U && (b & 14U) && (b & 17U)) wide = 1;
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
    s.lastEdge = -100.0f;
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
    /* 窄间距探头经过断线边缘时，最末一帧可能只剩一个内探头。
       单帧残影不能把直道断路变成转弯。 */
    s.farFrames = fabsf(p) >= 0.9f * cfg.pitch ? inc(s.farFrames) : 0U;
    if (s.farFrames >= 2U) {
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
    s.whiteFrames = 0U;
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
    int narrow = run.mask && !(run.mask & 17U) && run.mask != 14U;
    /* 偏着进入直角时，可能先只有两个侧探头，晚几拍才出现三连黑和白区。
       在转角初段用这次连续丢线补判，避免一直按缓弯半径向外冲。 */
    if (!run.mask) {
        s.whiteFrames = inc(s.whiteFrames);
        if (!s.sharp && s.whiteFrames >= 3U && progress < 0.54f && travel() < 0.76f * cfg.lead) {
            s.sharp = 1U;
            s.curvature = 1.0f / (0.81f * cfg.lead);
        }
    } else s.whiteFrames = 0U;
    if (narrow && p <= 0.5f * cfg.pitch &&
        (!s.sharp || progress > 0.75f || p < -1.0f))
        s.stable = inc(s.stable);
    else s.stable = 0;
    /* 小转角时多看几帧。车刚过折点的一瞬间也会短暂压中线，
       持续居中则直接恢复，不强迫车身转够某个角度。 */
    if (s.stable >= (progress < 0.27f && p >= -1.0f ? 8U : 3U)) { rejoin(); return; }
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
    s.haveSplit = s.haveOuterOff = s.centerOnly = s.confirmed = 0;
    s.quiet = 0;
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
        run.ringTurn = 0.0f;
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
    if (group && progress > 0.19f && span > 0.64f * cfg.lead) {
        float weight = clip((span / cfg.lead - 0.64f) * 2.2f, 0.0f, 1.0f);
        fine = weight * clip(pos * 0.010f, -0.215f, 0.215f);
    }
    rate = clip(9.0f * (left + fine) - 0.22f * run.yawRate * s.ringSide,
                -0.65f, limit);
    if (narrow && progress > 0.30f && span > (group == 14U ? 1.48f : 1.13f) * cfg.lead &&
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

static void scan(void)
{
    int side = s.side;
    int inn = (run.mask & inner(side)) != 0;
    int ext = (run.mask & outer(side)) != 0;
    int main = core(run.mask) || (run.mask & inner(-side));
    int leaving = run.inRing && side == -s.ringSide && run.ringTurn > 218.0f;
    float dx = travel();
    if (age() > 1450U || dx > 11.5f * cfg.pitch) {
        if (run.mask && !ext) rejoin();
        else fail(RING_FAIL);
        return;
    }
    /* 分支靠拢期间，主线可能从中探头移到同侧内探头。仅在已经
       观察到成段的汇合证据后保留原航向，不把这次换位当直角。 */
    if (s.confirmed && inn && dx < 11.0f * cfg.pitch) main = 1;
    /* 骑到弯外侧也会出现单边加宽。黑线全部移至对侧，及时按当前
       探头修正方向，旧的肩线不能决定下一次转弯。 */
    if (!leaving && !core(run.mask) && !ext && !inn && (run.mask & outer(-side))) {
        bend(-side, 0);
        turn();
        return;
    }
    if (!main) s.stable = 0U;
    if (!main && !run.mask && s.confirmed) {
        /* 已确认来线汇入，白底不能作为入环信号。只允许短距等回线。 */
        if (run.distance - s.lastBlack > smaller(0.70f * cfg.lead, cfg.tune.gap))
            fail(LOST);
        else command(ringSpeed(), hold(s.approachYaw));
        return;
    }
    if (!main) {
        s.quiet = inc(s.quiet);
        if (s.quiet < (s.confirmed || (s.haveSplit && dx < 1.10f * cfg.pitch) ? 7U : 2U)) {
            command(bendSpeed(), hold(s.approachYaw)); return;
        }
        /* 主线在肩线后立即中断，且没有斜边并入过程，这才是实弯。 */
        bend(side, dx < 2.5f * cfg.pitch && (dx >= 0.86f * cfg.pitch || !run.mask));
        turn();
        return;
    }
    s.quiet = 0;
    /* 分岔前的斜线在探头下连续经过一段距离，短毛刺不算斜线。
       前进量由编码器测量，不依赖发车后的总路程。 */
    if (ext && !inn) s.haveSplit = 1U;
    if (!ext && !s.haveOuterOff) { s.edgeOff = run.distance; s.haveOuterOff = 1U; }
    if (ext && !s.confirmed && s.haveOuterOff && run.distance - s.edgeOff < 0.45f * cfg.pitch)
        s.haveOuterOff = s.centerOnly = 0U;
    if (s.haveOuterOff && s.edgeOff - s.phaseStart < 0.62f * cfg.pitch &&
        run.distance - s.edgeOff >= 4.0f && !ext && !inn) {
        phase(PH_FOLLOW);
        cruise();
        return;
    }
    if (dx >= 2.12f * cfg.pitch && s.haveOuterOff &&
        run.distance - s.edgeOff >= 0.45f * cfg.pitch &&
        s.edgeOff - s.phaseStart >= 0.90f * cfg.pitch)
        s.confirmed = 1U;
    if (s.haveOuterOff && !ext && !inn) {
        if (!s.centerOnly) s.innerOff = run.distance;
        if (run.distance - s.edgeOff > 5.0f) s.centerOnly = 1U;
    }
    if (s.confirmed && (!run.inRing || leaving)) {
        /* 入环必须再次看见同侧外探头，只有中心和内探头时继续等。
           离开环岛则找另一侧分出的主线。内探头没有白隙时，留更大间隔。 */
        int newEdge = (run.mask & (inner(s.ringSide) | outer(s.ringSide))) != 0;
        int opened = s.centerOnly && run.distance - s.innerOff > 2.0f;
        int depart = leaving ? (newEdge && !ext) : ext;
        float clearance = (opened ? 0.85f : 1.45f) * cfg.pitch;
        if (depart && run.distance - s.edgeOff > clearance)
            s.stable = inc(s.stable);
        else s.stable = 0U;
        if (s.stable >= 3U) {
            chooseFork(leaving);
            fork();
            return;
        }
    }
    if (!s.confirmed && s.haveOuterOff && !ext && run.distance - s.edgeOff > 1.50f * cfg.pitch &&
        (!s.haveSplit && s.edgeOff - s.phaseStart < 1.40f * cfg.pitch)) {
        rejoin();
        return;
    }
    command(ringSpeed(), hold(s.approachYaw));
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
    } else if (s.partial && run.distance - s.partialAt < 42.0f &&
               run.elapsed - s.partialMs < 400U) {
        s.clean = b && !(b & 17U) ? inc(s.clean) : 0U;
        if (s.clean >= 3U) {
            int good = s.partial >= 4U && run.distance - s.partialAt >= 5.5f;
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
    if (b == 1U || b == 3U || b == 16U || b == 24U) {
        int8_t side = (b & 1U) ? 1 : -1;
        s.shoulder = s.side == side ? inc(s.shoulder) : 1;
        s.side = side;
    } else if (b) s.shoulder = 0;
    if (!b && s.shoulder >= 3U && travel() < 0.80f * cfg.lead) {
        bend(s.side, 1);
        turn();
        return;
    }
    if (!bar(b) && b && (!(b & 17U) || travel() > 31.0f)) s.stable = inc(s.stable);
    else s.stable = 0;
    if ((s.stable >= 3U && travel() > 14.0f) ||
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
            } else if (!marker) run.crosses = inc(run.crosses);
        }
        s.consumed = 1U;
        s.barSeen = 0U;
        if (s.stable >= 3U) { rejoin(); return; }
    }
    if (travel() > 78.0f || age() > 980U) { fail(run.mask ? BLACK : LOST); return; }
    command(bendSpeed(), hold(s.approachYaw));
}

static void follow(void)
{
    uint8_t b = run.mask;
    if (!b) {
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
        if (run.distance >= s.rearm && (core(b) || (b & inner(-side)))) {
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
    if (run.mask) { s.lastBlack = run.distance; s.whiteMs = run.elapsed; }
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
        if ((s.wide >= 2U || !Drive_Tracking()) && run.phase != PH_BAR &&
            run.phase != PH_ROLL && run.phase != PH_FORK) {
            s.consumed = s.barSeen = s.shoulder = 0U;
            s.approachYaw = run.yaw;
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
    if (run.inRing) run.ringTurn = (run.yaw - s.ringYaw) * RAD_TO_DEG * s.ringSide;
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
