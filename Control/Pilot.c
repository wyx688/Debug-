#include "Pilot.h"
#include "Drive.h"
#include "Lap.h"
#include <math.h>
#include <string.h>

/* 前五路看延伸、分叉与横线，后四路跟线，两轮增量和陀螺角速度确认转向。
 * 前排 16,8,4,2,1，后排 8,4,2,1，均从左外到右外。朝右为正，单位 mm、s、rad。
 * 顺序为 observeRear 读取跟线组，trackingError 融合横差和偏角，nextShoulder 复核折弯，
 * rearBranch / scanTracks 识别分流，fork 选线，nearExit / rearExit 检查回接。
 * 环内只按当前边循迹，不用地图编号、总里程或固定计时选方向。 */
static Report run;
static Setup cfg;
static struct {
    float dt, lastBlack, lastEdge, previousError, slope, leftAt, rightAt;
    float phaseStart, approachYaw, rearm, whiteYaw, blackAt, coastTo;
    float partialAt, lastWing, missingAt, recentWing, lastCenter, departAt;
    float edgeOff, innerOff, steerAt, ringYaw, cornerYaw, curvature;
    float turnEnd, ringExitAt, gyroSweep, arcTarget, tailAt, splitAt;
    float turnBoost, exitSpeed, edgeStart;
    float integral, measuredOffset;
    float brakeFrom, brakeLag, brakeLead;   /* 折弯入口速度 mm/s 和减速距离折算的等效时间 s */
    uint8_t hasOffset;
    float steerStart, steerLast, recoverUntil;
    int8_t steerSign;
    uint8_t catchLine, lateCorner;
    /* 分开的主线与斜边、合拢后的窄线、再次分开，按实测位移确认。 */
    float twinAt, twinLast, mergedAt, divergeAt;
    uint8_t twinHits, twinReady, merged, diverging;
    float joinedAt, unwindAt;
    uint8_t checkingEntry, unwinding;
    float pairAt, pairLast, pairYaw, narrowAt, splitAgain;
    int8_t pairSide;
    uint8_t pairHits, narrowSeen, pairSplit;
    float meanYaw, straightMm, lastCruise, whiteLimit, lastOuter, firstReturn;
    float feed, load, lastRate, splitUntil, overlapAt;
    float straightAt, straightYaw, wingAt, axisYaw, outerBefore;
    uint8_t straightReady, testingWing;
    uint32_t partialMs, since, whiteMs, blackMs, settle, returnMs, innerMs;
    uint8_t linedUp, bridgeStraight, afterGap, arcFrames, checkBranch;
    int8_t side, ringSide, edgeSide, tailSide, splitSide;
    uint8_t leftHits, rightHits, partial, clean, consumed;
    uint8_t quiet, stable, wide, splitFrames, centerOnly;
    uint8_t frontFrames, wingFrames, broadFrames, earlyNarrow, innerPair, abrupt;
    uint8_t pendingCross, lastLine, pastCenter, innerHold;
    uint8_t innerTrail, tailFrames;
    uint8_t confirmed, haveOuterOff, sharp, whiteFrames, barSeen, shoulder, farFrames;
} s;

/* 后排内点距中心仅 4 mm，外点距中心 30 mm。只在窄线时估计车身偏差。
 * 斜边或横线覆盖外点和内点时只存事件，禁止用两束线的平均位置纠偏。 */
static struct {
    uint8_t bits, inner, stable, seen;
    int8_t shoulder;
    uint8_t hits, split;        /* 入口和出口分时复用，选中分支时清零 */
    uint8_t cue;                /* 前排同侧肩线，1 为三连黑，2 为四连黑 */
    uint8_t rearCross, approachStraight, wingGap;
    uint32_t changed;
    float nearMm, lastGood, firstAt, lastAt, splitAt, heading;
} row;

static float clip(float x, float a, float b) { return x < a ? a : (x > b ? b : x); }
static float smaller(float a, float b) { return a < b ? a : b; }
static float larger(float a, float b) { return a > b ? a : b; }
static uint8_t inc(uint8_t n) { return n < 255U ? (uint8_t)(n + 1U) : n; }
static float travel(void) { return run.distance - s.phaseStart; }
static uint32_t age(void) { return run.elapsed - s.since; }
/* MPU 数据异常时采用独立的 380 mm/s 限速，恢复后仍受加速斜率限制。 */
static int faster(void) { return cfg.tune.cruise >= BOOST_MIN_MM_S && run.gyroGood; }
static int sprint(void) { return cfg.tune.cruise >= SPRINT_MIN_MM_S && run.gyroGood; }
static float straightSpeed(void) { return run.gyroGood ? cfg.tune.cruise : smaller(cfg.tune.cruise, STEADY_CRUISE_MM_S); }
/* 自定义弯速用于连贯圆弧。折角和接点另设上限，减速响应慢时收紧。 */
static float bendSpeed(void)
{
    float limit = run.gyroGood ? 281.0f : STEADY_BEND_MM_S;
    if (run.gyroGood && s.brakeLag > 0.058f) limit = 244.0f;
    return smaller(cfg.tune.bend, smaller(limit, straightSpeed()));
}
static float ringSpeed(void)
{
    float join = cfg.tune.custom && sprint() ? 185.0f : cfg.tune.ring;
    return smaller(join, run.gyroGood ? bendSpeed() : STEADY_RING_MM_S);
}
static int core(uint8_t b) { return (b & 4U) != 0; }
static int bar(uint8_t b)
{
    /* 两个最外探头均压线，中间三路允许任意一路短暂漏读。 */
    return b == 31U || b == 27U || b == 29U || b == 23U;
}
static uint8_t outer(int side) { return side > 0 ? 1U : 16U; }
static uint8_t inner(int side) { return side > 0 ? 2U : 8U; }

/* 右偏为正。0110 对中，0100 黑线在左，0010 黑线在右。
 * 0000 也可能落在 26 mm 间隙内，不能判丢线。外点单独触发不可直接判弯。 */
static void observeRear(const Frame *f)
{
    uint8_t b = f->rear & 15U;
    if (row.bits != b) row.changed = run.elapsed;
    row.bits = b;
    row.inner = (uint8_t)(b && !(b & 9U));
    row.stable = row.inner ? inc(row.stable) : 0U;
    row.nearMm = f->rearQ8 * (1.0f / 256.0f);
    if (row.stable >= 2U) {
        row.lastGood = run.distance;
        row.seen = 1U;
    }
}

static int approachSplit(void)
{
    return run.phase == PH_SCAN && !run.inRing && s.twinReady &&
           travel() < 11.6f * cfg.pitch;
}

/* 斜着压横线时可能先后读到 11100、01110、00111。只在同一小段
   位移内把连续两拍的左、右肩线合并，不把单边扩宽当成横线。 */
static int across(uint8_t b)
{
    int wide = bar(b);
    /* 偏着进岔口时，主线可能在对侧内探头。已见两束线后，不把
       它们先后扫过的左右肩拼成一条十字。完整横线另按宽度复核。 */
    if (!wide && approachSplit()) {
        s.leftHits = s.rightHits = 0U;
        return 0;
    }
    /* 汇合后再次分流时，两束黑线可能同时落到两端，中间留白。
       已观察到长斜边和中间的收窄时，继续选支，不把两条线合成十字。 */
    if (faster() && run.phase == PH_SCAN && !run.inRing && s.confirmed &&
        s.haveOuterOff && travel() > 4.6f * cfg.pitch && (b & 17U) == 17U &&
        s.wingFrames >= 7U && run.distance - s.edgeOff > 1.7f * cfg.pitch) {
        if (s.overlapAt == 0.0f) s.overlapAt = run.distance;
        if (!core(b) || (s.splitFrames >= 2U && run.distance - s.overlapAt < 4.5f)) {
            s.leftHits = s.rightHits = 0U;
            return 0;
        }
    } else s.overlapAt = 0.0f;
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
    s.integral = 0.0f;
    Drive_Reset();
}

static void fail(Result why) { Pilot_Stop(why, run.lastTime); }

static void clearError(void)
{
    s.integral = s.previousError = s.slope = run.error = 0.0f;
}

static void phase(Phase next)
{
    run.phase = next;
    s.phaseStart = run.distance;
    s.since = run.elapsed;
    s.stable = 0;
    s.linedUp = 0U;
    s.straightReady = s.testingWing = 0U;
    s.load = s.lastRate = s.feed = s.exitSpeed = 0.0f;
    s.steerSign = 0;
    s.catchLine = 0U;
    s.recoverUntil = 0.0f;
    clearError();
}

Result Pilot_Start(const Setup *settings, uint32_t now, uint8_t bits)
{
    memset(&run, 0, sizeof(run));
    memset(&s, 0, sizeof(s));
    memset(&row, 0, sizeof(row));
    Drive_Reset();
    if (!settings) return run.result = BAD_SETUP;
    cfg = *settings;
    if (!(cfg.lead >= 35.0f && cfg.lead <= 125.0f && cfg.pitch >= 6.0f &&
          cfg.pitch <= 22.0f && cfg.track >= 80.0f && cfg.track <= 225.0f &&
          cfg.mmTick >= 0.08f && cfg.mmTick <= 0.95f &&
          cfg.tune.cruise >= 140 && cfg.tune.cruise <= CRUISE_MAX &&
          cfg.tune.bend >= 100 && cfg.tune.bend <= BEND_MAX &&
          cfg.tune.pwm >= DUTY_MIN && cfg.tune.pwm <= DUTY_MAX &&
          cfg.tune.ring >= 100 && cfg.tune.ring <= 200 && cfg.tune.delay <= 24 &&
          cfg.tune.gain >= 60 && cfg.tune.gain <= 150 && cfg.tune.damping <= 180 &&
          cfg.tune.gap <= 220 && cfg.tune.laps <= 2)) return run.result = BAD_SETUP;
    /* 和菜单保存、上电读取使用相同的自定义参数校验。 */
    if (cfg.tune.custom && !TrackSettings_ValidCustom(&cfg.tune)) return run.result = BAD_SETUP;
    Lap_Reset(&cfg);
    run.start = run.lastTime = now;
    run.mask = bits & 31U;
    s.lastCenter = s.lastEdge = s.lastOuter = -100.0f;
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
    run.error += s.dt / (0.012f + s.dt) * (raw - run.error);
    s.slope += s.dt / (0.035f + s.dt) *
               ((run.error - s.previousError) / s.dt - s.slope);
    s.previousError = run.error;
    return run.error;
}

/* 窄线巡线 PID。P、D 以原速度相关系数为 100%，I 为有界慢补偿。
 * 只在持续同侧轻偏且两轮没有顶到限幅时累加。换边、回中或离开巡线即清除。
 * 保留独立的 MPU 角速度阻尼与底层双轮 PI。 */
static float linePid(float p, float d, float error)
{
    float result = p * (0.01f * cfg.tune.gain);
    if (!cfg.tune.custom) return result + d;
    result += d * (0.01f * cfg.tune.kd);
    if (!cfg.tune.ki || !run.gyroGood || run.inRing || run.phase != PH_FOLLOW ||
        s.settle > run.elapsed || s.afterGap || s.checkingEntry ||
        run.distance < s.recoverUntil || fabsf(error) > cfg.pitch ||
        (row.bits != 2U && row.bits != 4U) || row.nearMm * error <= 0.0f) {
        s.integral = 0.0f;
    } else if (s.integral * error < 0.0f) {
        s.integral = 0.0f;
    } else if (run.elapsed - row.changed >= 32U && fabsf(result) < 1.6f &&
               run.leftPwm < 10 * cfg.tune.pwm && run.rightPwm < 10 * cfg.tune.pwm) {
        s.integral = clip(s.integral + error * s.dt * (0.0015f * cfg.tune.ki), -0.20f, 0.20f);
    }
    return result + s.integral;
}

static void command(float speed, float rate)
{
    float maxRate = faster() ? 5.20f : 4.40f;
    /* 出环窄线不代表车身已回正。各档先保持环速，再按弯速接回巡航。 */
    if (run.phase == PH_FOLLOW && s.ringExitAt > 0.0f) {
        float span = run.distance - s.ringExitAt;
        if (span < 0.50f * cfg.lead) speed = smaller(speed, ringSpeed());
        else if (span < 1.36f * cfg.lead) speed = smaller(speed, bendSpeed());
        else s.ringExitAt = 0.0f;
    }
    if (run.result == RUN) Drive_Output(&run, &cfg, s.dt, speed, clip(rate, -maxRate, maxRate));
}

static float hold(float yaw)
{
    return clip(7.0f * (yaw - run.yaw) - 0.23f * run.yawRate, -1.1f, 1.1f);
}

/* 记录最近一段窄线上的航向。一次内侧探头纠偏不算直角。 */
static void rememberLine(void)
{
    float ds = run.distance - s.lastCruise;
    if (!s.linedUp || ds > 18.0f || ds < 0.0f) {
        s.axisYaw = s.meanYaw = run.yaw;
        s.straightMm = 0.0f;
        s.linedUp = 1U;
    } else {
        s.meanYaw += ds / (0.80f * cfg.lead + ds) * (run.yaw - s.meanYaw);
        s.axisYaw += ds / (1.65f * cfg.lead + ds) * (run.yaw - s.axisYaw);
        if ((run.mask & 17U) || fabsf(run.yaw - s.meanYaw) > 0.108f ||
            fabsf(run.yawRate) > 1.04f)
            s.straightMm = 0.0f;
        else s.straightMm = smaller(s.straightMm + ds, 20.0f * cfg.lead);
    }
    /* 只在中线可靠、角速较小时更新参考。短纠偏不能抹掉刚走过的直道，
       也不能把纠偏峰值记成缺口方向。状态切换时清空。 */
    if (!run.inRing && run.gyroGood && core(run.mask) && !(run.mask & 17U) &&
        s.straightMm >= 0.83f * cfg.lead && fabsf(run.yawRate) < 0.50f &&
        fabsf(run.yaw - s.meanYaw) < 0.067f && fabsf(s.feed) < 0.38f) {
        s.straightAt = run.distance;
        s.straightYaw = s.meanYaw + clip(s.axisYaw - s.meanYaw, -0.045f, 0.045f);
        s.straightReady = 1U;
    }
    s.lastCruise = run.distance;
}

/* 允许内侧纠偏后短暂偏航。有真实肩线或已进入持续弯道时不使用旧方向。 */
static int recentStraight(void)
{
    return s.straightReady && !run.inRing && run.gyroGood &&
        run.distance - s.straightAt < 1.68f * cfg.lead &&
        fabsf(run.yaw - s.straightYaw) < 0.235f && fabsf(run.yawRate) < 2.32f &&
        fabsf(s.feed) < 0.83f;
}

/* 按窄线上的同侧持续距离和换边顺序区分圆弧与直道摆动。
   刚回中时优先消掉旧差速；只有同侧持续一段距离才逐步恢复弧线前馈。 */
static float lineContinuity(int inside, int pair)
{
    int side = 0;
    if (inside || pair) side = (run.mask & 2U) ? 1 : -1;
    if (side) {
        if (side != s.steerSign || run.distance - s.steerLast > 1.44f * cfg.lead) {
            if (s.steerSign && side != s.steerSign &&
                run.distance - s.steerLast < 1.20f * cfg.lead)
                s.recoverUntil = run.distance + 1.60f * cfg.lead;
            s.steerStart = run.distance;
            s.steerSign = (int8_t)side;
        }
        s.steerLast = run.distance;
    }
    if (!s.steerSign || s.feed * s.steerSign <= 0.0f ||
        run.distance - s.steerLast > 1.16f * cfg.lead || run.distance < s.recoverUntil)
        return 0.0f;
    return clip((s.steerLast - s.steerStart - 0.32f * cfg.lead) /
                (0.65f * cfg.lead), 0.0f, 1.0f);
}

/* 窄线内微调不退档。预留前伸距离用于制动，转动明显或接近分流即撤回。
   上限单位 mm/s，制动响应由本次高速折弯中的编码器反馈估计。 */
static float cruiseLimit(int aligned)
{
    float top = straightSpeed();
    float room;
    int agile = s.brakeLag > 0.0f && s.brakeLag < 0.049f;
    if (top <= SPRINT_MIN_MM_S) return top;
    if (!aligned || !s.straightReady) return SPRINT_MIN_MM_S;
    if (s.brakeLag > 0.0f)
        top = smaller(top, clip(0.68f * cfg.lead / s.brakeLag, 760.0f, CRUISE_MAX));
    /* 急弯后按观测到的窄线长度增速。超过约 12 倍前伸才逐渐放开最高档。 */
    room = larger(s.straightMm - 12.0f * cfg.lead, 0.0f);
    top = smaller(top, (agile ? 884.0f : 725.0f) + 0.78f * room);
    room = clip((s.straightMm / cfg.lead - 0.93f) / (agile ? 5.2f : 8.8f), 0.0f, 1.0f);
    return SPRINT_MIN_MM_S + (top - SPRINT_MIN_MM_S) * room;
}

/* 前排中点判延伸，后排闭环跟线。两排之间留出 55 mm 判断车头偏角。
 * 前中点还在，后中点只剩一路时，用小幅车身纠偏。前排逐步向同侧移动，
 * 按两排差值加预瞄量。入弯、回线之前，后排可能仍压在上一条边上。 */
static float trackingError(float front, int center, int pair, int settle, float arc)
{
    float lateral, slope, preview;
    if (!row.inner || !s.hasOffset || (run.mask & 17U)) {
        if ((row.bits == 1U || row.bits == 8U) && row.nearMm * front > 0.0f &&
            !settle && fabsf(front) > cfg.pitch * 0.70f)
            return front + clip(0.15f * (row.nearMm - front), -1.5f, 1.5f);
        return front;
    }
    lateral = row.nearMm;
    slope = (front - lateral) / ROW_GAP_MM;
    if (settle || (s.turnEnd > 0.0f && run.distance - s.turnEnd < ROW_GAP_MM))
        return front;
    if (center) {
        /* 后排轻偏时不能丢掉这一路反馈，也不跟着刚结束的弧线反打。 */
        preview = 24.0f + 25.0f * arc;
    } else if (pair) {
        preview = 36.0f + 15.0f * arc;
    } else {
        preview = 43.0f + 11.0f * arc;
    }
    return lateral + preview * slope;
}

static void cruise(void)
{
    float p = position(run.mask);
    float v, e, mag, w, d, want, limit, ratio, turn;
    int pair = run.mask == 6U || run.mask == 12U;
    int inside = run.mask == 2U || run.mask == 8U;
    int center = run.mask == 4U || run.mask == 14U;
    int settle = run.elapsed < s.settle;
    float dt = s.dt, sweep;
    float continuity = lineContinuity(inside, pair);
    int swinging = run.distance < s.recoverUntil;
    float arc = clip((fabsf(s.feed) - 0.16f) * 2.4f, 0.0f, 1.0f) * continuity;
    int aligned;
    int tracking = row.inner && !settle && !s.afterGap && !(run.mask & 17U);

    /* 同一侧延续的窄线、IMU 转速和车身前进量相互印证，才按连续圆弧处理。 */
    sweep = (!settle && !run.inRing && !s.afterGap && s.ringExitAt <= 0.0f &&
             run.gyroGood && !(run.mask & 17U) && row.inner &&
             travel() > 1.28f * cfg.lead && fabsf(s.feed) < 2.15f) ?
        arc * clip((fabsf(s.feed) - 0.22f) * 2.8f, 0.0f, 1.0f) : 0.0f;
    rememberLine();
    if (center && fabsf(run.yawRate) < 0.38f) s.lastCenter = run.distance;
    s.farFrames = fabsf(p) >= 0.9f * cfg.pitch ? inc(s.farFrames) : 0U;
    if (s.farFrames >= 4U) {
        s.lastEdge = run.distance;
        s.edgeSide = p > 0.0f ? 1 : -1;
    }
    if (s.hasOffset) p = s.measuredOffset;
    if (pair && !tracking) p *= settle ? 0.99f : 0.55f + 0.44f * arc;
    if (inside && swinging) p *= 0.80f;
    p = trackingError(p, center, pair, settle || s.afterGap, arc);
    e = filtered(p);
    mag = fabsf(e) / cfg.pitch;
    s.feed += dt / (0.174f + dt) * (run.yawRate - s.feed);
    turn = clip((fabsf(s.feed) - 0.12f) / 0.42f, 0.0f, 1.0f);
    if (s.feed * e < -0.3f) turn *= 0.22f;

    /* 单个内点退出时先给左右轮反向增减差速。后排居中、前排轻偏同样处理。
       外点、有持续转速、入环、断口回线均不得使用直道增速。 */
    aligned = (tracking || (center && !row.bits && !settle && !s.afterGap &&
               run.distance - row.lastGood < 24.0f)) && (center || pair) && run.gyroGood && !run.inRing &&
              !s.checkingEntry && s.ringExitAt <= 0.0f && mag < 0.50f &&
              fabsf(run.yawRate) < 0.90f && fabsf(s.feed) < 0.42f &&
              fabsf(run.yaw - s.meanYaw) < 0.085f;
    want = larger(clip((mag - 0.35f) * 1.26f, 0.0f, 1.0f),
                  clip((fabsf(s.feed) - 0.28f) / 1.55f, 0.0f, 1.0f));
    if (mag > 0.95f || (run.mask & 17U)) want = 1.0f;
    s.load += dt / ((want > s.load ? 0.034f : 0.096f) + dt) * (want - s.load);
    v = cruiseLimit(aligned);
    if (!aligned) v -= (v - bendSpeed()) * s.load;
    if (settle || mag > 1.08f || fabsf(run.yawRate) > 2.22f) v = bendSpeed();
    if (s.turnEnd > 0.0f && run.distance - s.turnEnd < 0.65f * cfg.lead) {
        v = smaller(v, mag > 0.29f ? 390.0f : 468.0f);
        if (s.exitSpeed > 0.0f && !run.inRing && fabsf(run.yawRate) < 1.85f &&
            !(run.mask & 17U) && mag < 0.99f)
            v = larger(v, smaller(straightSpeed(), s.exitSpeed + (settle ? 0.0f : center ? 105.0f : 44.0f)));
    }
    if (s.afterGap && run.distance < s.rearm + 0.5f * cfg.lead) v = smaller(v, bendSpeed() + 30.0f);
    else s.afterGap = 0U;
    if (sprint() && !aligned && !settle && !(run.mask & 17U) && !s.afterGap &&
        !s.checkingEntry && s.ringExitAt <= 0.0f && mag < 1.06f) {
        float margin = clip((2.2f - fabsf(run.yawRate)) * 0.85f, 0.0f, 1.0f);
        float limitV = center ? 600.0f : (pair ? 564.0f : 450.0f);
        float target = bendSpeed() + (center ? 336.0f : pair ? 230.0f : 157.0f) * margin;
        if (s.turnEnd > 0.0f && run.distance - s.turnEnd < 1.12f * cfg.lead)
            limitV = smaller(limitV, center ? 558.0f : 454.0f);
        v = smaller(larger(v, target), limitV);
    }
    /* 过弧保持角速度连续，实际转速过大时依然让出差速余量。 */
    if (sweep > 0.0f) {
        float pace = cfg.tune.custom && sprint() ?
                     smaller(500.0f, 0.70f * cfg.tune.bend + 204.0f) :
                     bendSpeed() + (sprint() ? 144.0f : 110.0f);
        v += sweep * (smaller(straightSpeed(), pace) - v);
    }
    if (run.inRing) v = smaller(v, run.ringTurn > 282.0f ? 295.0f : (sprint() ? 600.0f : 396.0f));
    if (swinging && !aligned) v = smaller(v, 410.0f);
    /* 前排漏过第一束时，后排仍能提示接近分支。只减速观察，不抢方向。 */
    if (!run.inRing && row.hits >= 2U && row.lastAt - row.firstAt >= 5.0f &&
        run.distance - row.firstAt < ROW_GAP_MM * 1.85f && fabsf(run.yaw - row.heading) < 0.24f)
        v = smaller(v, bendSpeed() + 20.0f);
    if (run.distance - row.lastGood > 2.0f * ROW_GAP_MM)
        v = smaller(v, STEADY_CRUISE_MM_S);

    /* 比例和微分作用于双排横差，MPU 与轮速用于反向抑制车身惯性。
     * 后排只离开一个内点时斜率受限。多帧同向弧线保留角速度前馈。 */
    ratio = clip((mag - 0.10f) / 0.60f, 0.0f, 1.0f);
    d = clip(s.slope * (0.00036f + 0.00014f * arc), -0.18f, 0.18f) * (1.0f - 0.5f * turn);
    w = e * (0.04f + 0.00023f * smaller(v, 720.0f)) * (0.72f + 0.28f * ratio);
    if (e * s.feed > 0.0f) w *= 1.0f + turn * (0.2f - 0.46f * ratio);
    w = linePid(w * (70.0f / cfg.lead), d, e);
    w += clip(0.71f * s.feed * turn * (0.38f + 0.62f * continuity), -1.45f, 1.45f);
    w -= (0.25f - 0.08f * arc) * (0.01f * cfg.tune.damping) * run.yawRate;
    limit = (mag > 0.56f || settle || (run.mask & 17U)) ? 47.0f : 14.0f + 12.0f * arc;
    if (!settle && s.feed * p >= 0.0f && mag < 1.07f && !(run.mask & 17U))
        w += 0.84f * arc * (s.lastRate - w);
    /* 圆弧上的切向角速度约为 2v·y/L²。把远排的曲率预瞄与陀螺融合，
       后排仅剩一个内点时修正横差。前中点一闪不立刻撤掉整个转向。 */
    if (sweep > 0.0f) {
        float yaw = clip((2.0f * v * e) / (cfg.lead * cfg.lead), -2.25f, 2.25f);
        float keep = 0.51f * yaw + 0.53f * s.feed + 0.041f * row.nearMm -
                     0.25f * (run.yawRate - s.feed);
        keep = s.lastRate + dt / (dt + 0.012f) * (keep - s.lastRate);
        w += sweep * (keep - w);
    }
    /* 中点已退出且只剩一侧内点，位置已越过轻微纠偏范围。
       大惯量时提前建立差速，后排仍压线才允许，短闪仍由原滤波处理。 */
    if (inside && tracking && run.speed > 725.0f && s.innerHold >= 2U) {
        w += clip(0.11f * p, -1.25f, 1.25f);
        limit = 86.0f;
    }
    if (aligned && pair) {
        /* 远排仍压中线、近排没有外点时不把一次轻偏打成连续摆动。 */
        float cap = row.bits == 6U ? 0.27f : 0.43f;
        w = clip(w, -cap, cap);
    }
    if (center && continuity < 0.32f && row.inner && !settle && !run.inRing) {
        /* 内点卡在黑线边缘时，一点离线只轻推。车身已在回正，先消除惯性。 */
        w -= 0.23f * run.yawRate;
        if (fabsf(p) < 3.2f && fabsf(s.lastRate) < 0.24f)
            w = clip(w, -0.21f, 0.21f);
    }
    if (center && continuity < 0.32f) {
        float wheel = (run.leftSpeed - run.rightSpeed) / cfg.track;
        if (fabsf(run.yawRate) > 0.40f || fabsf(s.lastRate) > 0.26f)
            s.catchLine = 1U;
        if (s.catchLine) {
            s.feed *= 0.025f / (0.025f + dt);
            w = clip(0.049f * p - 0.21f * wheel - 0.15f * run.yawRate, -1.00f, 1.00f);
            limit = 54.0f;
            if (fabsf(run.yawRate) < 0.24f && fabsf(s.lastRate) < 0.16f) s.catchLine = 0U;
        }
    } else s.catchLine = 0U;
    if (swinging || settle) {
        if (p * run.yawRate > 0.0f && fabsf(run.yawRate) > 1.1f)
            w -= 0.27f * run.yawRate;
        limit = larger(limit, 30.0f);
    }
    if (!settle && !run.inRing && mag < 0.56f && arc < 0.35f &&
        (s.lastRate * w < 0.0f || fabsf(w) < fabsf(s.lastRate))) limit = larger(limit, 23.0f);
    s.lastRate = clip(s.lastRate + clip(w - s.lastRate, -limit * dt, limit * dt), -3.0f, 3.0f);
    command(v, s.lastRate);
}

/* 已经回到窄线才解除找线。短距离内抑制重复识别刚才的肩线。 */
static void rejoin(void)
{
    float angle = (run.yaw - s.cornerYaw) * s.side;
    int quickExit = run.phase == PH_CORNER && s.sharp && faster() &&
        !run.inRing && s.ringExitAt <= 0.0f && core(run.mask) && !(run.mask & 17U) &&
        angle > 1.04f && angle < 1.78f && fabsf(run.yawRate) < 1.40f;
    int arc = faster() && !run.inRing && run.phase == PH_CORNER && !s.sharp &&
        run.mask == (4U | inner(s.side)) && run.yawRate * s.side > 0.48f;
    if (run.phase == PH_CORNER || run.phase == PH_FORK) s.turnEnd = run.distance;
    phase(PH_FOLLOW);
    s.rearm = run.distance + 0.45f * cfg.lead;
    s.exitSpeed = quickExit ? clip(run.aimV, bendSpeed(), 282.0f) : 0.0f;
    s.settle = run.elapsed + (quickExit ? 24U : (faster() ? 48U : 155U));
    if (quickExit) {
        /* 内侧两路一同扫到出口时，保留这部分偏差和剩余转向，
           防止切回巡线的第一帧把原方向清掉，随后又补打一把。 */
        float p = position(run.mask);
        s.previousError = run.error = 0.86f * p;
        if (p * s.side > 0.0f)
            s.lastRate = s.side * clip(5.4f * (1.57f - angle) - 0.20f * s.side * run.yawRate, 0.0f, 1.4f);
    }
    s.farFrames = 0U;
    s.lastEdge = run.distance - 55.0f;
    if (arc) {
        s.feed = s.lastRate = clip(run.yawRate, -1.5f, 1.5f);
        s.load = 0.75f;
        s.previousError = run.error = 0.45f * cfg.pitch * s.side;
    }
    cruise();
}

static void bend(int side, int sharp)
{
    /* 偏线接近斜边时可能先只有内外两路。若刚开始纠偏就看见中路
       回来且侧边仍在，重新按岔口观察，不直接继续拐走。 */
    s.checkBranch = (uint8_t)(faster() && run.phase == PH_FOLLOW &&
        (!run.inRing || (run.ringTurn > 284.0f && s.gyroSweep > 294.0f &&
          s.gyroSweep < 376.0f && side == -s.ringSide)) &&
        run.distance >= s.rearm && !sharp && (!s.linedUp || fabsf(run.yaw - s.meanYaw) < 0.10f));
    /* 高速入弧也采集制动反馈。低速时只在折角白区统计，避免把
       普通巡线速度当成刹车慢。环内不更新直道估计。 */
    s.brakeFrom = run.gyroGood && !run.inRing &&
                  (run.speed > 695.0f || (sharp && !run.mask && run.speed > 440.0f)) ?
                  run.speed : 0.0f;
    /* 入弧时从中点移到外路的过程中可能已制动。计入这段实测位移，
       限在一侧两探头间距内，避免把上一次弯的行程带入。 */
    s.brakeLead = !sharp && s.straightReady && s.brakeFrom > 0.0f ?
                  clip(run.distance - s.straightAt, 0.0f, cfg.pitch) : 0.0f;
    s.side = (int8_t)side;
    s.sharp = (uint8_t)sharp;
    s.lateCorner = 0U;
    s.turnBoost = clip((1.8f * bendSpeed() - run.speed) / 150.0f, 0.0f, 1.0f);
    s.cornerYaw = run.yaw;
    /* 直角处探头已经掠过横向线束。用最近的实际位移估计轮轴可用的转弯半径。 */
    s.arcTarget = cfg.lead * 0.68f;
    if (sharp && run.phase == PH_SCAN) {
        float room = cfg.lead + 5.0f - travel();
        /* 若先在纠偏，等到中路回来才开始观察，扫描里程可能偏短。
           以末次见黑后的前移量复核剩余空间，给转速建立预留一个探头间距。 */
        if (!run.inRing && !run.mask)
            room = smaller(room, cfg.lead - cfg.pitch - (run.distance - s.lastBlack));
        s.arcTarget = clip(room, 0.48f * cfg.lead, 0.73f * cfg.lead);
    }
    s.pastCenter = s.whiteFrames = s.arcFrames = 0U;
    s.curvature = sharp ? 1.0f / (0.81f * cfg.lead) : 1.0f / (1.34f * cfg.lead);
    run.bends = inc(run.bends);
    phase(PH_CORNER);
}

/* 连续直角很近时，下一条肩线会在上一弯的回正阶段扫过。
 * 测同侧连续黑带的长度，不把前排一拍外点或后排单独出线当成直角。
 * 若前方随即全白，且后排刚才还压着来线，就在原防重入期内也允许转向。 */
static void nextShoulder(uint8_t b)
{
    int side;
    float length;
    if (run.inRing || s.wide || (run.phase != PH_CORNER && run.phase != PH_FOLLOW)) {
        s.tailFrames = 0U;
        return;
    }
    if (b == 15U || b == 30U || b == 7U || b == 28U || b == 3U || b == 24U) {
        side = b & 1U ? 1 : -1;
        if (!s.tailFrames || s.tailSide != side || run.distance - s.tailAt > 9.0f) {
            s.tailFrames = 0U;
            s.edgeStart = run.distance;
            row.cue = 0U;
        }
        if (b == 15U || b == 30U) row.cue = 2U;
        else if (core(b) && !row.cue) row.cue = 1U;
        s.tailSide = (int8_t)side;
        s.tailAt = run.distance;
        s.tailFrames = inc(s.tailFrames);
        return;
    }
    if (run.distance - s.tailAt > 17.0f) s.tailFrames = 0U;
    if (b || s.tailFrames < 2U) return;
    side = s.tailSide;
    length = run.distance - s.edgeStart;
    if (length < 8.5f || length > 45.0f ||
        (s.lastLine & outer(-side)) ||
        (!row.cue && (s.tailAt - s.edgeStart < 5.0f ||
            (run.distance - s.tailAt > 8.0f && (!row.inner || !(s.lastLine & inner(side)))))) ||
        (run.distance - row.lastGood > ROW_GAP_MM && s.tailFrames < 4U &&
         !(row.cue == 2U && s.tailFrames >= 3U && s.side != side))) return;
    if (run.phase == PH_CORNER &&
        (travel() < ((row.cue == 2U && s.side != side && s.tailFrames >= 3U) ? 0.34f : 0.47f) * cfg.lead ||
         (s.sharp && (run.yaw - s.cornerYaw) * s.side < 0.96f) ||
         (s.side == side && (!row.cue || travel() < 0.63f * cfg.lead)))) return;
    s.tailFrames = 0U;
    bend(side, 1);
}

/* 纠偏途中出现外侧线尾，复核有符号角速度和实际行程。 */
static int lateCornerEdge(float progress)
{
    int side = s.side;
    if (!sprint() || run.inRing || s.ringExitAt > 0.0f ||
        progress <= 0.02f || progress >= 1.47f || travel() >= 2.12f * cfg.lead ||
        run.yawRate * side <= 0.22f || run.distance - s.lastBlack <= 0.34f * cfg.pitch ||
        (s.lastLine & (inner(-side) | outer(-side)))) return 0;

    /* 从外路退回内路的最后一拍也算。只剩中路时还要有近期的宽线证据。 */
    if (s.lastLine & outer(side)) return 1;
    if (s.lastLine & inner(side)) return s.lastBlack - s.lastOuter < 0.75f * cfg.pitch;
    return s.lastLine == 4U && s.tailFrames >= 2U && s.tailSide == side &&
           s.lastBlack - s.tailAt < 0.55f * cfg.pitch;
}

static void turn(void)
{
    float progress = (run.yaw - s.cornerYaw) * s.side;
    float p = position(run.mask) * s.side;
    float v = run.inRing && !faster() ? ringSpeed() : bendSpeed();
    float rate;
    int narrow = run.mask && !(run.mask & 17U) && (run.mask != 14U || progress > 0.27f);
    int pivot;
    /* 每个快速折弯只观测一次。降到入弯速度的 68% 或达到时间窗时，
       按轮轴实际前移量估算减速拖尾。较慢的响应立即采纳，恢复要多次验证。
       只保留本次运行的量，重新发车由 Pilot_Start 清零。 */
    if (run.mask && s.brakeFrom <= 695.0f) s.brakeFrom = 0.0f;
    if (s.brakeFrom > 0.0f && (run.speed <= 0.68f * s.brakeFrom || age() >= 120U)) {
        float response = clip((travel() + s.brakeLead) / s.brakeFrom, 0.025f, 0.14f);
        if (run.gyroGood && age() > 25U) {
            if (response >= s.brakeLag) s.brakeLag = response;
            else s.brakeLag += 0.06f * (response - s.brakeLag);
        }
        s.brakeFrom = 0.0f;
    }
    /* 偏着进入直角时，可能先只有两个侧探头，晚几拍才出现三连黑和白区。
       在转角初段用这次连续丢线补判，避免一直按缓弯半径向外冲。 */
    if (!run.mask) {
        s.whiteFrames = inc(s.whiteFrames);
        if (!s.sharp && s.whiteFrames >= 3U) {
            int early = progress < 0.54f && travel() < 0.76f * cfg.lead;
            if (early || lateCornerEdge(progress)) {
                s.lateCorner = (uint8_t)!early;
                s.sharp = 1U;
                s.curvature = 1.0f / (0.81f * cfg.lead);
            }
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
    /* 连续弧线会长期压在内探头。已转过一段且线始终在同一侧，
       用实测角速度接回巡线，不在角度保护点强行停车。 */
    if (faster() && (!s.sharp || (progress > 1.18f && travel() > 1.3f * cfg.lead)) &&
        progress > 0.52f && travel() > cfg.lead &&
        (run.mask == inner(s.side) || run.mask == (inner(s.side) | outer(s.side))))
        s.arcFrames = inc(s.arcFrames);
    else s.arcFrames = 0;
    if (s.arcFrames >= 6U && (narrow || progress > 0.94f)) {
        phase(PH_FOLLOW);
        s.feed = s.lastRate = run.yawRate;
        s.load = 1.0f;
        s.previousError = run.error = 0.98f * cfg.pitch * s.side;
        s.rearm = run.distance + 0.35f * cfg.lead;
        cruise();
        return;
    }
    if (age() > 1900U || progress > 2.37f || progress < -0.48f ||
        travel() > 3.75f * cfg.lead || run.distance - s.lastBlack > 2.40f * cfg.lead) {
        fail(TURN_FAIL);
        return;
    }
    /* 仅在已识别直角且陀螺有效时保速。环内和出环保护段不追加速度。 */
    pivot = s.sharp && faster() && !run.inRing && s.ringExitAt <= 0.0f;
    if (pivot) {
        float allowance = v < 190.0f ? 75.0f : 42.0f;
        if (run.mask && progress > 0.87f && fabsf(run.yawRate) < 4.3f)
            s.turnBoost = larger(s.turnBoost, 0.60f);
        v = smaller(v + allowance * s.turnBoost, sprint() ? 305.0f : 268.0f);
    }
    /* 前排沿单侧连续看见斜边，且后排还保持窄线，用小弯曲率带速过渡。
       肩线断开或已判定直角时，仍按入口半径和实际制动距离控制。 */
    if (sprint() && !s.sharp && run.mask && !(run.mask & outer(-s.side)) && travel() > 5.0f &&
        run.distance - s.turnEnd > 1.10f * cfg.lead &&
        !s.checkingEntry && s.ringExitAt <= 0.0f && (row.inner || progress > 0.16f)) {
        v = smaller(378.0f, v + 83.0f);
    }
    if (!run.mask) {
        /* 仅在陀螺测得的转角跟得上实际前移时补速，后面仍校正外冲。 */
        if (sprint() && pivot && progress > 0.19f && progress < 1.09f &&
            travel() - s.arcTarget * progress < 0.57f * cfg.lead) v += 28.0f;
        rate = v * s.curvature;
        if (s.sharp && faster()) {
            /* 前进量超过实际转角对应的圆弧时，先把内外轮的平均速度降下来。
               保留差速，车头回到出口附近后由五路反馈收尾。 */
            float overshoot = travel() - s.arcTarget * progress;
            float turnRate = smaller(5.20f, v / ((sprint() ? 0.643f : 0.68f) * cfg.lead));
            if (pivot && s.turnBoost > 0.01f) {
                float radius = smaller(0.75f * cfg.lead, s.arcTarget + 4.0f * s.turnBoost);
                overshoot = travel() - radius * progress;
                v = clip(turnRate * radius - 6.8f * overshoot, 76.0f, v);
            } else v = clip(turnRate * s.arcTarget - 7.0f * overshoot, 76.0f, v);
            rate = turnRate;
            if (pivot) {
                /* 惯性大时，外轮继续过快会把轮轴带出出口。
                   只在实际前移超过当前转角允许的弧长时收小外轮推力。 */
                float drift = clip((overshoot - 0.20f * cfg.lead) / (0.31f * cfg.lead), 0.0f, 1.0f);
                rate -= 1.09f * drift;
                v -= 35.0f * drift;
            }
            if (progress > 1.32f) rate *= clip(1.0f - 0.66f * (progress - 1.32f), 0.60f, 1.0f);
        } else if (s.sharp && progress < 0.86f) {
            /* 白区中限制前移，车头转动滞后时仍保留差速。 */
            float lag = travel() / (0.66f * cfg.lead) - progress;
            v *= 1.0f - clip(0.10f + 0.76f * lag, 0.0f, 0.51f);
            rate *= 1.06f;
        }
        if (progress > 1.63f) { rate *= 0.65f; v *= 0.78f; }
    } else {
        float e = filtered(p);
        rate = clip(e * (v > 300.0f ? 0.117f : 0.095f) + 0.002f * s.slope, -1.85f, 4.0f);
        if (p >= 1.38f * cfg.pitch) rate = larger(rate, v * s.curvature);
        if (s.sharp && progress < 0.92f && p >= -1.0f) rate = larger(rate, 0.82f * v * s.curvature);
        if (p < -0.55f * cfg.pitch) { rate = smaller(rate, -0.9f); v *= 0.9f; }
    }
    if (pivot && run.mask && p > 0.0f && progress > 0.62f && progress < 1.53f) {
        /* 刚扫到内路时扭矩不能突然撤掉。用实测角速度预估车身惯性，
           到了出口附近再逐步降低差速，同时让内轮恢复前进。 */
        float coast = progress + 0.034f * larger(0.0f, run.yawRate * s.side);
        float carry = clip(7.2f * (1.57f - coast), 0.0f, 4.0f);
        /* 斜折角已接上中间两路时，撤掉按直角估算的剩余差速。 */
        if (progress < 1.02f && p < 1.20f * cfg.pitch) carry = smaller(carry, 1.10f);
        rate = larger(rate, carry);
        if (p < 1.25f * cfg.pitch && progress > 0.94f)
            rate = smaller(rate, larger(carry, 1.54f));
        if (p < 1.25f * cfg.pitch && progress > 1.10f)
            v += 28.0f * clip((progress - 1.10f) * 2.1f, 0.0f, 1.0f);
    }
    /* 调节折弯差速。保留后续防过冲限制和接线保护，反转窗口由驱动层控制。 */
    if (cfg.tune.custom && rate > 0.0f) rate *= 0.01f * cfg.tune.turn;
    /* 惯性大时，外探刚接回出口的瞬间仍在高速转动。用剩余转角
       限制旧差速，内路接线后再按实际横向偏差收尾。 */
    if (pivot && run.mask && progress > 1.02f && run.yawRate * s.side > 1.45f) {
        float future = progress + 0.074f * s.side * run.yawRate;
        float cap = clip(8.4f * (1.58f - future) + 0.060f * p, -1.35f, 4.50f);
        rate = smaller(rate, larger(cap, p >= 1.25f * cfg.pitch ? 0.82f : -1.35f));
        if (future > 1.53f) v = smaller(v, bendSpeed());
    }
    /* 短折角会在转满直角之前重新接上内路。探头已经从外扫回，
       且陀螺仍报告较大转速，就按接线位置收力，不再强追直角。 */
    if (pivot && run.mask && progress > 0.35f && progress <= 1.28f &&
        p > 0.0f && p <= 1.10f * cfg.pitch && s.side * run.yawRate > 2.18f) {
        float brake = 0.069f * p - 0.72f * (s.side * run.yawRate - 1.38f);
        rate = smaller(rate, larger(brake, -0.75f));
        v = smaller(v, bendSpeed());
    }
    /* 线从弯内侧扫回中间时，实际角速度仍可能很大。
       提前卸掉同向差速，避免高速掠过中线后再反打。 */
    if (faster() && run.mask && progress > 0.39f && (s.sharp || progress > 0.66f) &&
        run.yawRate * s.side > 1.75f && p < 1.10f * cfg.pitch &&
        !(run.mask & outer(s.side))) {
        float inertia = s.side * run.yawRate;
        float brake = clip(0.62f * (inertia - 1.40f), 0.0f, 2.1f);
        if (p <= 0.50f * cfg.pitch) {
            rate = smaller(rate, clip(0.078f * p - brake, -1.6f, 1.0f));
            v = smaller(v, bendSpeed());
        } else if (progress + inertia * 0.083f > 1.41f) {
            rate = smaller(rate, larger(0.66f, 3.5f - brake));
        }
    }
    /* 接回出口后逐渐补速。若探头已越过线，优先纠偏。 */
    if (sprint() && run.mask && !s.checkingEntry && s.ringExitAt <= 0.0f && fabsf(run.yawRate) < 3.8f) {
        float extra = (s.sharp ? 33.0f : 48.0f) * clip((progress - 0.12f) * 3.1f, 0.0f, 1.0f);
        if (p < 0.0f || (s.sharp && progress > 1.54f)) extra = 0.0f;
        v = smaller(v + extra, s.sharp ? 316.0f : 408.0f);
    }
    /* 用 52 ms 内探头可能横移的距离预估过冲，提前撤掉同向差速。 */
    if (sprint() && run.mask && progress > 0.47f && run.yawRate * s.side > 1.60f &&
        p > 0.0f && p <= 1.6f * cfg.pitch) {
        float coast = 0.052f * cfg.lead * run.yawRate * s.side;
        float cap = 0.10f * (p - coast);
        rate = smaller(rate, larger(cap, -0.75f));
    }
    /* 刚重新扫到弯内一侧时，不能立即把两轮都提速。
       保持有限差速，直到线回到中间，或实测转速已足够。 */
    if (s.lateCorner && sprint() && run.mask && p >= 0.98f * cfg.pitch) {
        v = smaller(v, bendSpeed() - 28.0f);
        if (progress < 1.96f && run.yawRate * s.side < 2.8f)
            rate = larger(rate, 1.45f);
    }
    command(v, s.side * rate);
}

static void startScan(int side)
{
    /* 仅当同侧外路曾与中央分离，才允许后续只出现一帧的肩线参与汇入判别。 */
    if (core(run.mask) && !(run.mask & inner(side)) && (run.mask & outer(side))) {
        s.splitSide = (int8_t)side;
        s.splitAt = run.distance;
    }
    if (!s.linedUp) s.straightMm = 0.0f;
    s.side = (int8_t)side;
    s.splitFrames = s.haveOuterOff = s.centerOnly = s.confirmed = 0;
    s.twinReady = s.twinHits = s.merged = s.diverging = 0U;
    s.whiteFrames = 0U;
    s.quiet = s.frontFrames = s.wingFrames = s.broadFrames = s.earlyNarrow = s.innerPair = 0U;
    s.missingAt = run.distance - 1.0f;
    s.abrupt = (uint8_t)(!core(run.mask) && run.distance - s.lastCenter <= 7.0f);
    s.pendingCross = s.innerTrail = 0U;
    s.lastWing = run.distance;
    row.rearCross = row.wingGap = 0U;
    row.approachStraight = (uint8_t)recentStraight();
    s.approachYaw = run.yaw;
    if (faster() && !run.inRing && s.linedUp && s.straightMm > 0.65f * cfg.lead)
        s.approachYaw += clip((s.meanYaw - run.yaw) * 0.62f, -0.047f, 0.047f);
    if (faster() && recentStraight() && fabsf(run.yawRate) < 0.72f &&
        fabsf(run.yaw - s.straightYaw) < 0.112f)
        s.approachYaw = run.yaw + clip(s.straightYaw - run.yaw, -0.070f, 0.070f);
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
        s.checkingEntry = s.unwinding = 0U;
        run.inRing = 1U;
    }
    row.hits = row.split = 0U;
    s.pairHits = s.pairSplit = s.narrowSeen = 0U;
    run.entering = (uint8_t)!leaving;
    s.splitUntil = 0.0f;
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
    /* 同时看到两束线后，若选定斜边闪断，只剩主线在反侧最外探头，
       不能把它当成已经接入的单线，也不允许它把方向拉回主线。 */
    if (faster() && run.entering) {
        if (group && group != run.mask && (group & outer(s.ringSide)))
            s.splitUntil = run.distance + 0.43f * cfg.lead;
        if (pos < -1.1f * cfg.pitch && run.distance < s.splitUntil) {
            narrow = 0;
            fine = 0.0f;
        }
        if (progress < 0.46f && fine < 0.0f) fine = 0.0f;
        /* 惯性大时已按斜线方向转头，轮轴仍偏在主线上。只在分支
           已确认且前排暂白时补角。重新见线就撤掉，保留原丢线距离。 */
        if (!group && progress > 0.30f && span > cfg.lead) fine = 0.21f;
        /* 入环后只剩反侧最外一路时，很可能仍在扫过原来的主线。
           先保持斜边方向，等线靠近中间三路。限制等待距离和附加角。 */
        if (group == outer(-s.ringSide) && span < 1.64f * cfg.lead && progress < 0.58f) {
            narrow = 0;
            fine = clip((span / cfg.lead - 0.91f) * 0.18f, 0.0f, 0.07f);
        }
    }
    rate = clip(9.0f * (left + fine) - 0.22f * run.yawRate * s.ringSide,
                -0.65f, limit);
    /* 分流时主线可能暂时比斜边更清晰。车头尚未偏向环内时不能释放，
       到达斜边方向后仍须有连续窄线。 */
    if (faster() && run.entering && (progress < 0.435f ||
        (pos < -1.1f * cfg.pitch && progress < 0.48f) ||
        (pos < -0.44f * cfg.pitch && progress < 0.495f && span < 1.48f * cfg.lead)))
        narrow = 0;
    if (faster() && !run.entering && group == 14U && span < 1.85f * cfg.lead)
        narrow = 0;
    /* 两排依次接住单线才放开转向。若后排落入内外探头空隙，
       前排必须再走一段并保持单线与目标角，避免锁死在间隙里。 */
    if (run.distance - row.lastGood > 0.46f * ROW_GAP_MM &&
        (span < 1.35f * cfg.lead || progress < 0.40f)) narrow = 0;
    if (narrow && progress > (run.entering ? 0.36f : 0.30f) &&
        span > (group == 14U ? 1.48f : 1.13f) * cfg.lead &&
        (fabsf(pos) <= 1.10f * cfg.pitch || span > 1.38f * cfg.lead)) s.stable = inc(s.stable);
    else s.stable = 0U;
    if (s.stable >= 3U) {
        if (!run.entering) {
            run.rings = inc(run.rings);
            run.inRing = 0U;
            s.ringExitAt = run.distance;
            s.checkingEntry = s.unwinding = 0U;
        } else if (run.gyroGood) {
            s.joinedAt = run.distance;
            s.checkingEntry = 1U;
        }
        run.entering = 0U;
        rejoin();
        return;
    }
    command(v, rate * s.ringSide);
}

/* 中间隔着白底的两束线。在右侧斜线接点，例如 00101、01001、
   01011、01101；镜像也适用。白色缝隙不是必须正落在中探头上。 */
static int distinctTracks(uint8_t b, int side)
{
    return ((b & outer(side)) && !(b & inner(side)) && (b & (4U | inner(-side)))) ||
           (!core(b) && (b & inner(-side)) && (b & (inner(side) | outer(side))));
}

/* 后排外点离内点 26 mm。内、外同时见黑，通常是同侧斜边和主线。
 * 只保留局部行程内的证据。先由后排确认汇入边已过去，再看前排是否
 * 在同侧重新分成两束。入口只有一条汇入线、横线或一次反光都不打方向。 */
static int rearBranch(void)
{
    uint8_t b = run.mask;
    int side = (row.bits & 9U) == 1U ? 1 : (row.bits & 9U) == 8U ? -1 : 0;
    float dx = run.distance - row.firstAt;
    int joined;
    if (s.ringExitAt > 0.0f || !row.seen ||
        (run.phase != PH_FOLLOW && run.phase != PH_SCAN &&
         !(run.phase == PH_BRIDGE && travel() < 0.76f * ROW_GAP_MM) &&
         !(run.phase == PH_CORNER && !s.sharp && travel() < 0.60f * ROW_GAP_MM)) ||
        bar(b) || (row.bits & 9U) == 9U || fabsf(run.yawRate) > 1.45f) {
        row.hits = row.split = 0U;
        return 0;
    }
    if (side && (row.bits & 6U)) {
        if (!row.hits || side != row.shoulder || run.distance - row.lastAt > 9.0f) {
            row.hits = row.split = 0U;
            if (run.distance - row.lastGood > 0.46f * ROW_GAP_MM) return 0;
            row.firstAt = run.distance;
            row.heading = run.yaw;
            row.shoulder = (int8_t)side;
        }
        row.hits = inc(row.hits);
        row.lastAt = run.distance;
        return 0;
    }
    if (row.hits < 2U || row.lastAt - row.firstAt < 5.0f) return 0;
    if (dx > ROW_GAP_MM * 1.85f || fabsf(run.yaw - row.heading) > 0.24f) {
        row.hits = 0U;
        return 0;
    }
    side = row.shoulder;
    /* 较宽的斜边有时盖住两束线之间的白缝。仅在后排同侧内外点
       确实同行过一段、前排回到中线后，才允许同侧三连黑作为第二束。 */
    joined = b == (4U | inner(side) | outer(side)) && !s.wide &&
             row.lastAt - row.firstAt >= 11.0f && row.hits >= 3U &&
             fabsf(run.yaw - row.heading) < 0.135f && row.inner &&
             (s.turnEnd <= 0.0f || run.distance - s.turnEnd > 1.6f * cfg.lead);
    if (b == (inner(side) | outer(side)) && run.phase == PH_SCAN &&
        row.inner && row.hits >= 4U && row.lastAt - row.firstAt > 15.0f &&
        (s.haveOuterOff || row.wingGap) && s.side == side && s.phaseStart < row.firstAt - 12.0f &&
        fabsf(row.heading - run.yaw) < 0.095f) joined = 1;
    /* 外点短闪允许在同一窄窗口里复核，若回到单线或失线过久则取消。 */
    if (row.split && run.distance - row.splitAt > 13.0f) row.split = 0U;
    if (dx < 0.55f * ROW_GAP_MM || run.distance - row.lastAt < (joined ? 1.0f : 3.5f) ||
        !(b & outer(side)) || (b & outer(-side)) || (!joined && !distinctTracks(b, side))) {
        if (!b || (b & outer(-side))) row.split = 0U;
        return 0;
    }
    if (run.phase == PH_BRIDGE) return 0;
    if (!row.split) row.splitAt = run.distance;
    row.split = inc(row.split);
    if (row.split < (joined ? 3U : 2U) ||
        run.distance - row.splitAt < (joined ? 3.2f : 2.4f)) return 0;
    s.side = (int8_t)side;
    s.approachYaw = run.yaw + clip((row.heading - run.yaw) * 0.55f, -0.084f, 0.084f);
    row.hits = row.split = 0U;
    return 1;
}

/* 斜着接近岔口，最早看到的可能只有同侧内外二路。若转向纠偏
   很快回中，仍记住这次扩宽。先有窄线，后有带白缝的双线才转向。 */
static int shiftedBranch(void)
{
    uint8_t b = run.mask;
    int side = b == 3U ? 1 : b == 24U ? -1 : 0;
    /* 快速纠偏会让车身短暂偏航。已多次看到同侧内外两路才保留候选，
       下方仍要逐一检查肩线长度、窄线、第二次分叉和帧数。 */
    float maxSweep = sprint() && s.pairHits >= 3U ? 0.50f : 0.35f;
    if (!faster() || run.inRing || s.ringExitAt > 0.0f || !b ||
        (run.phase != PH_FOLLOW && run.phase != PH_SCAN &&
         !(run.phase == PH_CORNER && !s.sharp)) ||
        bar(b) || (b & 17U) == 17U ||
        (s.pairHits && (run.distance - s.pairAt > 10.8f * cfg.pitch ||
                        fabsf(run.yaw - s.pairYaw) > maxSweep))) {
        s.pairHits = s.pairSplit = s.narrowSeen = 0U;
        return 0;
    }
    if (side) {
        if (!s.pairHits || s.pairSide != side || run.distance - s.pairLast > 11.0f) {
            s.pairAt = run.distance;
            s.pairSide = (int8_t)side;
            s.pairYaw = run.yaw;
            s.pairHits = s.pairSplit = s.narrowSeen = 0U;
        }
        s.pairLast = run.distance;
        s.pairHits = inc(s.pairHits);
        return 0;
    }
    if (s.pairHits < 3U || s.pairLast - s.pairAt < 0.62f * cfg.pitch) return 0;
    if (!(b & 17U) && core(b) && b != 14U && run.distance - s.pairLast < 3.2f * cfg.pitch) {
        if (!s.narrowSeen) s.narrowAt = run.distance;
        s.narrowSeen = inc(s.narrowSeen);
    }
    if (s.narrowSeen < 3U || run.distance - s.narrowAt < 1.40f * cfg.pitch ||
        run.distance - s.pairAt < 4.45f * cfg.pitch ||
        !distinctTracks(b, s.pairSide) ||
        (!(b & inner(-s.pairSide)) && (!core(b) || s.narrowSeen < 5U ||
         run.distance - s.pairAt < 5.22f * cfg.pitch))) {
        s.pairSplit = 0U;
        return 0;
    }
    if (!s.pairSplit) s.splitAgain = run.distance;
    s.pairSplit = inc(s.pairSplit);
    if (s.pairSplit < 3U || run.distance - s.splitAgain < 2.6f) return 0;
    s.side = s.pairSide;
    s.approachYaw = run.yaw + clip(0.50f * (s.pairYaw - run.yaw), -0.107f, 0.107f);
    /* 已在沿入环方向转动，减去部分既有转角，避免在当前方向上再转满 30 度。 */
    if (sprint() && (run.yaw - s.pairYaw) * s.side > 0.30f)
        s.approachYaw = run.yaw - s.side * 0.20f;
    s.pairHits = 0U;
    return 1;
}

/* 斜线从外向内扫过时记录第一束。必须随后看到主线单独存在，
   再看到分开，才接受偏心的第二束；仅汇入的支路仍然直行。 */
static int scanTracks(int ext, float dx)
{
    uint8_t b = run.mask;
    int two = distinctTracks(b, s.side);
    int trunk = b && !(b & 17U) && !two && (core(b) || (b & inner(-s.side)));
    int path = two && (ext || b == 10U);
    int offset = s.broadFrames >= 3U && s.lastWing - s.phaseStart >= 1.18f * cfg.pitch &&
                 fabsf(run.yaw - s.approachYaw) < 0.17f;
    if (run.inRing || !faster()) return 0;
    if (two && ext && dx < 3.0f * cfg.pitch && !s.merged) {
        if (!s.twinHits || run.distance - s.twinLast > 0.72f * cfg.pitch) {
            s.twinAt = run.distance;
            s.twinHits = 0U;
        }
        s.twinHits = inc(s.twinHits);
        s.twinLast = run.distance;
        /* 两束线须覆盖至少半个探头间距，过滤短促的外路反光。 */
        if (s.twinHits >= 3U && run.distance - s.twinAt >= 0.56f * cfg.pitch)
            s.twinReady = 1U;
    }
    /* 车头偏着接近时，主线可能压在斜边这一侧的内探头。
       必须先扫过较宽的肩线，收成单路，再在同侧扩开，且航向未大变。 */
    if (offset && b == inner(s.side)) trunk = 1;
    if (offset && s.merged && b == (inner(s.side) | outer(s.side)) &&
        dx < 7.4f * cfg.pitch &&
        s.missingAt - s.phaseStart > 0.76f * cfg.pitch) path = 1;

    /* 仅在先前已有两条分离的线时缩短合拢判据，仍须等到再次分开。 */
    if (!s.merged && trunk && dx > 1.35f * cfg.pitch &&
        (s.twinReady || (s.wingFrames >= 3U && s.lastWing - s.phaseStart > 0.85f * cfg.pitch)) &&
        run.distance - s.lastWing > (sprint() && s.twinReady ? 0.42f : 0.55f) * cfg.pitch) {
        s.merged = 1U;
        s.mergedAt = run.distance;
    }
    if ((s.twinReady || (offset && s.quiet)) && s.merged && dx > 2.5f * cfg.pitch) {
        s.confirmed = 1U;
        s.pendingCross = 0U;
    }
    if (!s.merged || dx < 4.6f * cfg.pitch || dx > 11.35f * cfg.pitch ||
        run.distance - s.mergedAt < 1.25f * cfg.pitch || !path ||
        (!s.twinReady && !s.confirmed)) {
        s.diverging = 0U;
        return 0;
    }
    if (!s.diverging) s.divergeAt = run.distance;
    s.diverging = inc(s.diverging);
    return s.diverging >= 3U && run.distance - s.divergeAt >= 2.3f;
}

/* 接到窄线只是入环的第一步。进入后若车头退回主线方向，并沿窄线
   实际前行了一段，撤销假入环。不能给出环加一，也不重置计圈。
   已经沿正确方向经过首个折角后仍执行原有转角和丢线保护。 */
static void checkEntry(void)
{
    if (!s.checkingEntry || !run.inRing || run.entering) return;
    if (run.ringTurn > 62.0f && s.gyroSweep > 54.0f) {
        s.checkingEntry = 0U;
        return;
    }
    if (!run.gyroGood || run.phase != PH_FOLLOW || !run.mask || (run.mask & 17U) ||
        run.distance - s.joinedAt < 0.48f * cfg.lead || fabsf(run.yawRate) > 0.70f ||
        (row.seen && !row.inner && run.distance - row.lastGood < ROW_GAP_MM) ||
        fabsf(run.ringTurn) > 11.5f || fabsf(s.gyroSweep) > 15.0f) {
        s.unwinding = 0U;
        return;
    }
    if (!s.unwinding) {
        s.unwindAt = run.distance;
        s.unwinding = 1U;
    }
    if (run.distance - s.unwindAt >= 0.78f * cfg.lead) {
        s.checkingEntry = s.unwinding = 0U;
        run.inRing = run.entering = 0U;
        s.gyroSweep = run.ringTurn = 0.0f;
        s.ringSide = 0;
        s.recoverUntil = run.distance + 1.2f * cfg.lead;
        s.feed = s.lastRate = 0.0f;
        run.reference = 0.0f;
    }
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
    if (!run.inRing && !s.twinReady && s.splitFrames < 3U && s.broadFrames >= 3U &&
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
    /* 外侧与中线曾分离，或较长的侧边正在向内收窄，都可能是斜边。
       允许一次短暂失读，避免在主线尚未分开时提前拐进环内。 */
    if (faster() && !run.mask && lostAt > 24.0f &&
        (s.wingFrames >= s.broadFrames + 3U || lostAt > 27.0f || s.innerTrail))
        waitMm = 13.0f;
    /* 在看见外侧独立线束或来线持续合拢以后，中路短时失读不等于直角。
       按最近的来向降速观察，若一直没有前线，仍须进入真实拐角。 */
    if (faster() && !run.inRing && dx < 8.2f * cfg.pitch &&
        ((s.splitFrames || s.wingFrames >= s.broadFrames + 2U) ||
         (run.mask && s.broadFrames >= 2U)) &&
        run.distance - s.missingAt < (run.mask ? 49.0f : 20.0f) && s.quiet < 76U) {
        s.quiet = inc(s.quiet);
        float steer = run.mask && (run.mask & inner(s.side)) && dx > 16.0f &&
            (s.wingFrames >= 5U || s.splitFrames >= 3U) ? s.side * 0.23f : 0.0f;
        command(ringSpeed(), hold(s.approachYaw) + steer);
        return;
    }
    s.quiet = inc(s.quiet);
    shortGap = !run.mask || (!core(run.mask) && (s.wingFrames >= 2U || s.abrupt) &&
                             (ext || (s.quiet >= 2U && lostAt < 17.0f)));
    waitFrames = s.confirmed || (s.splitFrames && dx < 1.10f * cfg.pitch) ? 7 : 2;
    /* 同侧三连黑持续到边缘，无分叉、对侧或合流痕迹。空白连续两帧后，
       只在这种明确的线尾缩短观察距离，仍保留横线判别。 */
    if (faster() && !run.inRing && s.ringExitAt <= 0.0f && !run.mask &&
        !s.splitFrames && !s.innerPair && !s.confirmed && !s.pendingCross &&
        s.broadFrames >= 3U && lostAt >= 0.72f * cfg.pitch && lostAt < 1.75f * cfg.pitch &&
        s.wingFrames <= s.broadFrames + 1U && !s.innerTrail && s.quiet == s.whiteFrames)
        waitMm = smaller(waitMm, 3.0f);
    if (s.quiet < waitFrames || (faster() && !run.inRing && !run.mask && s.whiteFrames < 2U) ||
        (shortGap && run.distance - s.missingAt < waitMm && s.quiet < 19U)) {
        command(bendSpeed() + (waitMm <= 3.0f ? 40.0f : 0.0f), hold(s.approachYaw));
        return;
    }
    bend(s.side, (dx < 2.5f * cfg.pitch || (!run.mask && dx < 0.86f * cfg.lead)) &&
                 (dx >= 0.86f * cfg.pitch || !run.mask));
    turn();
}

/* 前方仍有线。依次检查外侧消失、斜线汇合、斜线再次分出。 */
static void traceBranch(int inn, int ext, int leaving, float dx)
{
    int shortMerge;
    s.quiet = 0;
    /* 分岔前的斜线在探头下连续经过一段距离，短毛刺不算斜线。
       前进量由编码器测量，不依赖发车后的总路程。 */
    if (inn && !ext && core(run.mask)) s.innerTrail = inc(s.innerTrail);
    if (ext && !inn && core(run.mask) && !s.broadFrames) s.splitFrames = inc(s.splitFrames);
    if (!ext && !s.haveOuterOff) { s.edgeOff = run.distance; s.haveOuterOff = 1U; }
    if (ext && !s.confirmed && s.haveOuterOff &&
        (run.distance - s.edgeOff < 0.44f * cfg.pitch || dx < 37.0f))
        s.haveOuterOff = s.centerOnly = 0U;
    if (faster() && !run.inRing && !s.twinReady && s.haveOuterOff && !s.broadFrames && s.wingFrames <= 2U &&
        !(run.mask & 17U) && run.distance - s.edgeOff > 37.0f && s.edgeOff - s.phaseStart < 5.0f) {
        rejoin();
        return;
    }
    /* 车速快时，第一次扫到斜边可能只有一两帧。侧探头离开后，
       内探头和中央仍持续同时压黑才延长观察，必须再次分开才能入环。 */
    shortMerge = faster() && !run.inRing && ((s.wingFrames >= 2U && s.innerTrail >= 5U) ||
                 (s.wingFrames == 1U && s.broadFrames && s.innerTrail >= 8U &&
                  s.side == s.splitSide && s.phaseStart - s.splitAt <= 2.8f * cfg.pitch));
    if (!shortMerge && !s.twinReady && !s.confirmed && !s.pendingCross && s.haveOuterOff && s.edgeOff - s.phaseStart < 0.72f * cfg.pitch &&
        run.distance - s.edgeOff >= (s.wingFrames >= 3U ? 40.0f : (faster() && s.wingFrames >= 2U ? 23.0f : 10.0f)) && !ext && !inn) {
        phase(PH_FOLLOW);
        cruise();
        return;
    }
    /* 外探头被反光遮住时，汇入段可能很短。允许三帧相邻的内外探头
       同时见线作为候选。仍需通过后续独立的再分叉判断才能打方向。 */
    if (faster() && !run.inRing && s.haveOuterOff && s.broadFrames >= 8U &&
        s.edgeOff - s.phaseStart > 22.0f && dx >= 39.0f &&
        run.distance - s.edgeOff >= 2.2f && inn && !ext) s.confirmed = 1U;
    if (dx >= 36.0f && s.haveOuterOff &&
        run.distance - s.edgeOff >= 0.45f * cfg.pitch &&
        (shortMerge || (s.wingFrames >= 3U && (s.edgeOff - s.phaseStart >= 0.72f * cfg.pitch ||
        (s.broadFrames >= 3U && s.edgeOff - s.phaseStart >= 3.0f) ||
        (s.splitFrames && (inn || s.broadFrames >= 2U))))))
        s.confirmed = 1U;
    if (s.haveOuterOff && !ext && !inn) {
        if (!s.centerOnly) s.innerOff = run.distance;
        if (run.distance - s.edgeOff > 5.0f) s.centerOnly = 1U;
    }
    if (!run.inRing && !s.splitFrames && s.haveOuterOff && s.confirmed &&
        s.broadFrames >= 31U && dx > 66.0f && ext && inn && core(run.mask) &&
        s.edgeOff - s.phaseStart > 32.0f && run.distance - s.edgeOff > 10.0f) {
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
        float clearance = (opened ? 0.85f : 1.45f) * cfg.pitch;
        int depart = leaving ? (newEdge && !ext) :
                     (ext && !(s.overlapAt > 0.0f && core(run.mask)));
        /* 单边从中间滑到外路可能只是偏线，不能据此外推第二束支路。
           已见同向分离或宽阔汇合时，仍允许中间短暂漏读。 */
        if (!leaving && faster() && !core(run.mask) && !(run.mask & inner(-s.side)) &&
            s.splitFrames < 3U && s.edgeOff - s.phaseStart < 31.0f && !s.innerPair &&
            (dx < 78.0f || s.wingFrames < 12U || !s.innerTrail)) depart = 0;
        /* 外路反光闪断时在短距离窗口内累计多帧。单个毛刺不足以发出转向。 */
        if (s.stable && run.distance - s.departAt > 18.0f) s.stable = 0U;
        if (depart && run.distance - s.edgeOff > clearance &&
            (leaving || dx >= (s.innerPair >= 6U ? 54.0f : (faster() && !opened && s.splitFrames ? 71.0f : 61.0f)))) {
            if (!s.stable) s.departAt = run.distance;
            s.stable = inc(s.stable);
        }
        /* 快速档的两拍可能仅相隔 4 ms，需等第三拍或有足够的前进量。 */
        if (s.stable >= 3U || (!leaving && s.stable >= 2U && ext &&
            (cfg.tune.cruise < FAST_MIN_MM_S || run.distance - s.departAt > 1.3f) &&
            s.wingFrames >= 14U && run.distance - s.edgeOff > 2.15f * cfg.pitch)) {
            chooseFork(leaving);
            fork();
            return;
        }
    }
    /* 环内只见一帧外路，其后一直是内侧窄线，取消这次岔口观察。
       避免把远处下一个折角当成同一条分支的后半段。 */
    if (!shortMerge && !s.twinReady && !s.confirmed && !s.pendingCross && s.haveOuterOff && !ext &&
        run.distance - s.edgeOff > 2.20f * cfg.pitch &&
        ((!s.splitFrames && s.edgeOff - s.phaseStart < 1.40f * cfg.pitch) ||
         (faster() && run.inRing && s.wingFrames == 1U))) {
        rejoin();
        return;
    }
    if (s.pendingCross && !ext && dx > 50.0f) {
        float w = clip(0.028f * position(run.mask), -0.29f, 0.29f);
        command(bendSpeed(), w - 0.15f * run.yawRate);
    } else if (faster() && !run.inRing && !core(run.mask) &&
               fabsf(run.yaw - s.approachYaw) > 0.015f && (run.mask & inner(s.side)) && !(run.mask & inner(-s.side)) &&
               dx > 27.0f && !s.stable) {
        command(ringSpeed(), hold(s.approachYaw) + s.side * 0.27f);
    } else if (faster() && !run.inRing && !core(run.mask) && (run.mask & inner(-s.side)) &&
               fabsf(run.yaw - s.approachYaw) > 0.015f) {
        /* 主线移到对侧内路时给小幅回正，不能沿着到达时的偏航越走越偏。 */
        command(ringSpeed(), hold(s.approachYaw) - s.side * 0.27f);
    } else if (faster() && !run.inRing && s.ringExitAt <= 0.0f && dx < 25.0f &&
               !s.splitFrames && !s.innerPair && !s.haveOuterOff && !s.confirmed &&
               !s.pendingCross && !s.abrupt && s.wingFrames == s.broadFrames &&
               s.phaseStart - s.lastCenter <= 0.70f * cfg.lead &&
               (run.mask == 7U || run.mask == 28U)) {
        /* 单侧刚扩宽时只保留前进速度，继续直行观察，尚不转向。 */
        command(smaller(bendSpeed() + 58.0f, straightSpeed()), hold(s.approachYaw));
    } else command(ringSpeed(), hold(s.approachYaw));
}

static void beginBridge(int straight);

/* 只有沿环方向累积了足够的净转角才开放出口识别，反打会扣回角度。
 * 仍要看到汇合、分流，不能仅凭航向出环。 */
static int nearExit(void)
{
    return run.inRing && run.ringTurn > 268.0f && run.ringTurn < 408.0f &&
           (!run.gyroGood || (s.gyroSweep > 265.0f && s.gyroSweep < 405.0f));
}

/* 出口的备用识别。沿环净转超过 292 度且已确认入环，才允许使用。
 * 出口处主线先从环的反侧汇入，随后从环的同侧分出。前排外点漏扫
 * 汇入边时，后排的外点和内点仍能看见它。角度、两排、行程须同时成立。 */
static int rearExit(void)
{
    int side = s.ringSide;
    if (!nearExit() || run.ringTurn < 292.0f || run.ringTurn > 382.0f ||
        s.checkingEntry || run.entering ||
        (run.phase != PH_FOLLOW && run.phase != PH_SCAN &&
         !(run.phase == PH_BRIDGE && travel() < 0.50f * ROW_GAP_MM) &&
         !(run.phase == PH_CORNER && travel() < 26.0f))) {
        row.hits = 0U;
        return 0;
    }
    if ((row.bits & 9U) == (side > 0 ? 8U : 1U) && (row.bits & 6U)) {
        if (!row.hits || run.distance - row.lastAt > 11.5f) {
            row.hits = 0U;
            row.firstAt = run.distance;
            row.heading = run.yaw;
        }
        row.lastAt = run.distance;
        row.hits = inc(row.hits);
    }
    if (row.hits < 2U || row.lastAt - row.firstAt < 3.0f ||
        run.distance - row.lastAt > 14.0f || run.distance - row.firstAt > ROW_GAP_MM ||
        fabsf(run.yaw - row.heading) > 0.20f || bar(run.mask) ||
        (run.mask & (outer(-side) | inner(-side))) || !(run.mask & inner(side)) ||
        !(run.mask & (4U | outer(side)))) return 0;
    if (run.phase == PH_BRIDGE || (run.phase == PH_SCAN && s.side == -side && s.confirmed)) return 0;
    s.approachYaw = row.heading;
    return 1;
}

static void scan(void)
{
    int side = s.side;
    int inn = (run.mask & inner(side)) != 0;
    int ext = (run.mask & outer(side)) != 0;
    int front = core(run.mask) || (run.mask & inner(-side));
    int leaving = nearExit() && side == -s.ringSide;
    float dx = travel();
    /* 中路撤出而侧路仍在，不能把这几帧当成全白。 */
    s.whiteFrames = run.mask ? 0U : inc(s.whiteFrames);
    if (!ext && inn && s.wingFrames && run.distance - s.lastWing > 7.0f)
        row.wingGap = 1U;
    /* 前排看到不完整的十字时，后排应在相隔一排的行程内看到两侧延伸。
       只见同一侧桥接线不计为十字。完整横线仍按原始前排流程判断。 */
    if (dx > 0.52f * ROW_GAP_MM && dx < 1.75f * ROW_GAP_MM &&
        (row.bits & 9U) == 9U && (row.bits & 6U)) row.rearCross = 1U;
    if (scanTracks(ext, dx)) {
        chooseFork(0);
        fork();
        return;
    }
    /* 稳定直线末端偶尔只有一个外探头闪亮一拍，随即全白。
       没有连续肩线证据时按断路处理，沿用刚才的航向和已走距离。 */
    if (!run.mask && !run.inRing && dx <= 9.0f &&
        (s.abrupt || (s.splitFrames && row.inner && (row.approachStraight || s.straightMm >= cfg.lead))) &&
        s.lastWing - s.phaseStart < 5.4f && (!s.broadFrames || row.inner) &&
        (s.straightMm >= 0.85f * cfg.lead || (row.bits == 6U && row.approachStraight)) &&
        fabsf(run.yaw - s.meanYaw) < 0.10f &&
        fabsf(run.yawRate) < ((s.splitFrames && row.inner && row.approachStraight) ? 1.40f : 0.82f)) {
        beginBridge(1);
        s.phaseStart -= dx;
        return;
    }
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
    /* 主线偏到反侧内探头时，两路中间留白，第二条斜边要多走一段
       才能到外探头。仅在已有合流证据且两束实际分开时延长观察。 */
    if (age() > 1740U || (dx > 13.4f * cfg.pitch && !(faster() && s.confirmed &&
        !run.inRing && dx < 15.7f * cfg.pitch && (run.mask & inner(-side)) &&
        (run.mask & (inner(side) | outer(side)))))) {
        if (run.mask && !ext) rejoin();
        else fail(RING_FAIL);
        return;
    }
    /* 分支靠拢期间，主线可能从中探头移到同侧内探头。仅在已经
       观察到成段的汇合证据后保留原航向，不把这次换位当直角。 */
    if ((s.confirmed || s.pendingCross) && inn && dx < 12.7f * cfg.pitch) front = 1;
    if (s.partial >= 3U && !ext && inn && dx < 46.0f) front = 1;
    /* 绕环末段，接回主线前汇入边可能暂时盖住中路。先等对侧
       的主线分出，再由 fork() 校验航向和窄线，禁止单凭角度出环。 */
    if (leaving && faster() && s.gyroSweep > 295.0f && s.gyroSweep < 381.0f &&
        s.wingFrames >= 5U && inn && dx < 1.58f * cfg.lead) front = 1;
    /* 接点处中探头暂时退出，宽线从外侧收回到单个内探头。
       仅当已连续扫过一段斜边才等待再分出，白底和单侧尖角不触发。 */
    if (faster() && !run.inRing && inn && !ext && !s.haveOuterOff &&
        s.broadFrames >= 9U && s.lastWing - s.phaseStart > 28.0f && dx < 63.0f &&
        run.distance - s.lastWing < 5.0f) front = 1;
    if (faster() && !run.inRing && inn && s.haveOuterOff && s.broadFrames >= 7U &&
        s.edgeOff - s.phaseStart > 21.0f && dx < 94.0f &&
        (s.innerTrail || s.splitFrames || s.wingFrames > 16U)) front = 1;
    /* 一侧只亮过很短一瞬，接着缩到内点或短时失去中点。
       后排仍在原线上时先让车头沿来向走过窄缺口，避免提前切到环内。 */
    if (!front && !run.inRing && !s.abrupt && s.broadFrames &&
        !ext && ((s.lastWing - s.phaseStart < 9.5f) ||
                 (row.hits >= 2U && row.shoulder == side && run.distance - row.lastAt < 6.0f)) &&
        dx < 1.12f * ROW_GAP_MM && (!s.quiet || run.distance - s.missingAt < 21.0f) && (row.bits & 6U) &&
        fabsf(run.yaw - s.approachYaw) < 0.12f) {
        recordScan(inn, ext, 0, dx);
        s.quiet = inc(s.quiet);
        command(ringSpeed(), hold(s.approachYaw));
        return;
    }
    /* 前排受横向偏移而只剩同侧内点，后排恰好扫到同侧的来线。
       暂不把这种斜边误判成折角，等待分出的外点，同时保留扫描超时。 */
    if ((!front || !ext) && !run.inRing && inn && side == row.shoulder && row.hits >= 3U &&
        row.lastAt - row.firstAt >= 6.0f && run.distance - row.lastAt < 12.0f &&
        row.firstAt - s.phaseStart > 0.74f * cfg.pitch && dx < 1.95f * ROW_GAP_MM &&
        fabsf(row.heading - run.yaw) < 0.12f) {
        recordScan(inn, ext, 1, dx);
        s.quiet = 0U;
        command(ringSpeed(), hold(s.approachYaw));
        return;
    }
    /* 已经扫过两束线且收窄，主线偏到对侧时先稳住车头。此处短暂的
       对侧外探信号不能消掉最先看到的斜边，也不能让车沿偏航继续直走。 */
    if (faster() && !run.inRing && s.twinReady && s.merged && !ext && !inn &&
        ((run.mask & inner(-side)) || (sprint() && run.mask == outer(-side))) &&
        dx < 9.7f * cfg.pitch) {
        float error = position(run.mask);
        float steer = clip(0.057f * error - 0.22f * run.yawRate, -1.25f, 1.25f);
        s.approachYaw += clip(run.yaw - s.approachYaw, -0.55f * s.dt, 0.55f * s.dt);
        recordScan(inn, ext, 1, dx);
        s.quiet = 0U;
        command(ringSpeed(), steer);
        return;
    }
    /* 骑到弯外侧也会出现单边加宽。黑线全部移至对侧，及时按当前
       探头修正方向，旧的肩线不能决定下一次转弯。 */
    if (!leaving && !core(run.mask) && !ext && !inn && (run.mask & outer(-side))) {
        /* 同侧肩线已持续多帧，过白区后对侧孤立的一拍先复核。 */
        if (faster() && !run.inRing && !s.confirmed && !s.pendingCross &&
            s.quiet >= 3U && s.broadFrames >= 3U && run.mask == outer(-side) &&
            run.elapsed == s.innerMs) {
            command(bendSpeed(), hold(s.approachYaw));
            return;
        }
        bend(-side, 0);
        turn();
        return;
    }
    /* 出口两排已看到反侧汇入。前中点在接点被遮挡时，
       短距等主线在另一侧出现，禁止先向刚才的汇入边折回。 */
    if (leaving && !front && row.hits >= 2U && run.distance - row.lastAt < 11.0f &&
        run.distance - row.firstAt < 0.64f * ROW_GAP_MM && dx < 1.55f * cfg.lead) {
        command(ringSpeed(), hold(s.approachYaw));
        return;
    }
    recordScan(inn, ext, front, dx);
    /* 单边横线也可能是入口的前半段。保留短距离观察，若同侧再分叉，
       交给分支筛选。只有前方仍然只有一条线才登记弱十字。 */
    if (s.pendingCross && !s.twinReady && dx > 121.0f && s.frontFrames >= 4U &&
        run.distance - s.lastWing > 18.0f) {
        if (s.phaseStart >= 65.0f && (!row.seen || row.rearCross)) run.crosses = inc(run.crosses);
        rejoin();
        return;
    }
    if (!front) resolveMissingFront(ext, dx);
    else traceBranch(inn, ext, leaving, dx);
}

static void follow(void);

/* 直道断线时用进入前的平均航向跨越。长距离容差只给稳定直道，
   同时受编码器、时间和方向限制，不按地图位置触发。 */
static void beginBridge(int straight)
{
    s.bridgeStraight = (uint8_t)straight;
    s.whiteLimit = straight ? cfg.tune.gap : smaller(cfg.tune.gap, 155.0f);
    if (straight && recentStraight())
        s.whiteYaw = run.yaw + clip(s.straightYaw - run.yaw, -0.19f, 0.19f);
    else s.whiteYaw = straight ? run.yaw + clip(0.75f * (s.meanYaw - run.yaw), -0.060f, 0.060f) : run.yaw;
    /* 进断路前短暂纠偏会让最新一帧航向失真。最近没有稳定朝向时，
       综合长短两段窄线的平均航向，并限制一次能改变的方向。 */
    if (sprint() && straight && !recentStraight() && s.linedUp) {
        float yaw = s.axisYaw + clip(s.meanYaw - s.axisYaw, -0.045f, 0.045f);
        s.whiteYaw = run.yaw + clip(yaw - run.yaw, -0.145f, 0.145f);
    }
    phase(PH_BRIDGE);
    command(smaller(straightSpeed(), 205.0f), hold(s.whiteYaw));
}

static void bridge(void)
{
    float dx = travel();
    int live = run.mask && !bar(run.mask);
    if (s.bridgeStraight && !run.inRing && s.stable && dx <= 25.0f && faster() &&
        ((run.mask & 17U) == 16U || (run.mask & 17U) == 1U) &&
        (core(run.mask) || ((run.mask & 1U) ? (run.mask & 8U) : (run.mask & 2U)))) {
        /* 短反光可能刚好遮住斜边前的中线。恢复时若已分成两束，
           先观察路口，不能直接恢复高速巡线。 */
        startScan((run.mask & 1U) ? 1 : -1);
        scan();
        return;
    }
    if (live && !s.stable) {
        s.firstReturn = run.distance;
        s.returnMs = run.elapsed;
    }
    s.stable = live ? inc(s.stable) : 0U;
    /* 开始、途中和末段统一复核。控制周期有抖动时，几帧可能
       挤在同一小段黑点上；同时核对时间与前进量，不重启白区里程。 */
    if (s.stable >= 2U && (!s.bridgeStraight ||
        (s.stable >= 3U && run.distance - s.firstReturn > 1.3f &&
         run.elapsed - s.returnMs >= (core(run.mask) ? 7U : 13U)))) {
        if (s.firstReturn - s.phaseStart < 13.0f) {
            /* 黑带末端的短闪断不应抹去刚才的直道证据。 */
            phase(PH_FOLLOW);
            if (s.bridgeStraight && dx < 27.0f && !(run.mask & 17U)) {
                s.straightAt = s.phaseStart;
                s.straightYaw = s.whiteYaw;
                s.straightReady = 1U;
            }
            follow();
            return;
        }
        if (dx > 40.0f) run.gaps = inc(run.gaps);
        s.afterGap = dx > 40.0f;
        rejoin();
        return;
    }
    if (dx > s.whiteLimit || age() > 1650U || fabsf(run.yaw - s.whiteYaw) > 0.38f) {
        fail(LOST);
        return;
    }
    command(smaller(straightSpeed(), dx > 98.0f ? 175.0f : 205.0f), hold(s.whiteYaw));
}

/* 整条横线上若最外一路漏黑，先看四路宽度，再看窄线。
   从斜边逐渐合拢的宽线不能作为候选，避免在环岛处提前停车。 */
static int partialStripe(uint8_t b)
{
    /* 偏着过终点时，外路可能先触发小角度纠偏。另一侧漏读时仍可
       收集四路横线证据，仅在回到发车位置且方向吻合时才允许计圈。 */
    int correcting = faster() && run.phase == PH_CORNER && travel() < 48.0f &&
                     fabsf(run.yaw - s.cornerYaw) < 0.23f;
    if (run.inRing || (run.phase != PH_FOLLOW && run.phase != PH_SCAN && !correcting) ||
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
        if (s.clean >= 8U &&
            (run.distance - s.lastWing > (faster() ? 13.5f : 11.5f) ||
             (faster() && s.partial >= 8U && run.phase == PH_SCAN &&
              s.innerHold >= 3U && b == inner(s.side) && run.distance - s.lastWing > 7.0f))) {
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
    /* 刚出上一弯就斜扫到下一个折角，前排可能短暂全黑。
       后排离开窄线且横线后只余同侧肩线时，再看白区长度决定转向。 */
    if (!b && (s.shoulder >= 3U || (s.shoulder >= 2U && !row.inner &&
        s.turnEnd > 0.0f && run.distance - s.turnEnd < 1.22f * cfg.lead)) &&
        travel() < 1.05f * cfg.lead &&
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
                    s.coastTo = s.phaseStart + cfg.lead + (faster() ? 45.0f : 26.0f);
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
    /* 只在短接续弯里复核相邻内外两路，正常断路继续沿用原判断。 */
    int linked = sprint() && !run.inRing && !s.afterGap && s.ringExitAt <= 0.0f &&
        s.turnEnd > 0.0f && run.distance - s.turnEnd < 2.90f * cfg.lead;
    if (!b) {
        /* 直道末端的细黑点可能连续采到好几帧，按实际扫过的长度剔除。
           前排离线即计白区距离，后排不重置上限。 */
        if (!run.inRing && row.inner && s.tailFrames && !row.cue &&
            (s.lastLine == 3U || s.lastLine == 24U) && s.straightReady &&
            run.distance - s.straightAt < 1.9f * cfg.lead &&
            run.distance - s.edgeStart < 7.2f && fabsf(run.yaw - s.straightYaw) < 0.18f) {
            beginBridge(1);
            return;
        }
        /* 由内扫到最外探头并保持一段距离后才见白，是折线的线尾。
           单帧外路毛刺和内路纠偏仍按断线处理。 */
        if (linked && s.testingWing && (s.lastLine == 3U || s.lastLine == 24U) &&
            run.distance - s.wingAt >= 0.48f * cfg.pitch && run.elapsed - s.innerMs >= 14U) {
            bend(s.lastLine == 3U ? 1 : -1, 1);
            turn();
            return;
        }
        if (s.testingWing && (s.lastLine == 1U || s.lastLine == 16U) &&
            run.distance - s.wingAt >= 0.72f * cfg.pitch &&
            run.elapsed - s.innerMs >= 12U) {
            bend(s.lastLine == 1U ? 1 : -1, 1);
            turn();
            return;
        }
        /* 刚刚还在内侧纠偏时，只在较长窄线、无肩线、长短航向
           基本一致的条件下，才允许沿原方向跨越断口。 */
        if (sprint() && !run.inRing && s.linedUp &&
            run.distance - s.lastOuter > 2.35f * cfg.lead &&
            travel() > 2.45f * cfg.lead && s.ringExitAt <= 0.0f &&
            s.lastLine && !(s.lastLine & 17U) && fabsf(run.yaw - s.axisYaw) < 0.18f &&
            fabsf(s.meanYaw - s.axisYaw) < 0.094f && fabsf(run.yawRate) < 1.72f &&
            fabsf(s.feed) < 0.95f) {
            beginBridge(1);
            return;
        }
        if ((recentStraight() && (s.testingWing || run.distance - s.lastOuter > 0.70f * cfg.lead)) ||
            (s.testingWing && !run.inRing && row.inner &&
             (s.straightMm > 0.65f * cfg.lead || (travel() > 3.0f * cfg.lead && s.linedUp)) &&
             run.distance - s.wingAt < 7.0f && fabsf(run.yaw - s.axisYaw) < 0.15f)) {
            beginBridge(1);
            return;
        }
        if (!run.inRing && s.linedUp && s.straightMm >= 0.76f * cfg.lead &&
            run.distance - s.lastOuter > 0.70f * cfg.lead &&
            fabsf(run.yawRate) < 0.95f && fabsf(run.yaw - s.meanYaw) < 0.106f) {
            beginBridge(1);
            return;
        }
        /* 车头向线内纠偏时，内侧单路与中心之间可能有短白隙。
           短距保持小幅纠偏，不把内侧信号直接升级为直角转向。 */
        if (s.innerHold >= 3U && run.distance - s.lastBlack < 18.0f &&
            run.elapsed - s.whiteMs < 130U) {
            int side = s.lastLine == 2U ? 1 : -1;
            command(bendSpeed(), 0.53f * side - 0.16f * run.yawRate);
            return;
        }
        /* 已经在环内，沿反方向轻纠偏时的短白区不代表反向折角。
           后排还压着窄线时保留来向，等同侧线束接回来再判断下一条边。 */
        if (run.inRing && s.edgeSide == -s.ringSide && row.inner &&
            run.ringTurn < 290.0f && run.distance - s.lastEdge < 24.0f &&
            run.distance - s.lastBlack < 0.4f * ROW_GAP_MM &&
            run.elapsed - s.whiteMs < 145U && !(s.lastLine & 17U)) {
            command(ringSpeed(), hold(s.meanYaw));
            return;
        }
        if (run.distance - s.lastEdge < 24.0f && s.edgeSide) {
            bend(s.edgeSide, 0);
            turn();
        } else {
            beginBridge(0);
        }
        return;
    }
    if (!(b & 17U)) {
        if (s.testingWing && recentStraight() &&
            (core(b) || run.distance - s.wingAt < (sprint() ? 0.57f : 0.88f) * cfg.pitch))
            s.lastOuter = s.outerBefore;
        s.testingWing = 0U;
    }
    if (b & 17U) {
        int side = (b & 1U) ? 1 : -1;
        /* 圆弧上同一侧内外两路连续见线时保留已有的曲率和轮速。
           变为外侧单路、横线或白区时，仍交给弯角和岔口逻辑。 */
        if (faster() && !run.inRing && b == (outer(side) | inner(side)) &&
            s.feed * side > 0.32f && s.lastRate * side > 0.43f &&
            run.yawRate * side > 0.25f && run.distance - s.lastCenter > 8.0f) {
            cruise();
            return;
        }
        /* 从内路移至同侧外路，留几毫米排除断口边缘的外路毛刺。
           同时还有中路或对侧探头时立刻进入原有的路口判断。 */
        if ((recentStraight() || (row.bits == 6U && s.linedUp && !run.inRing &&
             travel() > 2.2f * cfg.lead && s.straightMm > 0.65f * cfg.lead &&
             fabsf(run.yaw - s.axisYaw) < 0.145f && fabsf(run.yawRate) < 0.95f)) &&
            (run.distance - s.lastCenter > 7.0f ||
             (sprint() && (b & inner(side)) && fabsf(run.yawRate) < 0.66f &&
              s.straightMm > 1.65f * cfg.lead)) &&
            !(b & (4U | inner(-side) | outer(-side)))) {
            if (!s.testingWing) {
                s.wingAt = run.distance;
                /* 先向一侧偏航、内路持续回正，才给同向外路较长的消抖。
                   直角处车头原本朝前，此时只允许很短的毛刺。 */
                s.testingWing = ((run.yaw - s.straightYaw) * side < -0.052f &&
                    s.farFrames >= 3U && s.lastRate * side > 0.36f && (b & inner(side))) ? 2U : 1U;
            }
            /* 从内路连续移到同侧外路，跨过一整个探头间距并持续只剩外路，
               是快速弯道的出线过程。短暂擦过断口的外路仍然只保持航向。 */
            if (s.testingWing == 2U && b == outer(side) && run.elapsed - s.innerMs >= 12U &&
                run.distance - s.wingAt >= cfg.pitch) s.testingWing = 1U;
            if (run.distance - s.wingAt < (s.testingWing == 2U ? 1.22f : 0.56f) * cfg.pitch) {
                command(bendSpeed(), s.lastRate);
                return;
            }
        }
        s.testingWing = 0U;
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

/* 纠偏途中也可能遇到分离的两条线。先转入观察态，等合拢和再分叉，
   不允许在直角或已进环时将单侧黑线直接认成环岛。 */
static void scanWhileCorrecting(void)
{
    float swept;
    if (!sprint() || run.inRing || run.phase != PH_CORNER || s.sharp || s.wide) return;
    swept = fabsf(run.yaw - s.cornerYaw);
    if (travel() < 1.5f * cfg.lead && !bar(run.mask) &&
        distinctTracks(run.mask, -s.side) && (run.mask & outer(-s.side)) &&
        (run.mask & inner(s.side)) && !(run.mask & outer(s.side)) &&
        swept < 0.28f && fabsf(run.yawRate) < 1.15f)
        startScan(-s.side);
    else if (s.ringExitAt <= 0.0f && (run.mask == 5U || run.mask == 20U) &&
             swept < 0.40f && fabsf(run.yawRate) < 1.70f)
        startScan((run.mask & 1U) ? 1 : -1);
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
    observeRear(f);
    s.hasOffset = f->weighted == 1U && f->offsetQ8 >= -512 && f->offsetQ8 <= 512;
    s.measuredOffset = s.hasOffset ? cfg.pitch * (f->offsetQ8 / 256.0f) : 0.0f;
    if (!run.mask || (run.mask & 17U) || run.phase != PH_FOLLOW) s.integral = 0.0f;
    if (run.mask) {
        if (run.mask != s.lastLine || run.elapsed - s.whiteMs > 14U) s.innerMs = run.elapsed;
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
    if (run.mask & 17U) {
        if (!s.testingWing) s.outerBefore = s.lastOuter;
        s.lastOuter = run.distance;
    }
    scanWhileCorrecting();
    /* 后排仍在来线上时，按 2 kHz 实际覆盖宽度排除断口边缘的毛刺。
       不由单路外点、单个主循环帧数或地图距离决定转向。 */
    if (!run.mask && !run.inRing && row.inner && run.speed > 520.0f && !s.wide && !f->sawStripe &&
        (run.phase == PH_FOLLOW || (run.phase == PH_SCAN && travel() < 44.0f && !s.splitFrames)) &&
        fabsf((float)f->shoulder) * run.speed > 14300.0f) {
        s.tailFrames = 0U;
        bend(f->shoulder > 0 ? 1 : -1, 1);
    } else nextShoulder(run.mask);
    if (run.inRing) {
        if (rearExit()) chooseFork(1);
    } else if (rearBranch() || shiftedBranch()) chooseFork(0);
    /* 高速时一条横线可能只覆盖一次主循环，TIM2 已经连续见全黑至少 2 ms。
       前一拍在跟线或刚开始扫描才允许快速穿越，环内仍按分支逻辑。 */
    if (across(run.mask) || (f->sawStripe && faster() && !run.inRing &&
        run.phase != PH_FORK && run.phase != PH_ROLL &&
        ((run.phase == PH_FOLLOW && run.speed > 540.0f) || Lap_Approaching()))) {
        int overlap;
        if (!s.wide) { s.blackAt = run.distance; s.blackMs = run.elapsed; }
        s.wide = inc(s.wide);
        if (faster() && s.wide == 1U && ((s.leftHits >= 2U && s.rightHits >= 2U) ||
            (f->sawStripe && !run.inRing && run.speed > 510.0f &&
             (run.phase == PH_FOLLOW || (run.phase == PH_SCAN && travel() < 28.0f))))) s.wide = 2U;
        if (run.distance - s.blackAt > 66.0f || run.elapsed - s.blackMs > 680U) {
            fail(BLACK);
            return run.result;
        }
        /* 确认过连续双线后，极短的全黑可能只是两线重叠。
           暂缓记十字，仍照常累计全黑距离和时间并执行保护。 */
        overlap = approachSplit() && run.distance - s.blackAt < 0.45f * cfg.pitch &&
                  run.elapsed - s.blackMs < 65U;
        /* 回接点时两条斜线与主线重叠，可能瞬间全黑。
           先前已在对侧见到汇入边才能选出口，入口和环内不记横线。 */
        if (s.wide >= 2U && run.phase == PH_SCAN && run.inRing &&
            s.side == -s.ringSide && nearExit() &&
            s.wingFrames >= 6U && travel() > 22.0f) {
            chooseFork(1);
        } else if (!overlap && (s.wide >= 2U || !Drive_Tracking()) &&
                   run.phase != PH_BAR && run.phase != PH_ROLL && run.phase != PH_FORK) {
            s.consumed = s.barSeen = s.shoulder = 0U;
            if (run.phase != PH_SCAN) s.approachYaw = run.yaw;
            phase(PH_BAR);
        }
    } else if (s.wide == 1U && run.mask) {
        /* 终点横线上有反光时，完整的两拍之间可能相隔数毫米。
           只在近起点且中央仍然压黑时延长窗口，绝不凭里程直接停车。 */
        uint32_t elapsed = run.elapsed - s.blackMs;
        float span = run.distance - s.blackAt;
        if ((elapsed >= 27U || span >= 5.0f) &&
            !(faster() && !run.inRing && core(run.mask) && elapsed < 45U &&
              span < 15.0f && Lap_Approaching())) s.wide = 0U;
    } else s.wide = 0U;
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
        checkEntry();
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
    case PH_CORNER:
        if (s.checkBranch && !s.sharp && travel() < 22.0f &&
            fabsf(run.yaw - s.cornerYaw) < 0.12f && core(run.mask) &&
            (run.mask & outer(s.side))) {
            startScan(s.side);
            scan();
        } else turn();
        break;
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
