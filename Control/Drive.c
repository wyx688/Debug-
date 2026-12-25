#include "Drive.h"
#include <math.h>
#include <string.h>

typedef struct {
    int32_t calibration;
    int8_t sign;
    float integral, filtered, previousPwm, predicted, load;
    uint32_t lastPulse;
} Wheel;

static struct {
    Wheel left, right;
    uint8_t tracking;
    uint32_t lastMotion, pivotAt, reverseAt;
    uint8_t pivotIndex;
    int8_t innerSide;
    float requested, rate, encRate, lastRate, maxDistance;
    float headroom, acceleration;
} drive;

static float clip(float v, float low, float high)
{
    return v < low ? low : (v > high ? high : v);
}

void Drive_Reset(void) { memset(&drive, 0, sizeof(drive)); }

/* 继承起步时的 PWM，左右轮辨向之前保持同向。 */
void Drive_ObserveStart(int16_t left, int16_t right)
{
    drive.left.previousPwm = left;
    drive.right.previousPwm = right;
}
uint8_t Drive_Tracking(void) { return drive.tracking; }

static float travel(Wheel *w, int ticks, const Setup *cfg, float dt, uint32_t time)
{
    float mm;
    if (!w->sign) {
        if (w->previousPwm <= 0.0f) { w->calibration = 0; return 0.0f; }
        w->calibration += ticks;
        if (w->calibration >= 8) w->sign = 1;
        if (w->calibration <= -8) w->sign = -1;
    }
    if (ticks) w->lastPulse = time;
    mm = (w->sign ? (float)(ticks * w->sign) : fabsf((float)ticks)) * cfg->mmTick;
    w->filtered += dt / (0.017f + dt) * (mm / dt - w->filtered);

    /* 用前馈标定值预测轮速。只在中速区慢慢估计各自的负载，
       避免将起步、堵转、饱和或某一帧计数量化误差当成电机偏慢。 */
    w->predicted += dt / (0.067f + dt) *
        (clip(w->previousPwm * MM_S_PER_PWM, -700.0f, 700.0f) - w->predicted);
    if (time > 130U && w->predicted >= 160.0f && w->predicted < 658.0f &&
        w->filtered > 110.0f) {
        float estimate = clip((w->predicted - w->filtered) / w->predicted, -0.28f, 0.43f);
        w->load += dt / (0.85f + dt) * (estimate - w->load);
    }
    return mm;
}

Result Drive_Sense(const Frame *f, Report *r, const Setup *cfg, float dt)
{
    float dl, dr, measured, maxStep;
    uint32_t time = r->elapsed;
    maxStep = 2100.0f * dt + 2.0f;
    if (fabsf((float)f->leftTicks * cfg->mmTick) > maxStep ||
        fabsf((float)f->rightTicks * cfg->mmTick) > maxStep) return DRIVE_FAULT;
    dl = travel(&drive.left, f->leftTicks, cfg, dt, time);
    dr = travel(&drive.right, f->rightTicks, cfg, dt, time);
    r->signsReady = (uint8_t)(drive.left.sign != 0 && drive.right.sign != 0);
    r->leftSpeed = drive.left.filtered;
    r->rightSpeed = drive.right.filtered;
    r->speed = (r->leftSpeed + r->rightSpeed) * 0.5f;
    if (r->speed > r->peakSpeed) r->peakSpeed = r->speed;
    r->distance += (dl + dr) * 0.5f;
    /* 允许直角弯内轮短暂反转，不允许整车里程持续倒退。 */
    if (r->distance > drive.maxDistance) drive.maxDistance = r->distance;
    if (drive.maxDistance - r->distance > 7.0f) return DRIVE_FAULT;
    drive.encRate = (r->leftSpeed - r->rightSpeed) / cfg->track;
    r->gyroGood = (uint8_t)(f->gyroValid && fabsf(f->gyro) < 15.0f);
    if (r->gyroGood) {
        /* 航向以陀螺为主。差速只在一小段范围内修正，避免轮胎打滑积分进航向。 */
        measured = f->gyro + 0.16f * clip(drive.encRate - f->gyro, -1.3f, 1.3f);
    } else {
        if (r->gyroMisses != 65535U) ++r->gyroMisses;
        measured = drive.encRate * WHEEL_YAW_FACTOR;
    }
    r->wheelStep = (dl - dr) / cfg->track;
    r->imuStep = r->gyroGood ? f->gyro * dt : r->wheelStep * WHEEL_YAW_FACTOR;
    r->yaw += (measured + drive.lastRate) * 0.5f * dt;
    drive.lastRate = measured;
    r->yawRate += dt / (0.005f + dt) * (measured - r->yawRate);
    if (fabsf(r->yawRate) > 10.0f || r->speed > 1500.0f || r->speed < -220.0f)
        return DRIVE_FAULT;

    if (f->leftTicks || f->rightTicks) drive.lastMotion = time;
    /* 内轮在直角允许几乎静止，此时只监测有明显驱动指令的车轮。 */
    if (!drive.tracking) {
        if (!r->signsReady && r->distance > 35.0f) return NO_ENCODER;
        return time <= LAUNCH_TIMEOUT_MS ? RUN : NO_ENCODER;
    }
    {
        float diff = r->aimW * cfg->track * 0.5f;
        int tight = r->phase == PH_CORNER || r->phase == PH_FORK;
        if (fabsf(drive.left.previousPwm) < 145.0f ||
            (tight && fabsf(r->aimV + diff) < 145.0f)) drive.left.lastPulse = time;
        if (fabsf(drive.right.previousPwm) < 145.0f ||
            (tight && fabsf(r->aimV - diff) < 145.0f)) drive.right.lastPulse = time;
    }
    if (time - drive.lastMotion > 220U ||
        time - drive.left.lastPulse > 250U || time - drive.right.lastPulse > 250U)
        return NO_ENCODER;
    return RUN;
}

/* 左右各一套前馈 + PI。限积分，电机饱和时不继续增加同向积分。
 * 调速与转向分开，出弯不会把上一个转向的积分带到长直道。 */
static int16_t wheelPI(Wheel *w, float ref, float accel, float trim, float dt, float low, float high, int smooth)
{
    float error = ref - w->filtered;
    float p, pwm, ff;
    /* 巡线加速时，反馈尚未跟上。放缓正向积分，避免已到目标仍持续加力。 */
    float ki = smooth && accel > 180.0f && error > 0.0f ? 2.0f : 7.6f;
    /* 偏差超过 4.5% 才补偿，调整前馈系数，仍受 PWM 上限和斜率限制。 */
    float factor = clip((w->load - 0.045f) * 1.18f, 0.0f, 0.29f);
    ff = ref / (MM_S_PER_PWM * (1.0f - factor)) + clip(accel * 0.024f, -120.0f, 92.0f);
    p = ff + 1.14f * error + w->integral + trim;
    if ((p < high || error < 0.0f) && (p > low || error > 0.0f))
        w->integral = clip(w->integral + ki * error * dt, -155.0f, 155.0f);
    if (fabsf(ref) < 70.0f) w->integral *= 0.935f;
    /* 巡线时平滑脉冲计数带来的小幅跳变，急转、过接点和停车直接响应。 */
    if (smooth) p = w->previousPwm + dt / (0.012f + dt) * (p - w->previousPwm);
    pwm = clip(p, w->previousPwm - 24000.0f * dt, w->previousPwm + 24000.0f * dt);
    w->previousPwm = clip(pwm, low, high);
    return (int16_t)w->previousPwm;
}

void Drive_Output(Report *r, const Setup *cfg, float dt, float speed, float omega)
{
    float diff, change, trim, minPwm, accel;
    int quick = cfg->tune.cruise >= BOOST_MIN_MM_S && r->gyroGood;
    int sprint = quick && cfg->tune.cruise >= SPRINT_MIN_MM_S;
    int extended = cfg->tune.custom && cfg->tune.cruise > SPRINT_MIN_MM_S;
    float slew = sprint ? 215.0f : (quick ? 150.0f : 110.0f);
    int smooth = quick && r->phase == PH_FOLLOW && fabsf(omega) < 1.96f;
    float peak = quick ? 685.0f : 500.0f;
    float ceiling = cfg->tune.custom ? 10.0f * cfg->tune.pwm : 820.0f;
    float span = ceiling / 820.0f;
    /* 只在允许提速的巡线段为外轮增加余量。600 mm/s 时仍保留原来 85 mm/s
       的差速余量，环岛、转弯、过断线及 MPU 失效时不抬高单轮上限。 */
    if (quick && extended && r->phase == PH_FOLLOW && !r->inRing)
        peak += clip(speed - SPRINT_MIN_MM_S, 0.0f, cfg->tune.cruise - SPRINT_MIN_MM_S);
    if (cfg->tune.custom && speed > cfg->tune.cruise) speed = cfg->tune.cruise;
    if (!r->gyroGood && speed > STEADY_CRUISE_MM_S) speed = STEADY_CRUISE_MM_S;
    if (!drive.tracking) {
        /* 同步起步指令，在确认编码器方向后再进入双轮闭环。 */
        r->leftPwm = (int16_t)drive.left.previousPwm;
        r->rightPwm = (int16_t)drive.right.previousPwm;
        drive.requested = clip(r->speed + 24.0f, 85.0f, 300.0f);
        r->aimV = drive.requested;
        r->aimW = 0.0f;
        if (r->signsReady && r->distance >= ACQUIRE_MM &&
            r->leftPwm > 0 && r->rightPwm > 0)
            drive.tracking = 1U;
        return;
    }
    /* 电池偏弱时若一侧占空比长期顶到上限，直行会失去差速余量。
       根据两轮反馈慢慢收低巡航速度，拐弯结束后仍保留这个估计。 */
    if (quick && r->phase == PH_FOLLOW && speed > 255.0f) {
        float limit = cfg->tune.cruise;
        if (drive.headroom <= 0.0f) drive.headroom = limit;
        if (r->speed > 200.0f && drive.requested > r->speed + 34.0f &&
            (drive.left.previousPwm > 690.0f * span || drive.right.previousPwm > 690.0f * span) &&
            fabsf(omega) < 0.85f) {
            drive.headroom -= 725.0f * dt;
        } else if (r->speed > 210.0f && drive.requested > r->speed - 10.0f &&
            (drive.left.previousPwm > 762.0f * span || drive.right.previousPwm > 762.0f * span))
            drive.headroom -= 510.0f * dt;
        else if (drive.left.previousPwm < 648.0f * span && drive.right.previousPwm < 648.0f * span)
            drive.headroom += 50.0f * dt;
        drive.headroom = clip(drive.headroom, 245.0f, limit);
        speed = clip(speed, 0.0f, drive.headroom);
    }
    /* 高速直行时尽早减速。恢复直线时限制加速度，给回正留出距离。 */
    if (extended) {
        /* 收回提速时不能让内部速度斜坡继续积在上限以上。 */
        float allowed = r->gyroGood ? peak : (float)STEADY_CRUISE_MM_S;
        if (drive.requested > allowed) drive.requested = allowed;
    }
    if (quick) {
        float up = cfg->tune.cruise >= FAST_MIN_MM_S ? 2150.0f : 1650.0f;
        /* 只在巡航加速末段逐渐减小斜率，抵消轮速反馈和电机的滞后。
           进入斜线和直角的减速仍即时响应。 */
        if (r->phase == PH_FOLLOW && speed > 305.0f)
            up = clip(12.0f * (speed - drive.requested), 135.0f, up);
        change = clip(speed - drive.requested, -5250.0f * dt, up * dt);
    } else {
        change = clip(speed - drive.requested, -1850.0f * dt, 850.0f * dt);
    }
    drive.requested += change;
    accel = change / dt;
    /* 直道与圆弧上的小调速只用平滑的加速度前馈。遇到岔口立即减速。 */
    if (quick && r->phase == PH_FOLLOW) {
        drive.acceleration += dt / (0.035f + dt) * (accel - drive.acceleration);
        accel = drive.acceleration * 0.48f;
    } else drive.acceleration = 0.0f;
    /* 快速档较早撤销出弯差速，轮速和 PWM 仍由原来的限幅器约束。 */
    drive.rate += clip(omega - drive.rate, -slew * dt, slew * dt);
    diff = clip(drive.rate * cfg->track * 0.5f, -475.0f, 475.0f);
    speed = clip(drive.requested, 0.0f, peak - fabsf(diff));
    r->aimV = speed;
    r->aimW = drive.rate;

    /* 陀螺只阻尼当前角速度误差。直线居中时无旧航向积分回拉。 */
    trim = r->gyroGood ? clip(0.0026f * cfg->tune.damping * (drive.rate - r->yawRate) * cfg->track * 0.5f,
                              -64.0f, 64.0f) : 0.0f;
    /* 实际转速已超过请求时及时回正，避免沿用上一拍的平滑输出。 */
    if (sprint && r->phase == PH_FOLLOW &&
        fabsf(r->yawRate) > 0.64f && (r->yawRate - drive.rate) * r->yawRate > 0.0f) {
        trim = clip(trim * 1.53f, -74.0f, 74.0f);
        smooth = 0;
    }
    /* 使用两轮实测半差补偿电机滞后，转向修正以相反符号加在两侧。
       合并陀螺阻尼后每轮最多修正 128 PWM，不扩大反转的许可范围。 */
    if (sprint && (r->phase == PH_CORNER || r->phase == PH_FOLLOW)) {
        float differential = 0.5f * (r->leftSpeed - r->rightSpeed);
        float assist = clip((diff - differential) * 0.713f, -78.0f, 78.0f);
        trim = clip(trim + assist, -128.0f, 128.0f);
    }
    /* 只给本次转弯的内轮反向 PWM。离开弯道即撤销许可，
       弯中短暂断续共用同一个时间窗，灰度抖动不会重复续期。 */
    if (r->phase != PH_CORNER || drive.pivotIndex != r->bends) {
        drive.pivotIndex = r->bends;
        drive.innerSide = 0;
    }
    minPwm = 0.0f;
    if (r->phase == PH_CORNER && fabsf(diff) > 20.0f) {
        if (!drive.innerSide && omega * diff > 0.0f && (speed - fabsf(diff) < 115.0f || fabsf(omega) > 2.50f)) {
            drive.innerSide = omega > 0.0f ? 1 : -1;
            drive.pivotAt = r->elapsed;
            drive.reverseAt = 0U;
        }
        if (diff * drive.innerSide > 0.0f) {
            float inner = drive.innerSide > 0 ? r->rightSpeed : r->leftSpeed;
            /* 轮速过零后最多允许 665 ms 的反向指令，连同制动最多 835 ms。
               两个时限取先到者，最后 135 ms 逐步撤掉反向 PWM。 */
            float remain = 835.0f - (float)(r->elapsed - drive.pivotAt);
            if (!drive.reverseAt && inner < -12.0f) drive.reverseAt = r->elapsed;
            if (drive.reverseAt) {
                float back = 665.0f - (float)(r->elapsed - drive.reverseAt);
                if (back < remain) remain = back;
            }
            minPwm = (quick ? -255.0f : -200.0f) * clip(remain / 135.0f, 0.0f, 1.0f);
        }
    }
    r->leftPwm  = wheelPI(&drive.left,  speed + diff, accel, trim, dt, diff < 0.0f ? minPwm : 0.0f, ceiling, smooth);
    r->rightPwm = wheelPI(&drive.right, speed - diff, accel, -trim, dt, diff > 0.0f ? minPwm : 0.0f, ceiling, smooth);
}
