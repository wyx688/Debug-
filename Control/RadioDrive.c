#include "RadioDrive.h"
#include "CarBoard.h"
#include "Encoder.h"
#include "TrackImu.h"
#include "Motor.h"
#include "LineRun.h"
#include <math.h>
#include <string.h>

#define RADIO_PERIOD_MS 5U
#define BRAKE_MS 100U
#define MAX_V 420.0f
#define MAX_REVERSE 175.0f
#define MAX_YAW 2.80f

typedef struct {
    int8_t polarity;
    int16_t evidence;
    uint32_t lastPulse;
    float speed, ref, integral;
} Axis;
typedef struct {
    uint32_t at;
    uint16_t seq;
    uint8_t valid;
} Echo;

static Report ride;
static Axis left, right;
static Echo sent[4];
static uint8_t ticket, braking, helping;
static int8_t x, y;
static uint32_t opened, brakeAt, blackAt;
static volatile uint16_t lease;
static volatile uint8_t expired;

static float bound(float v, float lo, float hi) {return v < lo ? lo : (v > hi ? hi : v);}
static float smaller(float a, float b) {return a < b ? a : b;}

/* 1 ms 硬件时基独立撤销输出。主循环受显示、串口或 MPU 阻塞也不会续控。 */
void RadioDrive_Tick1ms(void)
{
    if (lease && (--lease == 0U || Bluetooth_StopPending())) {
        lease = 0U;
        expired = 1U;
        Motor_ShortBrake();
    }
}

void RadioDrive_Exit(void)
{
    lease = 0U;
    Motor_Stop();
    ticket = expired = braking = helping = 0U;
    memset(&ride, 0, sizeof(ride));
    memset(sent, 0, sizeof(sent));
}

void RadioDrive_Enter(uint32_t now)
{
    RadioDrive_Exit();
    opened = now;
    Encoder_Clear();
}

const Report *RadioDrive_Report(void) {return &ride;}

uint8_t RadioDrive_Flags(uint32_t now)
{
    uint8_t flags = RC_MODE;
    if (ride.result == RUN) {
        if (helping) flags |= RC_ASSIST;
        if (y < 0) flags |= RC_REVERSE;
    } else if (!braking && (TrackImu_Status(now) != TRACK_IMU_CALIBRATING || now - opened >= 1600U))
        flags |= RC_READY;
    return flags;
}

/* 只承认最近实际入队的遥测序号。每次停车都作废上次按压的所有序号。 */
void RadioDrive_Published(uint16_t seq, uint32_t now, uint8_t flags)
{
    if (ride.result != RUN && !(flags & RC_READY)) return;
    sent[3] = sent[2]; sent[2] = sent[1]; sent[1] = sent[0];
    sent[0].seq = seq; sent[0].at = now; sent[0].valid = 1U;
}

static int fresh(uint16_t seq, uint32_t now)
{
    unsigned i;
    for (i = 0; i < 4U; ++i)
        if (sent[i].valid && seq == sent[i].seq && now - sent[i].at <= 520U) return 1;
    return 0;
}

static void stop(uint32_t now, Result why)
{
    lease = 0U;
    ticket = expired = helping = 0U;
    memset(sent, 0, sizeof(sent));
    if (ride.result != RUN) return;
    Motor_ShortBrake();
    braking = 1U;
    brakeAt = now;
    ride.elapsed = now - ride.start;
    ride.result = why;
    ride.leftPwm = ride.rightPwm = 0;
    ride.aimV = ride.aimW = 0.0f;
}

static void begin(uint32_t now, uint8_t id)
{
    /* 同一次 K3 操作累计实际行驶时间与里程，按键间停留不计时。 */
    uint32_t accumulated = ride.elapsed;
    float distance = ride.distance;
    memset(&ride, 0, sizeof(ride));
    ride.elapsed = accumulated;
    ride.distance = distance;
    memset(&left, 0, sizeof(left));
    memset(&right, 0, sizeof(right));
    Encoder_Clear();
    ride.result = RUN;
    ride.start = now - accumulated;
    ride.lastTime = left.lastPulse = right.lastPulse = blackAt = now;
    ticket = id;
    expired = 0U;
}

/* 每次按下独立识别两轮计数方向，支持从倒车或原地转向起步。 */
static int sense(Axis *a, int ticks, int16_t last, float dt, uint32_t now)
{
    float mm = ticks * NOMINAL_MM_TICK;
    if (fabsf(mm) > 2100.0f * dt + 2.0f) return 0;
    if (ticks || fabsf(a->ref) < 80.0f) a->lastPulse = now;
    if (!a->polarity && (last > 35 || last < -35)) {
        a->evidence += last > 0 ? ticks : -ticks;
        if (a->evidence >= 6) a->polarity = 1;
        if (a->evidence <= -6) a->polarity = -1;
    }
    if (a->polarity) mm *= a->polarity;
    else mm = last < 0 ? -fabsf(mm) : fabsf(mm);
    a->speed += dt / (0.026f + dt) * (mm / dt - a->speed);
    return fabsf(a->speed) < 1500.0f;
}

/* 轮速前馈与小幅 PI。起步和切换方向按斜率变化，停车绕过这条斜坡。 */
static int16_t drive(Axis *a, float ref, float dt, float cap)
{
    float e, out;
    a->ref += bound(ref - a->ref, -2800.0f * dt, 2800.0f * dt);
    if (fabsf(a->ref) < 12.0f) { a->integral = 0.0f; return 0; }
    e = a->ref - a->speed;
    if (a->ref * a->integral < 0.0f) a->integral = 0.0f;
    if (a->polarity) a->integral = bound(a->integral + e * dt * 3.0f, -70.0f, 70.0f);
    out = a->ref / MM_S_PER_PWM + 0.53f * e + a->integral;
    if (a->ref < 0.0f) return (int16_t)bound(out, -smaller(cap, 235.0f), 0.0f);
    return (int16_t)bound(out, 0.0f, cap);
}

static void control(uint32_t now)
{
    uint32_t step = now - ride.lastTime, irq;
    const TrackParameters *t = TrackSettings_Get();
    float dt, v, w, offset, correction, limit, cap, half;
    Encoder_Sample_t enc;
    TrackImuSample gyro;
    Frame f;
    if (step < RADIO_PERIOD_MS) return;
    if (step > LOOP_TIMEOUT_MS) { stop(now, TIMING); return; }
    if (step > ride.maxStep) ride.maxStep = (uint16_t)step;
    ride.lastTime = now;
    ride.elapsed = now - ride.start;
    dt = step * 0.001f;
    enc = Encoder_GetSampleAndClear();
    gyro = TrackImu_GetSample();
    LineRun_ReadHistory(&f);
    if (!sense(&left, enc.LeftDelta, ride.leftPwm, dt, now) ||
        !sense(&right, enc.RightDelta, ride.rightPwm, dt, now)) { stop(now, DRIVE_FAULT); return; }
    if (now - left.lastPulse > 280U || now - right.lastPulse > 280U) {stop(now, NO_ENCODER);return;}
    ride.signsReady = left.polarity && right.polarity;
    ride.gyroGood = gyro.valid && now - gyro.at <= 36U;
    ride.mask = f.bits;
    ride.leftSpeed = left.speed; ride.rightSpeed = right.speed;
    ride.speed = 0.5f * (left.speed + right.speed);
    ride.distance += fabsf(ride.speed) * dt;
    ride.yawRate = ride.gyroGood ? -gyro.yawMilliDegreesPerSec * (0.001f * DEG_TO_RAD)
                                  : (left.speed - right.speed) / WHEEL_TRACK_MM;
    if (!ride.gyroGood && ride.gyroMisses < 65535U) ++ride.gyroMisses;
    ride.yaw += ride.yawRate * dt;
    if (f.bits) blackAt = now;
    /* 五路窄线重心与自动巡线共用。横线、分叉、全白、倒车及原地转向都不猜方向。
     * 明确打方向时优先听从驾驶者，微调也不会被传感器反向覆盖。 */
    offset = f.weighted ? f.offsetQ8 / 256.0f : 0.0f;
    ride.error = offset * SENSOR_PITCH_MM;
    limit = smaller(t->cruise, ride.gyroGood ? MAX_V : 260.0f);
    if (now - blackAt > 65U) limit = smaller(limit, 190.0f);
    v = y * 0.01f * (y < 0 ? MAX_REVERSE : limit);
    w = x * (0.01f * MAX_YAW);
    correction = 0.0f;
    if (y >= 12 && fabsf((float)x) < 36.0f && fabsf(offset) > 0.25f) {
        float side = offset > 0.0f ? 1.0f : -1.0f;
        /* 中心和相邻两点同时压线时只微调。单侧持续压线时保留圆弧需要的差速。 */
        float mag = fabsf(offset);
        float amount = mag <= 0.5f ? (mag - 0.25f) * 1.20f : 0.30f + (mag - 0.50f) * 1.62f;
        if (ride.gyroGood && ride.yawRate * side > 0.0f) amount -= 0.26f * side * ride.yawRate;
        if (w * side >= 0.0f)
            correction = side * bound(amount, 0.0f, 1.60f) * (1.0f - fabsf((float)x) / 36.0f);
    }
    /* 数字探头在一格/半格间跳变时，仅平滑同侧的辅助量。回中或无效立即撤销。 */
    if (x == 0 && ride.aimW * correction > 0.0f)
        correction = ride.aimW + (correction - ride.aimW) * dt / (0.018f + dt);
    helping = fabsf(correction) > 0.015f;
    w += correction;
    /* 外侧偏差越大，越早留出纠偏余量。重新压回中线时平滑恢复，不突然加速。
     * 只限制前进辅助，手动转向、后退和刹车不经过这段。 */
    if (y >= 12 && x == 0) {
        if (helping)
            v = smaller(v, MAX_V - bound((fabsf(offset) - 0.85f) * 180.0f, 0.0f, 180.0f));
        if (ride.aimV > 0.0f) v = smaller(v, ride.aimV + 680.0f * dt);
    }
    half = w * (0.5f * WHEEL_TRACK_MM);
    if (v > 0.0f) v = smaller(v, 535.0f - fabsf(half));
    if (v < 0.0f) v = -smaller(-v, 295.0f - fabsf(half));
    cap = smaller(460.0f, 10.0f * t->pwm);
    ride.aimV = v; ride.aimW = w;
    ride.leftPwm = drive(&left, v + half, dt, cap);
    ride.rightPwm = drive(&right, v - half, dt, cap);
    /* 超时中断已经制动时，主循环不能把算到一半的旧输出写回。 */
    irq = __get_PRIMASK();
    __disable_irq();
    if (lease && !expired && !Bluetooth_StopPending())
        Motor_SetSpeed(ride.leftPwm, ride.rightPwm);
    __set_PRIMASK(irq);
}

void RadioDrive_Poll(uint32_t now, Bluetooth_Command cmd, const Bluetooth_Input *input)
{
    uint32_t irq, elapsed;
    uint8_t accepted = 0U;
    if (braking && now - brakeAt >= BRAKE_MS) { Motor_Stop(); braking = 0U; }
    if (expired || cmd == BT_STOP) { stop(now, USER_STOP); return; }
    if ((cmd == BT_START || cmd == BT_HOLD) && fresh(input->echo, now)) {
        /* 新按压只能从静止开始。迟到的按下帧不能刷新运行中的看门狗。 */
        if (cmd == BT_START && (RadioDrive_Flags(now) & RC_READY)) {
            begin(now, input->id);
            accepted = 1U;
        } else if (cmd == BT_HOLD && ride.result == RUN && ticket == input->id)
            accepted = 1U;
        if (accepted) {
            x = input->x; y = input->y;
            irq = __get_PRIMASK();
            __disable_irq();
            elapsed = CarBoard_Millis() - input->received;
            if (!expired && elapsed < RC_LEASE_MS && !Bluetooth_StopPending())
                lease = (uint16_t)(RC_LEASE_MS - elapsed);
            __set_PRIMASK(irq);
        }
    }
    if (ride.result == RUN) {
        if (!lease || expired) {stop(now, USER_STOP);return;}
        control(now);
    }
}
