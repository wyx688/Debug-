#include "LineRun.h"
#include "Encoder.h"
#include "TrackImu.h"
#include "Motor.h"
#include "stm32f10x.h"

/* TIM2 每半毫秒调用一次。保留最近 4 ms 的双排电平。
 * 这是数字探头的时间占比，无法反映比较器之前的模拟电压。 */
#define WINDOW 8U
typedef struct {
    uint16_t prev[4], sample[WINDOW], mask;
    uint8_t index, full, stripe, age;
    int8_t wing;
} History;

static volatile History stream;
static uint32_t controlAt, controlPeriod;

#if defined(__ARMCC_VERSION) || defined(__arm__) || defined(__thumb__)
static uint32_t lockSampler(void)
{
    uint32_t saved = __get_PRIMASK();
    __disable_irq();
    return saved;
}
static void unlockSampler(uint32_t saved) { __set_PRIMASK(saved); }
#else
/* 单线程主机模型。 */
static uint32_t lockSampler(void) { return 0U; }
static void unlockSampler(uint32_t saved) { (void)saved; }
#endif

void LineRun_Capture(uint16_t bits)
{
    uint16_t a = bits & 511U, b = stream.prev[0], c = stream.prev[1];
    uint16_t d = stream.prev[2], e = stream.prev[3];
    uint16_t two = (a & b) | (b & c) | (a & c);
    uint8_t k = stream.index, front;
    /* 位置窗用三取二去孤立噪声。元素判读用五取三，单独保留各路。 */
    stream.sample[k] = two;
    stream.index = (k + 1U) & (WINDOW - 1U);
    stream.mask = (a & b & c) | (two & (d | e)) | ((a | b | c) & d & e);
    stream.prev[3] = d;
    stream.prev[2] = c;
    stream.prev[1] = b;
    stream.prev[0] = a;
    /* 跑到 1 m/s 时，主循环可能只见一拍拐角。中断按半毫秒记下
       外侧相邻两点的覆盖时长，消抖允许 2 ms 中断。白区最多保留 16 ms，换边重新累计。 */
    front = stream.mask & 31U;
    if ((front & 19U) == 3U || (front & 25U) == 24U) {
        int sign = (front & 1U) ? 1 : -1;
        int count = sign * stream.wing;
        if (count < 0 || stream.age > 4U) count = 0;
        stream.wing = (int8_t)(sign * (count < 100 ? count + 1 : count));
        stream.age = 0U;
    } else if (stream.age >= (front ? 5U : 32U)) stream.wing = 0;
    else ++stream.age;
    if (front == 31U) {
        if (stream.full < 4U) ++stream.full;
        if (stream.full >= 4U) stream.stripe = 1U;
    } else stream.full = 0U;
}

/* 单个探头或相邻两个探头。全白、宽线、分离的斜边都不能提供重心。 */
static int narrow(uint8_t b)
{
    return b == 1U || b == 2U || b == 4U || b == 8U || b == 16U ||
           b == 3U || b == 6U || b == 12U || b == 24U;
}

/* 非等距后排只在中间两点形成窄线时作连续估计。内外之间隔 26 mm，
 * 两路同时见黑常为分支或横线，不能把两束线的中心当成要走的位置。 */
static int16_t rearOffset(const History *h, uint8_t bits)
{
    int value = 0, weight = 0;
    uint8_t k = h->index, b;
    unsigned i;
    if (bits == 1U) return REAR_OUTER_MM * 256;
    if (bits == 8U) return -REAR_OUTER_MM * 256;
    if (!bits || (bits & 9U)) return 0;
    for (i = 0; i < WINDOW; ++i) {
        k = (k - 1U) & (WINDOW - 1U);
        b = (uint8_t)(h->sample[k] >> 5);
        if (!b || (b & 9U)) break;
        if (b & 2U) { ++value; ++weight; }
        if (b & 4U) { --value; ++weight; }
    }
    if (weight) return (int16_t)(value * (REAR_INNER_MM * 256) / weight);
    return bits == 6U ? 0 : (bits == 4U ? -REAR_INNER_MM * 256 : REAR_INNER_MM * 256);
}

void LineRun_ReadHistory(Frame *f)
{
    History h;
    unsigned i, count = 0U;
    int sum = 0;
    uint8_t k, last;
    uint32_t irq = lockSampler();
    h = stream;
    stream.stripe = 0U;
    unlockSampler(irq);

    f->bits = (uint8_t)(h.mask & 31U);
    f->rear = (uint8_t)(h.mask >> 5);
    f->rearQ8 = rearOffset(&h, f->rear);
    f->sawStripe = h.stripe;
    f->shoulder = h.wing;
    f->weighted = 0U;
    f->offsetQ8 = 0;
    if (!narrow(f->bits)) return;
    k = h.index;
    last = f->bits;
    for (i = 0; i < WINDOW; ++i) {
        uint8_t b;
        k = (k - 1U) & (WINDOW - 1U);
        b = h.sample[k] & 31U;
        /* 遇到不连续帧，丢掉更早的样本，不跨白区和岔路做平均。 */
        if (!narrow(b) || !(b & (last | (last << 1) | (last >> 1)))) break;
        if (b & 16U) { sum -= 2; ++count; }
        if (b &  8U) { --sum; ++count; }
        if (b &  4U) ++count;
        if (b &  2U) { ++sum; ++count; }
        if (b &  1U) { sum += 2; ++count; }
        last = b;
    }
    if (count) {
        f->offsetQ8 = (int16_t)((sum * 256) / (int)count);
        f->weighted = 1U;
    }
}

void LineRun_Ready(void)
{
    Motor_Stop();
    Pilot_Stop(IDLE, 0U);
}

void LineRun_Start(uint32_t now, uint16_t both)
{
    Setup cfg = Pilot_Defaults();
    History init;
    uint16_t pair;
    unsigned i;
    uint32_t irq;
    cfg.tune = *TrackSettings_Auto();
    /* 速度提高后缩短两次判线间的位移，设定低于 440 时保留原来的更新周期。 */
    controlPeriod = cfg.tune.cruise >= FAST_MIN_MM_S ? FAST_PERIOD_MS : CHASSIS_LINE_PERIOD_MS;
    Motor_Stop();
    Encoder_Clear();
    pair = both & 511U;
    for (i = 0; i < WINDOW; ++i) init.sample[i] = pair;
    for (i = 0; i < 4U; ++i) init.prev[i] = pair;
    init.index = init.full = init.stripe = init.age = 0U;
    init.wing = 0;
    init.mask = pair;
    irq = lockSampler();
    stream = init;
    unlockSampler(irq);
    controlAt = now;
    Pilot_Start(&cfg, now, (uint8_t)(pair & 31U));
}

void LineRun_Halt(uint32_t now)
{
    Pilot_Stop(USER_STOP, now);
    Motor_Stop();
}

void LineRun_Poll(uint32_t now)
{
    Frame f;
    Encoder_Sample_t sample;
    TrackImuSample imu;
    const Report *r = Pilot_Report();
    if (r->result != RUN) return;
    if (now - controlAt < controlPeriod) return;
    controlAt += controlPeriod;
    if (now - controlAt >= controlPeriod) controlAt = now;
    sample = Encoder_GetSampleAndClear();
    imu = TrackImu_GetSample();
    f.ms = now;
    f.leftTicks = sample.LeftDelta;
    f.rightTicks = sample.RightDelta;
    LineRun_ReadHistory(&f);
    f.stop = 0U;
    f.gyroValid = imu.valid && now - imu.at <= 36U;
    f.gyro = -imu.yawMilliDegreesPerSec * (0.001f * DEG_TO_RAD);
    if (Pilot_Tick(&f) == RUN) Motor_SetSpeed(r->leftPwm, r->rightPwm);
    else Motor_Stop();
}
