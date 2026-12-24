#include "LineRun.h"
#include "Encoder.h"
#include "TrackImu.h"
#include "Motor.h"

static uint8_t older, recent, mask, fullSamples;
static uint32_t sampleAt, controlAt;
static uint32_t controlPeriod;

void LineRun_Ready(void)
{
    Motor_Stop();
    Pilot_Stop(IDLE, 0U);
}

void LineRun_Start(uint32_t now, uint8_t bits)
{
    Setup cfg = Pilot_Defaults();
    cfg.tune = *TrackSettings_Get();
    /* 速度提高后缩短两次判线间的位移，稳行档保留原来的更新周期。 */
    controlPeriod = cfg.tune.cruise >= FAST_MIN_MM_S ? FAST_PERIOD_MS : CHASSIS_LINE_PERIOD_MS;
    Motor_Stop();
    Encoder_Clear();
    older = recent = mask = bits & 31U;
    fullSamples = 0U;
    sampleAt = controlAt = now;
    Pilot_Start(&cfg, now, mask);
}

void LineRun_Halt(uint32_t now)
{
    Pilot_Stop(USER_STOP, now);
    Motor_Stop();
}

void LineRun_Poll(uint32_t now, uint8_t bits)
{
    Frame f;
    Encoder_Sample_t sample;
    TrackImuSample imu;
    const Report *r = Pilot_Report();
    if (r->result != RUN) return;
    /* 同一毫秒最多采一帧，三次逐位多数表决，避免毛刺被识别成岔口。 */
    if (now != sampleAt) {
        sampleAt = now;
        mask = (older & recent) | (older & bits) | (recent & bits);
        older = recent;
        recent = bits;
        /* 记录本轮控制更新之间经过多数表决的全黑帧。每毫秒至多一帧，
           不覆盖实时灰度，判定回到起点时才会使用这个补充信号。 */
        if (mask == 31U && fullSamples < 2U) ++fullSamples;
    }
    if (now - controlAt < controlPeriod) return;
    controlAt += controlPeriod;
    if (now - controlAt >= controlPeriod) controlAt = now;
    sample = Encoder_GetSampleAndClear();
    imu = TrackImu_GetSample();
    f.ms = now;
    f.leftTicks = sample.LeftDelta;
    f.rightTicks = sample.RightDelta;
    f.bits = mask;
    f.sawStripe = fullSamples >= 2U;
    fullSamples = 0U;
    f.stop = 0U;
    f.gyroValid = imu.valid && now - imu.at <= 36U;
    f.gyro = -imu.yawMilliDegreesPerSec * (0.001f * DEG_TO_RAD);
    if (Pilot_Tick(&f) == RUN) Motor_SetSpeed(r->leftPwm, r->rightPwm);
    else Motor_Stop();
}
