#include "TrackImu.h"
#include "App_Config.h"
#include "MPU_SoftI2C.h"
#include "CarBoard.h"
#include <math.h>
#include <stdlib.h>
#include <string.h>

#define SAMPLE_PERIOD_MS       12U
#define SAMPLE_MAX_GAP_MS      36U
#define CALIBRATION_SAMPLES    64U
#define ACCEL_LSB_PER_G        16384.0f
#define GYRO_LSB_PER_DPS       65.5f
#define CALIBRATION_GYRO_LIMIT 655
#define SHARED_SCL             GPIO_Pin_8
#define SHARED_SDA             GPIO_Pin_9
#define MPU6050_ID             0x68U
#define MPU6500_ID             0x70U
#define MPU6500_ACCEL_CONFIG2  0x1DU

static struct {
    uint8_t address, count, calibrated, sharedBus, chipId;
    TrackImuStatus status;
    uint32_t nextPoll;
    int16_t previousAccel[3];
    int32_t accelSum[3], gyroSum[3];
    float vertical[3], bias[3], yawRate, angle;
    float restingAccel[3], planarAccel[3], forward[3], forwardCorrelation[3];
    float previousSpeed, filteredEncoderAccel, filteredForwardAccel;
    float correlationEnergy;
    uint32_t motionAt, motionSampleAt;
    uint8_t motionSamples, haveMotion, forwardReady;
    TrackImuSample sample;
} imu;

static uint8_t selectRegister(uint8_t reg)
{
    MPU_IIC_Start();
    MPU_IIC_SendByte(imu.address << 1);
    if (MPU_IIC_WaitAck()) return 0;
    MPU_IIC_SendByte(reg);
    return !MPU_IIC_WaitAck();
}

static uint8_t readRegisters(uint8_t reg, uint8_t *data, unsigned count)
{
    unsigned i;
    if (!selectRegister(reg)) return 0;
    MPU_IIC_Start();
    MPU_IIC_SendByte((imu.address << 1) | 1U);
    if (MPU_IIC_WaitAck()) return 0;
    for (i = 0; i < count; ++i) data[i] = MPU_IIC_ReadByte(i + 1U < count);
    MPU_IIC_Stop();
    return 1;
}

static uint8_t writeRegister(uint8_t reg, uint8_t value)
{
    if (!selectRegister(reg)) return 0;
    MPU_IIC_SendByte(value);
    if (MPU_IIC_WaitAck()) return 0;
    MPU_IIC_Stop();
    return 1;
}

static TrackImuStatus probeBus(void)
{
    uint8_t address, id;
    TrackImuStatus failure = TRACK_IMU_NACK;
    if (!MPU_IIC_Idle()) return TRACK_IMU_BUS;
    for (address = 0x68U; address <= 0x69U; ++address) {
        imu.address = address;
        if (!readRegisters(0x75U, &id, 1U)) continue;
        imu.chipId = id;
        if ((id & 0xFEU) != MPU6050_ID && id != MPU6500_ID) {
            failure = TRACK_IMU_BAD_ID;
            continue;
        }
        /* Both models use these settings for 100 Hz sampling, 500 deg/s and 2 g. */
        if (!writeRegister(0x6BU, 0x01U) || !writeRegister(0x6CU, 0x00U) ||
            !writeRegister(0x1AU, 0x03U) || !writeRegister(0x19U, 9U) ||
            !writeRegister(0x1BU, 0x08U) || !writeRegister(0x1CU, 0x00U))
            return TRACK_IMU_CONFIG;
        /* MPU6500 configures its accelerometer low-pass filter separately. */
        if (id == MPU6500_ID && !writeRegister(MPU6500_ACCEL_CONFIG2, 0x03U))
            return TRACK_IMU_CONFIG;
        return TRACK_IMU_CALIBRATING;
    }
    return failure;
}

void TrackImu_Init(void)
{
    memset(&imu, 0, sizeof(imu));
    RCC_APB2PeriphClockCmd(RCC_APB2Periph_AFIO, ENABLE);
    GPIO_PinRemapConfig(GPIO_Remap_SWJ_JTAGDisable, ENABLE);
    MPU_IIC_SelectPins(MPU6050_IIC_SCL_PIN, MPU6050_IIC_SDA_PIN);
    MPU_IIC_Init();
    imu.status = probeBus();

    /* Some modules are wired to the H4 breakout of the OLED bus. */
    MPU_IIC_SelectPins(SHARED_SCL, SHARED_SDA);
    if (imu.status == TRACK_IMU_BUS || imu.status == TRACK_IMU_NACK) {
        TrackImuStatus alternate = probeBus();
        if (alternate != TRACK_IMU_BUS && alternate != TRACK_IMU_NACK) {
            imu.status = alternate;
            imu.sharedBus = 1;
        }
    }
    if (imu.status != TRACK_IMU_CALIBRATING) imu.address = 0;
    imu.nextPoll = CarBoard_Millis() + (imu.address ? 50U : 500U);
}

static void resetCalibration(void)
{
    imu.count = 0;
    memset(imu.accelSum, 0, sizeof(imu.accelSum));
    memset(imu.gyroSum, 0, sizeof(imu.gyroSum));
}

static void calibrate(const int16_t accel[3], const int16_t gyro[3])
{
    unsigned i;
    float norm2 = 0.0f, length;
    uint8_t still = 1;
    for (i = 0; i < 3U; ++i) {
        norm2 += (float)accel[i] * accel[i];
        if (abs(gyro[i]) > CALIBRATION_GYRO_LIMIT ||
            (imu.count && abs((int)accel[i] - imu.previousAccel[i]) > 600))
            still = 0;
        imu.previousAccel[i] = accel[i];
    }
    if (!still || norm2 < 0.64f * ACCEL_LSB_PER_G * ACCEL_LSB_PER_G ||
        norm2 > 1.44f * ACCEL_LSB_PER_G * ACCEL_LSB_PER_G) {
        resetCalibration();
        return;
    }
    for (i = 0; i < 3U; ++i) {
        imu.accelSum[i] += accel[i];
        imu.gyroSum[i] += gyro[i];
    }
    if (++imu.count < CALIBRATION_SAMPLES) return;
    length = sqrtf((float)imu.accelSum[0] * imu.accelSum[0] +
                   (float)imu.accelSum[1] * imu.accelSum[1] +
                   (float)imu.accelSum[2] * imu.accelSum[2]);
    /* At rest the accelerometer measures up in the module's frame. */
    if (length < 0.75f * CALIBRATION_SAMPLES * ACCEL_LSB_PER_G) {
        resetCalibration();
        return;
    }
    for (i = 0; i < 3U; ++i) {
        imu.vertical[i] = imu.accelSum[i] / length;
        imu.restingAccel[i] = (float)imu.accelSum[i] / CALIBRATION_SAMPLES;
        imu.bias[i] = (float)imu.gyroSum[i] / CALIBRATION_SAMPLES;
    }
    imu.calibrated = 1;
}

static void updateAcceleration(const int16_t accel[3])
{
    unsigned i;
    float vertical = 0.0f, acceleration = 0.0f;
    for (i = 0; i < 3; ++i) {
        imu.planarAccel[i] = (accel[i] - imu.restingAccel[i]) * (9806.65f / ACCEL_LSB_PER_G);
        vertical += imu.planarAccel[i] * imu.vertical[i];
    }
    for (i = 0; i < 3; ++i) {
        imu.planarAccel[i] -= vertical * imu.vertical[i];
        acceleration += imu.planarAccel[i] * imu.forward[i];
    }
    imu.filteredForwardAccel += 0.25f * (acceleration - imu.filteredForwardAccel);
    imu.sample.forwardAccelMmPerSec2 = (int32_t)imu.filteredForwardAccel;
    imu.sample.accelValid = imu.forwardReady;
}

void TrackImu_ObserveMotion(uint32_t now, float speedMmPerSec, float yawDegreesPerSec, uint8_t straight)
{
    unsigned i;
    uint32_t elapsed = now - imu.motionAt;
    float acceleration, magnitude = 0.0f, length, coherence;
    if (!imu.calibrated || !imu.sample.valid || now - imu.sample.at > SAMPLE_MAX_GAP_MS ||
        imu.motionSampleAt == imu.sample.at || imu.forwardReady) return;
    imu.motionSampleAt = imu.sample.at;
    acceleration = imu.haveMotion && elapsed >= 10U && elapsed <= 100U ?
                   (speedMmPerSec - imu.previousSpeed) * 1000.0f / elapsed : 0.0f;
    imu.previousSpeed = speedMmPerSec;
    imu.motionAt = now;
    imu.haveMotion = 1U;
    imu.filteredEncoderAccel += 0.35f * (acceleration - imu.filteredEncoderAccel);
    if (!straight || fabsf(yawDegreesPerSec) > 12.0f || speedMmPerSec < 20.0f ||
        fabsf(imu.filteredEncoderAccel) < 100.0f || fabsf(imu.filteredEncoderAccel) > 3500.0f) return;
    for (i = 0; i < 3; ++i) magnitude += imu.planarAccel[i] * imu.planarAccel[i];
    magnitude = sqrtf(magnitude);
    if (magnitude < 100.0f || magnitude > 4000.0f) return;
    for (i = 0; i < 3; ++i)
        imu.forwardCorrelation[i] += imu.planarAccel[i] * imu.filteredEncoderAccel;
    imu.correlationEnergy += magnitude * fabsf(imu.filteredEncoderAccel);
    ++imu.motionSamples;
    length = sqrtf(imu.forwardCorrelation[0] * imu.forwardCorrelation[0] +
                   imu.forwardCorrelation[1] * imu.forwardCorrelation[1] +
                   imu.forwardCorrelation[2] * imu.forwardCorrelation[2]);
    coherence = imu.correlationEnergy > 0.0f ? length / imu.correlationEnergy : 0.0f;
    if (imu.motionSamples >= 8 && coherence >= 0.85f && length > 1.0f) {
        for (i = 0; i < 3; ++i) imu.forward[i] = imu.forwardCorrelation[i] / length;
        imu.filteredForwardAccel = 0.0f;
        imu.forwardReady = 1U;
    } else if (imu.motionSamples >= 32) {
        memset(imu.forwardCorrelation, 0, sizeof(imu.forwardCorrelation));
        imu.motionSamples = 0;
        imu.correlationEnergy = 0.0f;
    }
}

void TrackImu_Poll(uint32_t now, uint8_t allowCalibration)
{
    uint8_t data[14], ok;
    int16_t accel[3], gyro[3];
    unsigned i;
    uint32_t elapsed;
    float rate = 0.0f;
    /* 初次上电未应答时，停车后按原顺序重试 P4 和 H4。不能在已经
       恢复给 OLED 的 H4 上单独重试，否则 P4 迟上电时始终找不到。 */
    if (!imu.address && allowCalibration &&
        (imu.status == TRACK_IMU_BUS || imu.status == TRACK_IMU_NACK) &&
        (int32_t)(now - imu.nextPoll) >= 0) {
        TrackImu_Init();
        return;
    }
    if (!imu.address || (!imu.calibrated && !allowCalibration) ||
        (int32_t)(now - imu.nextPoll) < 0) return;
    imu.nextPoll = now + SAMPLE_PERIOD_MS;
    if (!imu.sharedBus) MPU_IIC_SelectPins(MPU6050_IIC_SCL_PIN, MPU6050_IIC_SDA_PIN);
    ok = MPU_IIC_Idle() && readRegisters(0x3BU, data, sizeof(data));
    MPU_IIC_SelectPins(SHARED_SCL, SHARED_SDA);
    if (ok) {
        for (i = 0; i < 3U; ++i) {
            accel[i] = (int16_t)(((uint16_t)data[2U * i] << 8) | data[2U * i + 1U]);
            gyro[i] = (int16_t)(((uint16_t)data[8U + 2U * i] << 8) | data[9U + 2U * i]);
        }
        if ((!accel[0] && !accel[1] && !accel[2]) ||
            (accel[0] == -1 && accel[1] == -1 && accel[2] == -1)) ok = 0;
    }
    if (!ok) {
        imu.status = TRACK_IMU_IO;
        imu.sample.valid = 0;
        imu.sample.accelValid = 0;
        imu.haveMotion = 0;
        imu.filteredForwardAccel = 0;
        if (!imu.calibrated) resetCalibration();
        return;
    }
    if (!imu.calibrated) {
        imu.status = TRACK_IMU_CALIBRATING;
        calibrate(accel, gyro);
        return;
    }
    for (i = 0; i < 3U; ++i) rate += (gyro[i] - imu.bias[i]) * imu.vertical[i];
    rate /= GYRO_LSB_PER_DPS;
    if (fabsf(rate) > 430.0f) {
        imu.status = TRACK_IMU_IO;
        imu.sample.valid = 0;
        imu.sample.accelValid = 0;
        return;
    }
    elapsed = now - imu.sample.at;
    if (imu.sample.valid && elapsed <= SAMPLE_MAX_GAP_MS)
        imu.angle += (rate + imu.yawRate) * (0.0005f * elapsed);
    else {
        ++imu.sample.continuity;
        imu.angle = 0.0f;
    }
    imu.yawRate = rate;
    updateAcceleration(accel);
    imu.sample.at = now;
    imu.sample.angleMilliDegrees = (int32_t)(1000.0f * imu.angle);
    imu.sample.yawMilliDegreesPerSec = (int32_t)(1000.0f * rate);
    imu.sample.valid = 1;
    imu.status = TRACK_IMU_READY;
}

TrackImuSample TrackImu_GetSample(void)
{
    return imu.sample;
}

TrackImuStatus TrackImu_Status(uint32_t now)
{
    if (imu.status == TRACK_IMU_READY && now - imu.sample.at > SAMPLE_MAX_GAP_MS)
        return TRACK_IMU_IO;
    return imu.status;
}

uint8_t TrackImu_ChipId(void)
{
    return imu.chipId;
}

uint8_t TrackImu_UsesSharedBus(void)
{
    return imu.sharedBus;
}
