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

static struct {
    uint8_t address, count, calibrated;
    uint32_t nextPoll;
    int16_t previousAccel[3];
    int32_t accelSum[3], gyroSum[3];
    float vertical[3], bias[3], yawRate, angle;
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

void TrackImu_Init(void)
{
    uint8_t address, id;
    memset(&imu, 0, sizeof(imu));
    RCC_APB2PeriphClockCmd(RCC_APB2Periph_AFIO, ENABLE);
    GPIO_PinRemapConfig(GPIO_Remap_SWJ_JTAGDisable, ENABLE);
    MPU_IIC_SelectPins(MPU6050_IIC_SCL_PIN, MPU6050_IIC_SDA_PIN);
    MPU_IIC_Init();
    for (address = 0x68U; address <= 0x69U; ++address) {
        imu.address = address;
        if (readRegisters(0x75U, &id, 1U) && (id & 0xFEU) == 0x68U) break;
    }
    /* PLL clock, 44 Hz gyro filter, 100 Hz sampling, 500 deg/s, 2 g. */
    if (address > 0x69U || !writeRegister(0x6BU, 0x01U) || !writeRegister(0x6CU, 0x00U) ||
        !writeRegister(0x1AU, 0x03U) || !writeRegister(0x19U, 9U) ||
        !writeRegister(0x1BU, 0x08U) || !writeRegister(0x1CU, 0x00U)) {
        imu.address = 0;
    }
    MPU_IIC_SelectPins(GPIO_Pin_8, GPIO_Pin_9);
    imu.nextPoll = CarBoard_Millis() + 50U;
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
        imu.bias[i] = (float)imu.gyroSum[i] / CALIBRATION_SAMPLES;
    }
    imu.calibrated = 1;
}

void TrackImu_Poll(uint32_t now, uint8_t allowCalibration)
{
    uint8_t data[14], ok;
    int16_t accel[3], gyro[3];
    unsigned i;
    uint32_t elapsed;
    float rate = 0.0f;
    if (!imu.address || (!imu.calibrated && !allowCalibration) ||
        (int32_t)(now - imu.nextPoll) < 0) return;
    imu.nextPoll = now + SAMPLE_PERIOD_MS;
    MPU_IIC_SelectPins(MPU6050_IIC_SCL_PIN, MPU6050_IIC_SDA_PIN);
    ok = readRegisters(0x3BU, data, sizeof(data));
    MPU_IIC_SelectPins(GPIO_Pin_8, GPIO_Pin_9);
    if (ok) {
        for (i = 0; i < 3U; ++i) {
            accel[i] = (int16_t)(((uint16_t)data[2U * i] << 8) | data[2U * i + 1U]);
            gyro[i] = (int16_t)(((uint16_t)data[8U + 2U * i] << 8) | data[9U + 2U * i]);
        }
        if ((!accel[0] && !accel[1] && !accel[2]) ||
            (accel[0] == -1 && accel[1] == -1 && accel[2] == -1)) ok = 0;
    }
    if (!ok) {
        imu.sample.valid = 0;
        if (!imu.calibrated) resetCalibration();
        return;
    }
    if (!imu.calibrated) {
        calibrate(accel, gyro);
        return;
    }
    for (i = 0; i < 3U; ++i) rate += (gyro[i] - imu.bias[i]) * imu.vertical[i];
    rate /= GYRO_LSB_PER_DPS;
    if (fabsf(rate) > 430.0f) {
        imu.sample.valid = 0;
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
    imu.sample.at = now;
    imu.sample.angleMilliDegrees = (int32_t)(1000.0f * imu.angle);
    imu.sample.valid = 1;
}

TrackImuSample TrackImu_GetSample(void)
{
    return imu.sample;
}

TrackImuStatus TrackImu_Status(uint32_t now)
{
    if (!imu.address) return TRACK_IMU_OFF;
    if (!imu.calibrated) return TRACK_IMU_CALIBRATING;
    return imu.sample.valid && now - imu.sample.at <= SAMPLE_MAX_GAP_MS ?
           TRACK_IMU_READY : TRACK_IMU_OFF;
}
