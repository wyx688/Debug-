/*
 * 模块说明：Imu.c
 * 主要职责：用 MPU_SoftI2C（PB8/PB9）读 MPU6050 的陀螺仪 Z 轴，做零偏标定和航向积分。
 * 维护提示：
 *   1. 上电必须先静止 0.4 秒做零偏标定，标定期间车不能动，否则航向会一直漂。
 *   2. 积分用 now - last 的真实毫秒差，不要用名义周期，主循环抖动会直接变成角度误差。
 *   3. 只用陀螺仪，不开 DMP、不读加速度，够巡线用，也不会拖慢 3 ms 控制周期。
 */

#include "Imu.h"
#include "MPU_SoftI2C.h"
#include "Delay.h"

#define IMU_ADDR            0xD0U   /* 0x68 << 1 */
#define IMU_REG_SMPLRT_DIV  0x19U
#define IMU_REG_CONFIG      0x1AU
#define IMU_REG_GYRO_CFG    0x1BU
#define IMU_REG_GYRO_ZOUT_H 0x47U
#define IMU_REG_PWR_MGMT_1  0x6BU

/* ±500 deg/s 量程：65.5 LSB/(deg/s) */
#define IMU_GYRO_LSB        65.5f
#define IMU_CAL_SAMPLES     400U

static uint8_t imuReady;
static uint8_t imuFail;
static float   imuBias;
static float   imuYawDeg;
static float   imuRateDps;
static uint32_t imuLast;
static int16_t imuLastRaw;

static void Imu_WriteReg(uint8_t reg, uint8_t value)
{
    MPU_IIC_Start();
    MPU_IIC_SendByte(IMU_ADDR);
    MPU_IIC_WaitAck();
    MPU_IIC_SendByte(reg);
    MPU_IIC_WaitAck();
    MPU_IIC_SendByte(value);
    MPU_IIC_WaitAck();
    MPU_IIC_Stop();
}

static uint8_t Imu_ReadReg(uint8_t reg)
{
    uint8_t value;
    MPU_IIC_Start();
    MPU_IIC_SendByte(IMU_ADDR);
    MPU_IIC_WaitAck();
    MPU_IIC_SendByte(reg);
    MPU_IIC_WaitAck();
    MPU_IIC_Start();
    MPU_IIC_SendByte((uint8_t)(IMU_ADDR | 0x01U));
    MPU_IIC_WaitAck();
    value = MPU_IIC_ReadByte(0);
    MPU_IIC_Stop();
    return value;
}

/* 连续读两个字节：陀螺仪 Z 轴高/低字节 */
static int16_t Imu_ReadGyroZ(void)
{
    int16_t value;
    uint8_t hi, lo;
    MPU_IIC_Start();
    MPU_IIC_SendByte(IMU_ADDR);
    MPU_IIC_WaitAck();
    MPU_IIC_SendByte(IMU_REG_GYRO_ZOUT_H);
    MPU_IIC_WaitAck();
    MPU_IIC_Start();
    MPU_IIC_SendByte((uint8_t)(IMU_ADDR | 0x01U));
    MPU_IIC_WaitAck();
    hi = MPU_IIC_ReadByte(1);
    lo = MPU_IIC_ReadByte(0);
    MPU_IIC_Stop();
    value = (int16_t)(((uint16_t)hi << 8) | lo);
    return value;
}

uint8_t Imu_Init(void)
{
    uint8_t who;
    uint32_t i;
    int32_t sum = 0;
    int16_t sample;

    imuReady = 0U;
    imuFail = 0U;
    imuBias = 0.0f;
    imuYawDeg = 0.0f;
    imuRateDps = 0.0f;
    imuLast = 0U;
    imuLastRaw = 0;

    MPU_IIC_Init();
    Delay_ms(20);

    /* 复位后等待内部振荡器稳定 */
    Imu_WriteReg(IMU_REG_PWR_MGMT_1, 0x80U);
    Delay_ms(90);
    Imu_WriteReg(IMU_REG_PWR_MGMT_1, 0x01U);
    Delay_ms(20);

    who = Imu_ReadReg(0x75U);
    if (who == 0x00U || who == 0xFFU)
    {
        imuFail = 1U;   /* 没读到芯片：可能没焊好，或者 PB8/PB9 被 OLED 占着 */
        return 0U;
    }

    Imu_WriteReg(IMU_REG_SMPLRT_DIV, 0x04U);  /* 1 kHz / (1+4) = 200 Hz */
    Imu_WriteReg(IMU_REG_CONFIG, 0x03U);      /* DLPF 44 Hz */
    Imu_WriteReg(IMU_REG_GYRO_CFG, 0x08U);    /* ±500 deg/s */
    Delay_ms(10);

    /* 静止标定：车必须停着不动 */
    for (i = 0U; i < IMU_CAL_SAMPLES; ++i)
    {
        sample = Imu_ReadGyroZ();
        sum += sample;
        Delay_ms(1);
    }
    imuBias = (float)sum / (float)IMU_CAL_SAMPLES;
    if (imuBias > 600.0f || imuBias < -600.0f)
    {
        imuFail = 1U;
        return 0U;
    }

    imuReady = 1U;
    return 1U;
}

void Imu_Update(uint32_t now)
{
    uint32_t dt;
    float gyro;

    if (!imuReady)
    {
        return;
    }
    imuLastRaw = Imu_ReadGyroZ();
    if (imuLast == 0U)
    {
        imuLast = now;
        return;
    }
    dt = now - imuLast;
    imuLast = now;
    if (dt == 0U || dt > 60U)
    {
        return;   /* 周期异常时丢掉这一段，避免一次抖动积出几度 */
    }
    gyro = ((float)imuLastRaw - imuBias) / IMU_GYRO_LSB;   /* deg/s */
    imuRateDps = IMU_YAW_SIGN * gyro;
    imuYawDeg += gyro * ((float)dt * 0.001f);
}

uint8_t Imu_Ready(void)
{
    return imuReady;
}

uint8_t Imu_Failed(void)
{
    return imuFail;
}

void Imu_ResetYaw(void)
{
    imuYawDeg = 0.0f;
}

float Imu_YawDeg(void)
{
    return imuYawDeg;
}

int32_t Imu_YawCounts(void)
{
    return (int32_t)(IMU_YAW_SIGN * imuYawDeg * IMU_COUNTS_PER_DEG);
}

float Imu_BiasDps(void)
{
    return imuBias / IMU_GYRO_LSB;
}

float Imu_RateDps(void)
{
    return imuReady ? imuRateDps : 0.0f;
}

int16_t Imu_LastSample(void)
{
    return imuLastRaw;
}
