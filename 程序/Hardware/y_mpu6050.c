/*
 * 模块说明：y_mpu6050.c
 * 主要职责：该文件实现本模块的核心逻辑与对外函数。
 * 维护提示：修改行为逻辑时优先在该实现文件内保持接口语义一致。
 */

#include "y_mpu6050.h"
#include "Delay.h"
#include <math.h>

#ifndef __nop
#define __nop() __NOP()
#endif

#ifndef M_PI
#define M_PI                        3.14159265358979323846f
#endif

#define MPU_IIC_RCC                 (MPU6050_IIC_GPIO_CLK | RCC_APB2Periph_AFIO)
#define MPU_IIC_PORT                MPU6050_IIC_PORT
#define MPU_IIC_SCL_PIN             MPU6050_IIC_SCL_PIN
#define MPU_IIC_SDA_PIN             MPU6050_IIC_SDA_PIN

#define MPU_IIC_SCL_H()             GPIO_SetBits(MPU_IIC_PORT, MPU_IIC_SCL_PIN)
#define MPU_IIC_SCL_L()             GPIO_ResetBits(MPU_IIC_PORT, MPU_IIC_SCL_PIN)
#define MPU_IIC_SDA_H()             GPIO_SetBits(MPU_IIC_PORT, MPU_IIC_SDA_PIN)
#define MPU_IIC_SDA_L()             GPIO_ResetBits(MPU_IIC_PORT, MPU_IIC_SDA_PIN)
#define MPU_IIC_READ_SDA()          GPIO_ReadInputDataBit(MPU_IIC_PORT, MPU_IIC_SDA_PIN)

#define MPU_GYRO_SENS_2000DPS       16.4f
#define MPU_ACCEL_SENS_2G           16384.0f
#define MPU_YAW_RATE_DEADBAND_DPS   0.80f
#define MPU_COMP_FILTER_ALPHA       0.98f
#define MPU_YAW_BASE_MAX_SAMPLES    64U

typedef struct {
    float Q;
    float R;
    float P;
    float K;
    float X;
    uint8_t initialized;
} KalmanFilter1D_t;

static KalmanFilter1D_t kalman_gyro[3];
static uint8_t g_MpuOnline = 0;
static MPU6050_Attitude_t g_MpuAttitude = {0};

/* 函数说明：实现 MPU_IIC_SDA_Out 的核心业务处理流程。 */
static void MPU_IIC_SDA_Out(void)
{
    GPIO_InitTypeDef GPIO_InitStructure;
    GPIO_InitStructure.GPIO_Pin = MPU_IIC_SDA_PIN;
    GPIO_InitStructure.GPIO_Mode = GPIO_Mode_Out_OD;
    GPIO_InitStructure.GPIO_Speed = GPIO_Speed_50MHz;
    GPIO_Init(MPU_IIC_PORT, &GPIO_InitStructure);
}

/* 函数说明：实现 MPU_IIC_SDA_In 的核心业务处理流程。 */
static void MPU_IIC_SDA_In(void)
{
    GPIO_InitTypeDef GPIO_InitStructure;
    GPIO_InitStructure.GPIO_Pin = MPU_IIC_SDA_PIN;
    GPIO_InitStructure.GPIO_Mode = GPIO_Mode_IPU;
    GPIO_InitStructure.GPIO_Speed = GPIO_Speed_50MHz;
    GPIO_Init(MPU_IIC_PORT, &GPIO_InitStructure);
}

/* 函数说明：完成 KalmanFilter1D_Init 相关模块的初始化配置。 */
static void KalmanFilter1D_Init(KalmanFilter1D_t *kf, float Q, float R)
{
    kf->Q = Q;
    kf->R = R;
    kf->P = 1.0f;
    kf->K = 0.0f;
    kf->X = 0.0f;
    kf->initialized = 0;
}

/* 函数说明：周期更新 KalmanFilter1D_Update 相关状态，供上层控制使用。 */
static float KalmanFilter1D_Update(KalmanFilter1D_t *kf, float measurement)
{
    if (!kf->initialized)
    {
        kf->X = measurement;
        kf->P = 1.0f;
        kf->initialized = 1;
        return measurement;
    }

    kf->P = kf->P + kf->Q;
    kf->K = kf->P / (kf->P + kf->R);
    kf->X = kf->X + kf->K * (measurement - kf->X);
    kf->P = (1.0f - kf->K) * kf->P;

    return kf->X;
}

/* 函数说明：完成 MPU_KalmanFilter_Init 相关模块的初始化配置。 */
static void MPU_KalmanFilter_Init(void)
{
    KalmanFilter1D_Init(&kalman_gyro[0], 0.001f, 0.5f);
    KalmanFilter1D_Init(&kalman_gyro[1], 0.001f, 0.5f);
    KalmanFilter1D_Init(&kalman_gyro[2], 0.001f, 0.5f);
}

/* 函数说明：设置 MPU_Attitude_Reset 对应参数并立即生效。 */
static void MPU_Attitude_Reset(void)
{
    g_MpuAttitude.Online = 0U;
    g_MpuAttitude.AccelRollDeg = 0.0f;
    g_MpuAttitude.AccelPitchDeg = 0.0f;
    g_MpuAttitude.RollDeg = 0.0f;
    g_MpuAttitude.PitchDeg = 0.0f;
    g_MpuAttitude.YawDeg = 0.0f;
    g_MpuAttitude.GyroX_dps = 0.0f;
    g_MpuAttitude.GyroY_dps = 0.0f;
    g_MpuAttitude.GyroZ_dps = 0.0f;
    g_MpuAttitude.YawRate_dps = 0.0f;
    g_MpuAttitude.TemperatureC = 0.0f;
}

/* 函数说明：实现 MPU_LimitYaw 的核心业务处理流程。 */
static float MPU_LimitYaw(float yaw_deg)
{
    while (yaw_deg > 180.0f)
    {
        yaw_deg -= 360.0f;
    }
    while (yaw_deg < -180.0f)
    {
        yaw_deg += 360.0f;
    }
    return yaw_deg;
}

/* 函数说明：实现 MPU_IIC_Delay 的核心业务处理流程。 */
static void MPU_IIC_Delay(void)
{
    Delay_us(2);
}

/* 函数说明：完成 IIC_Init 相关模块的初始化配置。 */
void IIC_Init(void)
{
    GPIO_InitTypeDef GPIO_InitStructure;

    RCC_APB2PeriphClockCmd(MPU_IIC_RCC, ENABLE);

    GPIO_InitStructure.GPIO_Pin = MPU_IIC_SCL_PIN | MPU_IIC_SDA_PIN;
    GPIO_InitStructure.GPIO_Mode = GPIO_Mode_Out_OD;
    GPIO_InitStructure.GPIO_Speed = GPIO_Speed_50MHz;
    GPIO_Init(MPU_IIC_PORT, &GPIO_InitStructure);

    MPU_IIC_SCL_H();
    MPU_IIC_SDA_H();
}

/* 函数说明：实现 IIC_Start 的核心业务处理流程。 */
void IIC_Start(void)
{
    MPU_IIC_SDA_Out();
    MPU_IIC_SDA_H();
    MPU_IIC_SCL_H();
    MPU_IIC_Delay();
    MPU_IIC_SDA_L();
    MPU_IIC_Delay();
    MPU_IIC_SCL_L();
}

/* 函数说明：实现 IIC_Stop 的核心业务处理流程。 */
void IIC_Stop(void)
{
    MPU_IIC_SDA_Out();
    MPU_IIC_SCL_L();
    MPU_IIC_SDA_L();
    MPU_IIC_Delay();
    MPU_IIC_SCL_H();
    MPU_IIC_SDA_H();
    MPU_IIC_Delay();
}

/* 函数说明：实现 IIC_Wait_Ack 的核心业务处理流程。 */
uint8_t IIC_Wait_Ack(void)
{
    uint8_t ucErrTime = 0;

    MPU_IIC_SDA_In();
    MPU_IIC_SDA_H();
    MPU_IIC_Delay();
    MPU_IIC_SCL_H();
    MPU_IIC_Delay();

    while (MPU_IIC_READ_SDA())
    {
        ucErrTime++;
        if (ucErrTime > 250)
        {
            IIC_Stop();
            return 1;
        }
    }

    MPU_IIC_SCL_L();
    return 0;
}

/* 函数说明：实现 IIC_Ack 的核心业务处理流程。 */
void IIC_Ack(void)
{
    MPU_IIC_SCL_L();
    MPU_IIC_SDA_Out();
    MPU_IIC_SDA_L();
    MPU_IIC_Delay();
    MPU_IIC_SCL_H();
    MPU_IIC_Delay();
    MPU_IIC_SCL_L();
}

/* 函数说明：实现 IIC_NAck 的核心业务处理流程。 */
void IIC_NAck(void)
{
    MPU_IIC_SCL_L();
    MPU_IIC_SDA_Out();
    MPU_IIC_SDA_H();
    MPU_IIC_Delay();
    MPU_IIC_SCL_H();
    MPU_IIC_Delay();
    MPU_IIC_SCL_L();
}

/* 函数说明：实现 IIC_Send_Byte 的核心业务处理流程。 */
void IIC_Send_Byte(uint8_t txd)
{
    uint8_t t;

    MPU_IIC_SDA_Out();
    MPU_IIC_SCL_L();

    for (t = 0; t < 8; t++)
    {
        if ((txd & 0x80U) != 0U)
        {
            MPU_IIC_SDA_H();
        }
        else
        {
            MPU_IIC_SDA_L();
        }
        txd <<= 1;
        MPU_IIC_Delay();
        MPU_IIC_SCL_H();
        MPU_IIC_Delay();
        MPU_IIC_SCL_L();
        MPU_IIC_Delay();
    }
}

/* 函数说明：执行 IIC_Read_Byte 读操作并返回采样或寄存器数据。 */
uint8_t IIC_Read_Byte(uint8_t ack)
{
    uint8_t i;
    uint8_t receive = 0;

    MPU_IIC_SDA_In();
    for (i = 0; i < 8; i++)
    {
        MPU_IIC_SCL_L();
        MPU_IIC_Delay();
        MPU_IIC_SCL_H();
        receive <<= 1;
        if (MPU_IIC_READ_SDA())
        {
            receive++;
        }
        MPU_IIC_Delay();
    }

    if (ack != 0U)
    {
        IIC_Ack();
    }
    else
    {
        IIC_NAck();
    }

    return receive;
}

/* 函数说明：完成 MPU_Init 相关模块的初始化配置。 */
uint8_t MPU_Init(void)
{
    uint8_t res;

    IIC_Init();
    Delay_ms(100);
    MPU_Write_Byte(MPU_PWR_MGMT1_REG, 0x80);
    Delay_ms(100);
    MPU_Write_Byte(MPU_PWR_MGMT1_REG, 0x00);
    MPU_Set_Gyro_Fsr(3);
    MPU_Set_Accel_Fsr(0);
    MPU_Set_Rate(100);
    MPU_Write_Byte(MPU_INT_EN_REG, 0x00);
    MPU_Write_Byte(MPU_USER_CTRL_REG, 0x00);
    MPU_Write_Byte(MPU_FIFO_EN_REG, 0x00);
    MPU_Write_Byte(MPU_INTBP_CFG_REG, 0x80);
    res = MPU_Read_Byte(MPU_DEVICE_ID_REG);

    if (res == MPU_ADDR)
    {
        MPU_Write_Byte(MPU_PWR_MGMT1_REG, 0x01);
        MPU_Write_Byte(MPU_PWR_MGMT2_REG, 0x00);
        MPU_Set_Rate(100);
        MPU_KalmanFilter_Init();
        MPU_Attitude_Reset();
        g_MpuOnline = 1;
        g_MpuAttitude.Online = 1U;
        return 0;
    }

    g_MpuOnline = 0;
    MPU_Attitude_Reset();
    return 1;
}

/* 函数说明：设置 MPU_Set_Gyro_Fsr 对应参数并立即生效。 */
uint8_t MPU_Set_Gyro_Fsr(uint8_t fsr)
{
    return MPU_Write_Byte(MPU_GYRO_CFG_REG, fsr << 3);
}

/* 函数说明：设置 MPU_Set_Accel_Fsr 对应参数并立即生效。 */
uint8_t MPU_Set_Accel_Fsr(uint8_t fsr)
{
    return MPU_Write_Byte(MPU_ACCEL_CFG_REG, fsr << 3);
}

/* 函数说明：设置 MPU_Set_LPF 对应参数并立即生效。 */
uint8_t MPU_Set_LPF(uint16_t lpf)
{
    uint8_t data;

    if (lpf >= 188)
    {
        data = 1;
    }
    else if (lpf >= 98)
    {
        data = 2;
    }
    else if (lpf >= 42)
    {
        data = 3;
    }
    else if (lpf >= 20)
    {
        data = 4;
    }
    else if (lpf >= 10)
    {
        data = 5;
    }
    else
    {
        data = 6;
    }

    return MPU_Write_Byte(MPU_CFG_REG, data);
}

/* 函数说明：设置 MPU_Set_Rate 对应参数并立即生效。 */
uint8_t MPU_Set_Rate(uint16_t rate)
{
    uint8_t data;

    if (rate > 1000)
    {
        rate = 1000;
    }
    if (rate < 4)
    {
        rate = 4;
    }

    data = (uint8_t)(1000 / rate - 1);
    data = MPU_Write_Byte(MPU_SAMPLE_RATE_REG, data);
    return MPU_Set_LPF(rate / 2);
}

/* 函数说明：读取并返回 MPU_Get_Temperature 对应状态数据。 */
short MPU_Get_Temperature(void)
{
    uint8_t buf[2];
    int16_t raw;
    float temp;

    if (MPU_Read_Len(MPU_ADDR, MPU_TEMP_OUTH_REG, 2, buf) != 0U)
    {
        return 0;
    }

    raw = (int16_t)(((uint16_t)buf[0] << 8) | buf[1]);
    temp = 36.53f + ((float)raw / 340.0f);
    return (short)(temp * 100.0f);
}

/* 函数说明：读取并返回 MPU_Get_Gyroscope 对应状态数据。 */
void MPU_Get_Gyroscope(int16_t *pbuf)
{
    uint8_t buf[6];
    int16_t raw_data[3];
    float filtered_data[3];

    if (MPU_Read_Len(MPU_ADDR, MPU_GYRO_XOUTH_REG, 6, buf) != 0U)
    {
        pbuf[0] = 0;
        pbuf[1] = 0;
        pbuf[2] = 0;
        return;
    }

    raw_data[0] = (int16_t)(((uint16_t)buf[0] << 8) | buf[1]);
    raw_data[1] = (int16_t)(((uint16_t)buf[2] << 8) | buf[3]);
    raw_data[2] = (int16_t)(((uint16_t)buf[4] << 8) | buf[5]);

    filtered_data[0] = KalmanFilter1D_Update(&kalman_gyro[0], (float)raw_data[0]);
    filtered_data[1] = KalmanFilter1D_Update(&kalman_gyro[1], (float)raw_data[1]);
    filtered_data[2] = KalmanFilter1D_Update(&kalman_gyro[2], (float)raw_data[2]);

    pbuf[0] = (int16_t)filtered_data[0];
    pbuf[1] = (int16_t)filtered_data[1];
    pbuf[2] = (int16_t)filtered_data[2];
}

/* 函数说明：读取并返回 MPU_Get_Accelerometer 对应状态数据。 */
void MPU_Get_Accelerometer(int16_t *pbuf)
{
    uint8_t buf[6];

    if (MPU_Read_Len(MPU_ADDR, MPU_ACCEL_XOUTH_REG, 6, buf) != 0U)
    {
        pbuf[0] = 0;
        pbuf[1] = 0;
        pbuf[2] = 0;
        return;
    }

    pbuf[0] = (int16_t)(((uint16_t)buf[0] << 8) | buf[1]);
    pbuf[1] = (int16_t)(((uint16_t)buf[2] << 8) | buf[3]);
    pbuf[2] = (int16_t)(((uint16_t)buf[4] << 8) | buf[5]);
}

/* 函数说明：执行 MPU_Write_Len 写操作并返回执行结果。 */
uint8_t MPU_Write_Len(uint8_t addr, uint8_t reg, uint8_t len, uint8_t *buf)
{
    uint8_t i;

    IIC_Start();
    IIC_Send_Byte((uint8_t)((addr << 1) | 0));
    if (IIC_Wait_Ack() != 0U)
    {
        IIC_Stop();
        return 1;
    }

    IIC_Send_Byte(reg);
    IIC_Wait_Ack();

    for (i = 0; i < len; i++)
    {
        IIC_Send_Byte(buf[i]);
        if (IIC_Wait_Ack() != 0U)
        {
            IIC_Stop();
            return 1;
        }
    }

    IIC_Stop();
    return 0;
}

/* 函数说明：执行 MPU_Read_Len 读操作并返回采样或寄存器数据。 */
uint8_t MPU_Read_Len(uint8_t addr, uint8_t reg, uint8_t len, uint8_t *buf)
{
    IIC_Start();
    IIC_Send_Byte((uint8_t)((addr << 1) | 0));
    if (IIC_Wait_Ack() != 0U)
    {
        IIC_Stop();
        return 1;
    }

    IIC_Send_Byte(reg);
    IIC_Wait_Ack();
    IIC_Start();
    IIC_Send_Byte((uint8_t)((addr << 1) | 1));
    IIC_Wait_Ack();

    while (len != 0U)
    {
        if (len == 1U)
        {
            *buf = IIC_Read_Byte(0);
        }
        else
        {
            *buf = IIC_Read_Byte(1);
        }
        len--;
        buf++;
    }

    IIC_Stop();
    return 0;
}

/* 函数说明：执行 MPU_Write_Byte 写操作并返回执行结果。 */
uint8_t MPU_Write_Byte(uint8_t reg, uint8_t data)
{
    IIC_Start();
    IIC_Send_Byte((uint8_t)((MPU_ADDR << 1) | 0));
    if (IIC_Wait_Ack() != 0U)
    {
        IIC_Stop();
        return 1;
    }

    IIC_Send_Byte(reg);
    IIC_Wait_Ack();
    IIC_Send_Byte(data);
    if (IIC_Wait_Ack() != 0U)
    {
        IIC_Stop();
        return 1;
    }

    IIC_Stop();
    return 0;
}

/* 函数说明：执行 MPU_Read_Byte 读操作并返回采样或寄存器数据。 */
uint8_t MPU_Read_Byte(uint8_t reg)
{
    uint8_t res;

    IIC_Start();
    IIC_Send_Byte((uint8_t)((MPU_ADDR << 1) | 0));
    IIC_Wait_Ack();
    IIC_Send_Byte(reg);
    IIC_Wait_Ack();
    IIC_Start();
    IIC_Send_Byte((uint8_t)((MPU_ADDR << 1) | 1));
    IIC_Wait_Ack();
    res = IIC_Read_Byte(0);
    IIC_Stop();

    return res;
}

/* 函数说明：执行 MPU6050_ReadAll 读操作并返回采样或寄存器数据。 */
uint8_t MPU6050_ReadAll(MPU6050_Data_t *data)
{
    int16_t gyro[3];
    int16_t accel[3];

    if (data == 0)
    {
        return 1;
    }

    data->Online = g_MpuOnline;
    if (g_MpuOnline == 0U)
    {
        data->AccelX = 0;
        data->AccelY = 0;
        data->AccelZ = 0;
        data->GyroX = 0;
        data->GyroY = 0;
        data->GyroZ = 0;
        data->Temperature = 0;
        return 1;
    }

    MPU_Get_Accelerometer(accel);
    MPU_Get_Gyroscope(gyro);

    data->AccelX = accel[0];
    data->AccelY = accel[1];
    data->AccelZ = accel[2];
    data->GyroX = gyro[0];
    data->GyroY = gyro[1];
    data->GyroZ = gyro[2];
    data->Temperature = MPU_Get_Temperature();
    return 0;
}

/* 函数说明：周期更新 MPU6050_UpdateAttitude 相关状态，供上层控制使用。 */
uint8_t MPU6050_UpdateAttitude(float dt_s)
{
    MPU6050_Data_t raw;
    float accel_roll;
    float accel_pitch;
    float gyro_x_dps;
    float gyro_y_dps;
    float gyro_z_dps;

    if (dt_s <= 0.0f)
    {
        dt_s = 0.01f;
    }

    if (MPU6050_ReadAll(&raw) != 0U)
    {
        MPU_Attitude_Reset();
        return 1;
    }

    gyro_x_dps = (float)raw.GyroX / MPU_GYRO_SENS_2000DPS;
    gyro_y_dps = (float)raw.GyroY / MPU_GYRO_SENS_2000DPS;
    gyro_z_dps = (float)raw.GyroZ / MPU_GYRO_SENS_2000DPS;

    accel_roll = atan2f((float)raw.AccelY, (float)raw.AccelZ) * (180.0f / M_PI);
    accel_pitch = atan2f(-(float)raw.AccelX,
                         sqrtf((float)raw.AccelY * (float)raw.AccelY +
                               (float)raw.AccelZ * (float)raw.AccelZ)) * (180.0f / M_PI);

    if (g_MpuAttitude.Online == 0U)
    {
        g_MpuAttitude.RollDeg = accel_roll;
        g_MpuAttitude.PitchDeg = accel_pitch;
        g_MpuAttitude.YawDeg = 0.0f;
    }
    else
    {
        g_MpuAttitude.RollDeg = MPU_COMP_FILTER_ALPHA * (g_MpuAttitude.RollDeg + gyro_x_dps * dt_s) +
                                (1.0f - MPU_COMP_FILTER_ALPHA) * accel_roll;
        g_MpuAttitude.PitchDeg = MPU_COMP_FILTER_ALPHA * (g_MpuAttitude.PitchDeg + gyro_y_dps * dt_s) +
                                 (1.0f - MPU_COMP_FILTER_ALPHA) * accel_pitch;
        if ((gyro_z_dps < MPU_YAW_RATE_DEADBAND_DPS) && (gyro_z_dps > -MPU_YAW_RATE_DEADBAND_DPS))
        {
            gyro_z_dps = 0.0f;
        }
        g_MpuAttitude.YawDeg = MPU_LimitYaw(g_MpuAttitude.YawDeg + gyro_z_dps * dt_s);
    }

    g_MpuAttitude.Online = raw.Online;
    g_MpuAttitude.AccelRollDeg = accel_roll;
    g_MpuAttitude.AccelPitchDeg = accel_pitch;
    g_MpuAttitude.GyroX_dps = gyro_x_dps;
    g_MpuAttitude.GyroY_dps = gyro_y_dps;
    g_MpuAttitude.GyroZ_dps = gyro_z_dps;
    g_MpuAttitude.YawRate_dps = gyro_z_dps;
    g_MpuAttitude.TemperatureC = (float)raw.Temperature / 100.0f;

    return 0;
}

/* 函数说明：设置 MPU6050_ResetYaw 对应参数并立即生效。 */
void MPU6050_ResetYaw(float yaw_deg)
{
    g_MpuAttitude.YawDeg = MPU_LimitYaw(yaw_deg);
}

/* 函数说明：读取并返回 MPU6050_GetAttitude 对应状态数据。 */
MPU6050_Attitude_t MPU6050_GetAttitude(void)
{
    return g_MpuAttitude;
}
