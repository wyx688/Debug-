/*
 * 模块说明：y_mpu6050.h
 * 主要职责：该文件声明本模块的公共接口、类型与配置。
 * 维护提示：新增功能时先补充声明，再在同名实现文件中完成定义。
 */

#ifndef __Y_MPU6050_H
#define __Y_MPU6050_H

#include "stm32f10x.h"
#include "App_Config.h"

#define MPU_ADDR                    0x68

#define MPU_SAMPLE_RATE_REG         0x19
#define MPU_CFG_REG                 0x1A
#define MPU_GYRO_CFG_REG            0x1B
#define MPU_ACCEL_CFG_REG           0x1C
#define MPU_FIFO_EN_REG             0x23
#define MPU_INTBP_CFG_REG           0x37
#define MPU_INT_EN_REG              0x38
#define MPU_ACCEL_XOUTH_REG         0x3B
#define MPU_TEMP_OUTH_REG           0x41
#define MPU_GYRO_XOUTH_REG          0x43
#define MPU_USER_CTRL_REG           0x6A
#define MPU_PWR_MGMT1_REG           0x6B
#define MPU_PWR_MGMT2_REG           0x6C
#define MPU_DEVICE_ID_REG           0x75

typedef struct
{
    int16_t AccelX;
    int16_t AccelY;
    int16_t AccelZ;
    int16_t GyroX;
    int16_t GyroY;
    int16_t GyroZ;
    int16_t Temperature;
    uint8_t Online;
} MPU6050_Data_t;

typedef struct
{
    uint8_t Online;
    float AccelRollDeg;
    float AccelPitchDeg;
    float RollDeg;
    float PitchDeg;
    float YawDeg;
    float GyroX_dps;
    float GyroY_dps;
    float GyroZ_dps;
    float YawRate_dps;
    float TemperatureC;
} MPU6050_Attitude_t;

void IIC_Init(void);
void IIC_Start(void);
void IIC_Stop(void);
void IIC_Send_Byte(uint8_t txd);
uint8_t IIC_Read_Byte(uint8_t ack);
uint8_t IIC_Wait_Ack(void);
void IIC_Ack(void);
void IIC_NAck(void);

uint8_t MPU_Init(void);
uint8_t MPU_Set_Gyro_Fsr(uint8_t fsr);
uint8_t MPU_Set_Accel_Fsr(uint8_t fsr);
uint8_t MPU_Set_LPF(uint16_t lpf);
uint8_t MPU_Set_Rate(uint16_t rate);
short MPU_Get_Temperature(void);
void MPU_Get_Gyroscope(int16_t *pbuf);
void MPU_Get_Accelerometer(int16_t *pbuf);
uint8_t MPU_Write_Len(uint8_t addr, uint8_t reg, uint8_t len, uint8_t *buf);
uint8_t MPU_Read_Len(uint8_t addr, uint8_t reg, uint8_t len, uint8_t *buf);
uint8_t MPU_Write_Byte(uint8_t reg, uint8_t data);
uint8_t MPU_Read_Byte(uint8_t reg);
uint8_t MPU6050_ReadAll(MPU6050_Data_t *data);
uint8_t MPU6050_UpdateAttitude(float dt_s);
void MPU6050_ResetYaw(float yaw_deg);
MPU6050_Attitude_t MPU6050_GetAttitude(void);

#endif
