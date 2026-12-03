#ifndef MPU_STUB_H
#define MPU_STUB_H
typedef struct { float AccX, AccY, AccZ, GyroX, GyroY, GyroZ; } MPU6050_Data_t;
typedef struct { float Yaw, Roll, Pitch; } MPU6050_Attitude_t;
#endif
