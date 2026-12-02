/*
 * 模块说明：Imu.h
 * 主要职责：MPU6050 陀螺仪姿态接口（航向角积分，单位换算成巡线代码用的 yaw counts）。
 * 维护提示：只用 Z 轴做航向；上电静止标定零偏；1 count = 1 个编码器轮差 count（约 0.115 度）。
 */

#ifndef __IMU_H
#define __IMU_H

#include "stm32f10x.h"

/* 1 度对应的 yaw count，与 Track_Control.c 里编码器轮差标定一致（8.73 counts/度）。 */
#define IMU_COUNTS_PER_DEG   8.727f
/* 陀螺方位与编码器 yaw 的符号对齐：右转（dr-dl>0）时 Z 轴输出为负，所以取 -1。 */
#define IMU_YAW_SIGN         (-1.0f)

uint8_t Imu_Init(void);            /* 初始化 + 静止标定，1 = 可用 */
void    Imu_Update(uint32_t now);  /* 每 3 ms 调一次，采样并积分航向 */
uint8_t Imu_Ready(void);
uint8_t Imu_Failed(void);           /* 1 = 初始化或标定失败，此时全部退回编码器 */
void    Imu_ResetYaw(void);        /* 把当前航向设为 0 */
float   Imu_YawDeg(void);
int32_t Imu_YawCounts(void);       /* 航向角换算成 yaw count（右转为正） */
float   Imu_BiasDps(void);         /* 标定得到的零偏，调参时可看 */
int16_t Imu_LastSample(void);      /* 最近一次原始陀螺值，排查用 */
float   Imu_RateDps(void);         /* 当前角速度，deg/s，右转为正（零偏已扣） */

#endif
