/*
 * 模块说明：Motor.h
 * 主要职责：该文件声明本模块的公共接口、类型与配置。
 * 维护提示：新增功能时先补充声明，再在同名实现文件中完成定义。
 */

#ifndef __MOTOR_H
#define __MOTOR_H

#include "stm32f10x.h"
#include "App_Config.h"

/* 电机方向定义：停止 / 正转 / 反转。 */
typedef enum
{
    MOTOR_DIR_STOP = 0,
    MOTOR_DIR_FORWARD,
    MOTOR_DIR_BACKWARD
} Motor_Direction_t;

/* 电机当前状态快照：记录左右轮方向和 PWM 占空比。 */
typedef struct
{
    Motor_Direction_t LeftDir;
    Motor_Direction_t RightDir;
    uint16_t LeftSpeed;
    uint16_t RightSpeed;
} Motor_State_t;

/* 初始化 TB6612 方向脚和 TIM1 PWM 输出。 */
void Motor_Init(void);

/* 单独设置左轮方向与速度。 */
void Motor_SetLeft(Motor_Direction_t dir, uint16_t speed);

/* 单独设置右轮方向与速度。 */
void Motor_SetRight(Motor_Direction_t dir, uint16_t speed);

/* 统一速度接口：正数前进，负数后退，0 为停止。 */
void Motor_SetSpeed(int16_t leftSpeed, int16_t rightSpeed);

/* 立即停止左右轮。 */
void Motor_Stop(void);
/* Both TB6612 channels use short brake until the next motor command. */
void Motor_ShortBrake(void);

/* 获取当前左右轮状态快照。 */
Motor_State_t Motor_GetState(void);

#endif
