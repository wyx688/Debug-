/*
 * 模块说明：Motor.c
 * 主要职责：该文件实现本模块的核心逻辑与对外函数�? * 维护提示：修改行为逻辑时优先在该实现文件内保持接口语义一致�? */

#include "Motor.h"

#define MOTOR_LEFT_FORWARD_DIR       MOTOR_DIR_BACKWARD
#define MOTOR_RIGHT_FORWARD_DIR      MOTOR_DIR_BACKWARD

/* PCB wiring: left=B (PB14/PB15/PA8), right=A (PB13/PB12/PA11). */
/* On this chassis, forward motion requires IN1 low and IN2 high on both bridges. */

static Motor_State_t g_MotorState =
{
    MOTOR_DIR_STOP,
    MOTOR_DIR_STOP,
    0,
    0
};

/* 函数说明：实�?Motor_ClampSpeed 的核心业务处理流程�?*/
static uint16_t Motor_ClampSpeed(int16_t speed, uint16_t max)
{
    if (speed < 0)
    {
        speed = -speed;
    }

    if ((uint16_t)speed > max)
    {
        speed = max;
    }

    return (uint16_t)speed;
}

/* 函数说明：设�?Motor_SetGpioLevel 对应参数并立即生效�?*/
static void Motor_SetGpioLevel(GPIO_TypeDef *port, uint16_t pin, BitAction level)
{
    GPIO_WriteBit(port, pin, level);
}

/* 函数说明：设�?Motor_SetLeftPwm 对应参数并立即生效�?*/
static void Motor_SetLeftPwm(uint16_t speed)
{
    TIM_SetCompare1(MOTOR_PWM_TIM, speed);
}

/* 函数说明：设�?Motor_SetRightPwm 对应参数并立即生效�?*/
static void Motor_SetRightPwm(uint16_t speed)
{
    TIM_SetCompare4(MOTOR_PWM_TIM, speed);
}

/* 函数说明：实�?Motor_ApplyLeft 的核心业务处理流程�?*/
static void Motor_ApplyLeft(Motor_Direction_t dir, uint16_t speed)
{
    switch (dir)
    {
        case MOTOR_DIR_FORWARD:
            Motor_SetGpioLevel(MOTOR_LEFT_IN1_PORT, MOTOR_LEFT_IN1_PIN, Bit_SET);
            Motor_SetGpioLevel(MOTOR_LEFT_IN2_PORT, MOTOR_LEFT_IN2_PIN, Bit_RESET);
            break;

        case MOTOR_DIR_BACKWARD:
            Motor_SetGpioLevel(MOTOR_LEFT_IN1_PORT, MOTOR_LEFT_IN1_PIN, Bit_RESET);
            Motor_SetGpioLevel(MOTOR_LEFT_IN2_PORT, MOTOR_LEFT_IN2_PIN, Bit_SET);
            break;

        case MOTOR_DIR_STOP:
        default:
            Motor_SetGpioLevel(MOTOR_LEFT_IN1_PORT, MOTOR_LEFT_IN1_PIN, Bit_RESET);
            Motor_SetGpioLevel(MOTOR_LEFT_IN2_PORT, MOTOR_LEFT_IN2_PIN, Bit_RESET);
            speed = 0;
            break;
    }

    Motor_SetLeftPwm(speed);
}

/* 函数说明：实�?Motor_ApplyRight 的核心业务处理流程�?*/
static void Motor_ApplyRight(Motor_Direction_t dir, uint16_t speed)
{
    switch (dir)
    {
        case MOTOR_DIR_FORWARD:
            Motor_SetGpioLevel(MOTOR_RIGHT_IN1_PORT, MOTOR_RIGHT_IN1_PIN, Bit_SET);
            Motor_SetGpioLevel(MOTOR_RIGHT_IN2_PORT, MOTOR_RIGHT_IN2_PIN, Bit_RESET);
            break;

        case MOTOR_DIR_BACKWARD:
            Motor_SetGpioLevel(MOTOR_RIGHT_IN1_PORT, MOTOR_RIGHT_IN1_PIN, Bit_RESET);
            Motor_SetGpioLevel(MOTOR_RIGHT_IN2_PORT, MOTOR_RIGHT_IN2_PIN, Bit_SET);
            break;

        case MOTOR_DIR_STOP:
        default:
            Motor_SetGpioLevel(MOTOR_RIGHT_IN1_PORT, MOTOR_RIGHT_IN1_PIN, Bit_RESET);
            Motor_SetGpioLevel(MOTOR_RIGHT_IN2_PORT, MOTOR_RIGHT_IN2_PIN, Bit_RESET);
            speed = 0;
            break;
    }

    Motor_SetRightPwm(speed);
}

/* 函数说明：完�?Motor_Init 相关模块的初始化配置�?*/
void Motor_Init(void)
{
    /* 电机驱动初始化：配置 TB6612 方向脚和 TIM1 PWM 输出 */
    GPIO_InitTypeDef GPIO_InitStructure;
    TIM_TimeBaseInitTypeDef TIM_TimeBaseStructure;
    TIM_OCInitTypeDef TIM_OCInitStructure;

    RCC_APB2PeriphClockCmd(MOTOR_GPIO_CLK | MOTOR_PWM_TIM_CLK, ENABLE);

    GPIO_PinRemapConfig(GPIO_FullRemap_TIM1, DISABLE);

    GPIO_InitStructure.GPIO_Mode = GPIO_Mode_Out_PP;
    GPIO_InitStructure.GPIO_Speed = GPIO_Speed_50MHz;
    GPIO_InitStructure.GPIO_Pin = MOTOR_LEFT_IN1_PIN | MOTOR_LEFT_IN2_PIN |
                                  MOTOR_RIGHT_IN1_PIN | MOTOR_RIGHT_IN2_PIN;
    GPIO_Init(GPIOB, &GPIO_InitStructure);

    GPIO_InitStructure.GPIO_Mode = GPIO_Mode_AF_PP;
    GPIO_InitStructure.GPIO_Pin = MOTOR_LEFT_PWM_PIN | MOTOR_RIGHT_PWM_PIN;
    GPIO_Init(GPIOA, &GPIO_InitStructure);

    TIM_TimeBaseStructure.TIM_ClockDivision = TIM_CKD_DIV1;
    TIM_TimeBaseStructure.TIM_CounterMode = TIM_CounterMode_Up;
    TIM_TimeBaseStructure.TIM_Period = MOTOR_PWM_PERIOD;
    TIM_TimeBaseStructure.TIM_Prescaler = MOTOR_PWM_PRESCALER;
    TIM_TimeBaseStructure.TIM_RepetitionCounter = 0;
    TIM_TimeBaseInit(MOTOR_PWM_TIM, &TIM_TimeBaseStructure);

    TIM_OCStructInit(&TIM_OCInitStructure);
    TIM_OCInitStructure.TIM_OCMode = TIM_OCMode_PWM1;
    TIM_OCInitStructure.TIM_OCPolarity = TIM_OCPolarity_High;
    TIM_OCInitStructure.TIM_OutputState = TIM_OutputState_Enable;
    TIM_OCInitStructure.TIM_Pulse = 0;

    TIM_OC1Init(MOTOR_PWM_TIM, &TIM_OCInitStructure);
    TIM_OC1PreloadConfig(MOTOR_PWM_TIM, TIM_OCPreload_Enable);

    TIM_OC4Init(MOTOR_PWM_TIM, &TIM_OCInitStructure);
    TIM_OC4PreloadConfig(MOTOR_PWM_TIM, TIM_OCPreload_Enable);

    TIM_ARRPreloadConfig(MOTOR_PWM_TIM, ENABLE);
    TIM_Cmd(MOTOR_PWM_TIM, ENABLE);
    TIM_CtrlPWMOutputs(MOTOR_PWM_TIM, ENABLE);

    Motor_Stop();
}

/* 函数说明：设�?Motor_SetLeft 对应参数并立即生效�?*/
void Motor_SetLeft(Motor_Direction_t dir, uint16_t speed)
{
    if (speed > MOTOR_LEFT_PWM_MAX)
    {
        speed = MOTOR_LEFT_PWM_MAX;
    }

    g_MotorState.LeftDir = dir;
    g_MotorState.LeftSpeed = speed;
    Motor_ApplyLeft(dir, speed);
}

/* 函数说明：设�?Motor_SetRight 对应参数并立即生效�?*/
void Motor_SetRight(Motor_Direction_t dir, uint16_t speed)
{
    if (speed > MOTOR_RIGHT_PWM_MAX)
    {
        speed = MOTOR_RIGHT_PWM_MAX;
    }

    g_MotorState.RightDir = dir;
    g_MotorState.RightSpeed = speed;
    Motor_ApplyRight(dir, speed);
}

/* 函数说明：设�?Motor_SetSpeed 对应参数并立即生效�?*/
void Motor_SetSpeed(int16_t leftSpeed, int16_t rightSpeed)
{
    /* 统一速度接口：正数前进，负数后退，内部自动换算方向和 PWM */
    Motor_Direction_t leftDir = MOTOR_DIR_STOP;
    Motor_Direction_t rightDir = MOTOR_DIR_STOP;

    if (leftSpeed > 0)
    {
        leftDir = MOTOR_LEFT_FORWARD_DIR;
    }
    else if (leftSpeed < 0)
    {
        leftDir = (MOTOR_LEFT_FORWARD_DIR == MOTOR_DIR_FORWARD) ? MOTOR_DIR_BACKWARD : MOTOR_DIR_FORWARD;
    }

    if (rightSpeed > 0)
    {
        rightDir = MOTOR_RIGHT_FORWARD_DIR;
    }
    else if (rightSpeed < 0)
    {
        rightDir = (MOTOR_RIGHT_FORWARD_DIR == MOTOR_DIR_FORWARD) ? MOTOR_DIR_BACKWARD : MOTOR_DIR_FORWARD;
    }

    Motor_SetLeft(leftDir, Motor_ClampSpeed(leftSpeed, MOTOR_LEFT_PWM_MAX));
    Motor_SetRight(rightDir, Motor_ClampSpeed(rightSpeed, MOTOR_RIGHT_PWM_MAX));
}

/* 函数说明：实�?Motor_Stop 的核心业务处理流程�?*/
void Motor_Stop(void)
{
    Motor_SetLeft(MOTOR_DIR_STOP, 0);
    Motor_SetRight(MOTOR_DIR_STOP, 0);
}

/* 函数说明：读取并返回 Motor_GetState 对应状态数据�?*/
void Motor_ShortBrake(void)
{
    /* TB6612 short brake: both direction inputs high on each channel. */
    GPIO_SetBits(GPIOB, MOTOR_LEFT_IN1_PIN | MOTOR_LEFT_IN2_PIN |
                        MOTOR_RIGHT_IN1_PIN | MOTOR_RIGHT_IN2_PIN);
    Motor_SetLeftPwm(0);
    Motor_SetRightPwm(0);
    g_MotorState.LeftDir = g_MotorState.RightDir = MOTOR_DIR_STOP;
    g_MotorState.LeftSpeed = g_MotorState.RightSpeed = 0;
}

Motor_State_t Motor_GetState(void)
{
    return g_MotorState;
}
