/*
 * 模块说明：Ultrasonic.h
 * 主要职责：超声波测距模块头文件
 */

#ifndef __ULTRASONIC_H
#define __ULTRASONIC_H

#include "stm32f10x.h"

/* Ultrasonic wiring: TRIG=PA9, ECHO=PA10. */
#define ULTRASONIC_NEW_GPIO          GPIOA
#define ULTRASONIC_NEW_GPIO_CLK      RCC_APB2Periph_GPIOA
#define ULTRASONIC_NEW_TRIG_PIN      GPIO_Pin_9
#define ULTRASONIC_NEW_ECHO_PIN      GPIO_Pin_10

/* 超声波测距结果类型 */
typedef struct
{
    uint16_t Distance;       /* 距离（单位：cm） */
    uint8_t Valid;           /* 数据有效标志 */
} Ultrasonic_Result_t;

/* 超声波初始化 */
void Ultrasonic_Init(void);

/* 读取超声波距离（单位：cm） */
uint16_t Ultrasonic_GetDistance(void);

/* 获取上次测量的距离 */
uint16_t Ultrasonic_GetLastDistance(void);

/* 获取超声波测距结果（包含有效标志） */
Ultrasonic_Result_t Ultrasonic_GetResult(void);

#endif
