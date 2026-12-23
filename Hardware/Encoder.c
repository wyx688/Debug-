/*
 * 模块说明:Encoder.c
 * 主要职责:该文件实现本模块的核心逻辑与对外函数。
 * 维护提示:修改行为逻辑时优先在该实现文件内保持接口语义一致。
 */

#include "Encoder.h"

static volatile Encoder_Count_t g_EncoderCount = {0, 0};
static volatile int32_t g_EncoderLeftTotal = 0;
static volatile int32_t g_EncoderRightTotal = 0;

/* 函数说明:完成 Encoder_EXTI_Init 相关模块的初始化配置。 */
static void Encoder_EXTI_Init(void)
{
    EXTI_InitTypeDef EXTI_InitStructure;
    NVIC_InitTypeDef NVIC_InitStructure;
    // Left A on PA7 and right B on PB6 use separate EXTI lines.
    GPIO_EXTILineConfig(ENCODER_LEFT_A_PORT_SOURCE, ENCODER_LEFT_A_PIN_SOURCE);
    // Right encoder B phase: PB6 -> EXTI_Line6
    GPIO_EXTILineConfig(ENCODER_RIGHT_B_PORT_SOURCE, ENCODER_RIGHT_B_PIN_SOURCE);

    EXTI_InitStructure.EXTI_Mode = EXTI_Mode_Interrupt;
    EXTI_InitStructure.EXTI_Trigger = EXTI_Trigger_Rising_Falling;
    EXTI_InitStructure.EXTI_LineCmd = ENABLE;

    EXTI_InitStructure.EXTI_Line = ENCODER_LEFT_A_EXTI_LINE;
    EXTI_Init(&EXTI_InitStructure);

    EXTI_InitStructure.EXTI_Line = ENCODER_RIGHT_B_EXTI_LINE;
    EXTI_Init(&EXTI_InitStructure);

    NVIC_InitStructure.NVIC_IRQChannel = EXTI9_5_IRQn;
    NVIC_InitStructure.NVIC_IRQChannelPreemptionPriority = 2;
    NVIC_InitStructure.NVIC_IRQChannelSubPriority = 2;
    NVIC_InitStructure.NVIC_IRQChannelCmd = ENABLE;
    NVIC_Init(&NVIC_InitStructure);
}

/**
 * @brief 编码器初始化:配置 EXTI 中断和 GPIO
 */
void Encoder_Init(void)
{
    GPIO_InitTypeDef GPIO_InitStructure;

    RCC_APB2PeriphClockCmd(RCC_APB2Periph_GPIOA | RCC_APB2Periph_GPIOB | RCC_APB2Periph_AFIO, ENABLE);

    GPIO_InitStructure.GPIO_Mode = GPIO_Mode_IPU;
    GPIO_InitStructure.GPIO_Speed = GPIO_Speed_50MHz;

    GPIO_InitStructure.GPIO_Pin = ENCODER_LEFT_A_PIN | ENCODER_LEFT_B_PIN;
    GPIO_Init(ENCODER_LEFT_A_PORT, &GPIO_InitStructure);

    GPIO_InitStructure.GPIO_Pin = ENCODER_RIGHT_A_PIN | ENCODER_RIGHT_B_PIN;
    GPIO_Init(ENCODER_RIGHT_A_PORT, &GPIO_InitStructure);

    Encoder_Clear();
    Encoder_EXTI_Init();
}

/**
 * @brief Count both left A edges, using B to determine direction.
 */
void Encoder_LeftA_IRQHandler(void)
{
    uint8_t a = (uint8_t)GPIO_ReadInputDataBit(ENCODER_LEFT_A_PORT, ENCODER_LEFT_A_PIN);
    uint8_t b = (uint8_t)GPIO_ReadInputDataBit(ENCODER_LEFT_B_PORT, ENCODER_LEFT_B_PIN);

    if (a != b)
    {
        g_EncoderCount.LeftCount--;
        g_EncoderLeftTotal--;
    }
    else
    {
        g_EncoderCount.LeftCount++;
        g_EncoderLeftTotal++;
    }
}

/**
 * @brief 右轮编码器 B 相中断处理函数:根据 A 相电平判断方向
 */
void Encoder_RightB_IRQHandler(void)
{
    uint8_t a = (uint8_t)GPIO_ReadInputDataBit(ENCODER_RIGHT_A_PORT, ENCODER_RIGHT_A_PIN);
    uint8_t b = (uint8_t)GPIO_ReadInputDataBit(ENCODER_RIGHT_B_PORT, ENCODER_RIGHT_B_PIN);

    if (a == b)
    {
        g_EncoderCount.RightCount++;
        g_EncoderRightTotal++;
    }
    else
    {
        g_EncoderCount.RightCount--;
        g_EncoderRightTotal--;
    }
}

/* 函数说明:读取并返回 Encoder_GetCount 对应状态数据。 */
Encoder_Count_t Encoder_GetCount(void)
{
    Encoder_Count_t snapshot;

    snapshot.LeftCount = g_EncoderCount.LeftCount;
    snapshot.RightCount = g_EncoderCount.RightCount;
    return snapshot;
}

/**
 * @brief 获取编码器采样数据并清零增量
 * @return 编码器采样数据
 */
Encoder_Sample_t Encoder_GetSampleAndClear(void)
{
    Encoder_Sample_t sample;
    uint32_t primask;

    primask = __get_PRIMASK();
    __disable_irq();
    sample.LeftDelta = g_EncoderCount.LeftCount;
    sample.RightDelta = g_EncoderCount.RightCount;
    sample.LeftTotal = g_EncoderLeftTotal;
    sample.RightTotal = g_EncoderRightTotal;

    g_EncoderCount.LeftCount = 0;
    g_EncoderCount.RightCount = 0;
    __set_PRIMASK(primask);

    return sample;
}

/**
 * @brief 清零编码器计数
 */
void Encoder_Clear(void)
{
    g_EncoderCount.LeftCount = 0;
    g_EncoderCount.RightCount = 0;
    g_EncoderLeftTotal = 0;
    g_EncoderRightTotal = 0;
}

Encoder_Sample_t Encoder_GetTotals(void)
{
    Encoder_Sample_t sample = {0};
    uint32_t mask = __get_PRIMASK();
    __disable_irq();
    sample.LeftTotal = g_EncoderLeftTotal;
    sample.RightTotal = g_EncoderRightTotal;
    __set_PRIMASK(mask);
    return sample;
}

