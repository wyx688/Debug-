#include "Track.h"
#include "App_Config.h"

static uint8_t Track_ReadPin(GPIO_TypeDef *port, uint16_t pin)
{
    return (uint8_t)GPIO_ReadInputDataBit(port, pin);
}

static uint8_t Track_IsBlack(uint8_t level)
{
    return (level == (uint8_t)TRACK_ACTIVE_LEVEL) ? 1U : 0U;
}

static Track_State_t Track_DecodeState(Track_SensorFrame_t frame)
{
    uint8_t l2 = Track_IsBlack(frame.Left);
    uint8_t l1 = Track_IsBlack(frame.MidLeft);
    uint8_t m0 = Track_IsBlack(frame.Center);
    uint8_t r1 = Track_IsBlack(frame.MidRight);
    uint8_t r2 = Track_IsBlack(frame.Right);
    uint8_t blackCount = (uint8_t)(l2 + l1 + m0 + r1 + r2);

    if (blackCount == 0U)
    {
        return TRACK_STATE_LOST;
    }

    if (blackCount >= 4U)
    {
        return TRACK_STATE_CROSSROAD;
    }

    if ((m0 != 0U) || ((l1 != 0U) && (r1 != 0U)))
    {
        return TRACK_STATE_CENTER;
    }

    if ((l1 != 0U) || (l2 != 0U))
    {
        return TRACK_STATE_TURN_LEFT;
    }

    if ((r1 != 0U) || (r2 != 0U))
    {
        return TRACK_STATE_TURN_RIGHT;
    }

    return TRACK_STATE_UNKNOWN;
}

void Track_Init(void)
{
    GPIO_InitTypeDef GPIO_InitStructure;

    RCC_APB2PeriphClockCmd(RCC_APB2Periph_GPIOA | RCC_APB2Periph_GPIOB |
                           RCC_APB2Periph_AFIO, ENABLE);
    GPIO_PinRemapConfig(GPIO_Remap_SWJ_JTAGDisable, ENABLE);

    GPIO_InitStructure.GPIO_Mode = GPIO_Mode_IPU;
    GPIO_InitStructure.GPIO_Speed = GPIO_Speed_50MHz;

    /* Keep the original pin order: PA4, PA5, PA12, PB0, PB1. */
    GPIO_InitStructure.GPIO_Pin = TRACK_LEFT_PIN | TRACK_MID_LEFT_PIN | TRACK_CENTER_PIN | REAR_GPIO_PINS;
    GPIO_Init(GPIOA, &GPIO_InitStructure);

    GPIO_InitStructure.GPIO_Pin = TRACK_MID_RIGHT_PIN | TRACK_RIGHT_PIN;
    GPIO_Init(GPIOB, &GPIO_InitStructure);
}

/* 九路共用这两次端口快照，主循环不另外拼接另一时刻的后排。 */
uint16_t Track_ReadBoth(void)
{
    uint32_t a = GPIOA->IDR;
    uint32_t b = GPIOB->IDR;
    uint32_t low = (REAR_ACTIVE_LEVEL == Bit_RESET) ? ~a : a;
    uint16_t rear = (uint16_t)(((low & REAR_LEFT_PIN)      ? 8U : 0U) |
                               ((low & REAR_MID_LEFT_PIN)  ? 4U : 0U) |
                               ((low & REAR_MID_RIGHT_PIN) ? 2U : 0U) |
                               ((low & REAR_RIGHT_PIN)     ? 1U : 0U));
    uint8_t bits = (uint8_t)(((a & TRACK_LEFT_PIN)      ? 16U : 0U) |
                             ((a & TRACK_MID_LEFT_PIN)  ?  8U : 0U) |
                             ((a & TRACK_CENTER_PIN)    ?  4U : 0U) |
                             ((b & TRACK_MID_RIGHT_PIN) ?  2U : 0U) |
                             ((b & TRACK_RIGHT_PIN)     ?  1U : 0U));
    if (TRACK_ACTIVE_LEVEL == Bit_RESET) bits ^= 31U;
    return (uint16_t)((rear << 5) | bits);
}

uint8_t Track_ReadMask(void)
{
    return (uint8_t)(Track_ReadBoth() & 31U);
}

Track_SensorFrame_t Track_ReadSensors(void)
{
    Track_SensorFrame_t frame;

    frame.Left = Track_ReadPin(TRACK_LEFT_PORT, TRACK_LEFT_PIN);
    frame.MidLeft = Track_ReadPin(TRACK_MID_LEFT_PORT, TRACK_MID_LEFT_PIN);
    frame.Center = Track_ReadPin(TRACK_CENTER_PORT, TRACK_CENTER_PIN);
    frame.MidRight = Track_ReadPin(TRACK_MID_RIGHT_PORT, TRACK_MID_RIGHT_PIN);
    frame.Right = Track_ReadPin(TRACK_RIGHT_PORT, TRACK_RIGHT_PIN);

    return frame;
}

Track_State_t Track_GetState(void)
{
    return Track_DecodeState(Track_ReadSensors());
}
