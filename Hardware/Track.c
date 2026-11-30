#include "Track.h"
#include "App_Config.h"

static uint8_t Track_ReadPin(GPIO_TypeDef *port, uint16_t pin)
{
    return (uint8_t)GPIO_ReadInputDataBit(port, pin);
}

void Track_Init(void)
{
    GPIO_InitTypeDef GPIO_InitStructure;

    RCC_APB2PeriphClockCmd(RCC_APB2Periph_GPIOA | RCC_APB2Periph_GPIOB, ENABLE);

    GPIO_InitStructure.GPIO_Mode = GPIO_Mode_IPU;
    GPIO_InitStructure.GPIO_Speed = GPIO_Speed_50MHz;

    /* Keep the original pin order: PA4, PA5, PA12, PB0, PB1. */
    GPIO_InitStructure.GPIO_Pin = TRACK_LEFT_PIN | TRACK_MID_LEFT_PIN | TRACK_CENTER_PIN;
    GPIO_Init(GPIOA, &GPIO_InitStructure);

    GPIO_InitStructure.GPIO_Pin = TRACK_MID_RIGHT_PIN | TRACK_RIGHT_PIN;
    GPIO_Init(GPIOB, &GPIO_InitStructure);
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
