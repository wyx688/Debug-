#include "stm32f10x.h"
#include "Key.h"
#include "OLED.h"
#include "CarBoard.h"
#include "PanelIO.h"

void Key_Init(void)
{
    GPIO_InitTypeDef gpio;
    RCC_APB2PeriphClockCmd(RCC_APB2Periph_GPIOA, ENABLE);
    gpio.GPIO_Mode = GPIO_Mode_IPU;
    gpio.GPIO_Speed = GPIO_Speed_2MHz;
    gpio.GPIO_Pin = GPIO_Pin_0 | GPIO_Pin_1;
    GPIO_Init(GPIOA, &gpio);
}

uint8_t Key_GetNum(void)
{
    static uint8_t previous, stable, delivered, extra;
    static uint32_t changed, pressed, panelScan;
    uint32_t now = CarBoard_Millis();
    uint8_t raw = 0;
    OLED_Service(now);
    if (!GPIO_ReadInputDataBit(GPIOA, GPIO_Pin_0)) raw = 1;
    if (!GPIO_ReadInputDataBit(GPIOA, GPIO_Pin_1)) raw = 2;
    if (now - panelScan >= 10U) {
        extra = Panel_Keys();
        panelScan = now;
    }
    if (extra) raw = extra;
    if (raw != previous) {
        previous = raw;
        changed = now;
    }
    if (stable != raw && now - changed >= 18U) {
        uint8_t released = stable;
        stable = raw;
        if (!stable) {
            if (!delivered && released <= 2) return released;
        } else {
            pressed = now;
            delivered = (stable >= 3);
            if (delivered) return stable;
        }
    }
    /* Emit one event per press. A release after a long press is silent. */
    if (raw == stable && stable && stable <= 2 && !delivered && now - pressed >= 600U) {
        delivered = 1;
        return stable + 2;
    }
    return 0;
}
