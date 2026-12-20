#include "stm32f10x.h"
#include "Key.h"
#include "OLED.h"
#include "CarBoard.h"
#include "PanelIO.h"

/* 只作用于下一次扫描。行驶时 K2 稳定按下就停车，不等松手。 */
static uint8_t stopArmed;
void Key_ArmStop(uint8_t armed) { stopArmed = armed; }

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
    static uint8_t previous, stable, delivered, extra, stopped;
    static uint32_t changed, pressed, panelScan;
    uint32_t now = CarBoard_Millis();
    uint8_t raw = 0, checkStop = stopArmed;
    stopArmed = 0;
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
            if (!delivered && !stopped && released <= 2) return released;
        } else {
            stopped = 0;
            pressed = now;
            delivered = (stable >= 3);
            if (delivered) return stable;
        }
    }
    if (checkStop && stable == 2U && raw == stable && !stopped && !delivered) {
        stopped = 1U;
        return 2U;
    }
    /* 松手不重复触发校准。持续长按 K2 仍可返回。 */
    if (raw == stable && stable && stable <= 2 && !delivered && now - pressed >= 600U) {
        delivered = 1;
        return stable + 2;
    }
    return 0;
}
