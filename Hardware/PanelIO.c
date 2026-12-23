#include "PanelIO.h"
#include "MPU_SoftI2C.h"

#include "CarBoard.h"

#define PANEL_ADDRESS 0x20U
static uint8_t present, latch = 0xFFU;
static uint32_t retryAt;

/* The bit-banged bus is shared with the OLED. Both run in the
   foreground and leave SCL and SDA released at the end of each transfer. */
static uint8_t writePort(uint8_t value)
{
    if (!MPU_IIC_Idle()) return 0;
    MPU_IIC_Start();
    MPU_IIC_SendByte(PANEL_ADDRESS << 1);
    if (MPU_IIC_WaitAck()) return 0; /* Driver emits STOP on NACK. */
    MPU_IIC_SendByte(value);
    if (MPU_IIC_WaitAck()) return 0;
    MPU_IIC_Stop();
    return 1;
}

void Panel_Init(void)
{
    latch = 0xFFU;
    present = writePort(latch);
    retryAt = CarBoard_Millis() + 500U;
}
uint8_t Panel_Present(void) { return present; }

void Panel_Leds(uint8_t onMask)
{
    /* P0/P1 drive active-low LEDs. P2/P3 must stay high for input mode. */
    latch = (uint8_t)~(onMask & 3U);
    if (present && !writePort(latch)) {
        present = 0;
        retryAt = CarBoard_Millis() + 100U;
    }
}

uint8_t Panel_Keys(void)
{
    uint8_t pins;
    /* 面板上电较晚或有一次 NACK 时允许恢复。P2/P3 始终保持输入。 */
    uint32_t now = CarBoard_Millis();
    if (!present) {
        if ((int32_t)(now - retryAt) < 0) return 0;
        retryAt = now + 500U;
        present = writePort(latch);
        if (!present) return 0;
    }
    if (!MPU_IIC_Idle()) return 0;
    MPU_IIC_Start();
    MPU_IIC_SendByte((PANEL_ADDRESS << 1) | 1U);
    if (MPU_IIC_WaitAck()) {
        retryAt = now + 100U;
        present = 0;
        return 0;
    }
    pins = MPU_IIC_ReadByte(0);
    MPU_IIC_Stop();
    if (!(pins & 8U)) return 4;
    if (!(pins & 4U)) return 3;
    return 0;
}
