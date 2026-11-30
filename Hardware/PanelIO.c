#include "PanelIO.h"
#include "y_mpu6050.h"

#define PANEL_ADDRESS 0x20U
static uint8_t present;

/* The bit-banged bus is shared with OLED and MPU. All three run in the
   foreground and leave SCL and SDA released at the end of each transfer. */
static uint8_t writePort(uint8_t value)
{
    IIC_Start();
    IIC_Send_Byte(PANEL_ADDRESS << 1);
    if (IIC_Wait_Ack()) return 0; /* Driver emits STOP on NACK. */
    IIC_Send_Byte(value);
    if (IIC_Wait_Ack()) return 0;
    IIC_Stop();
    return 1;
}

void Panel_Init(void) { present = writePort(0xFFU); }
uint8_t Panel_Present(void) { return present; }

void Panel_Leds(uint8_t onMask)
{
    /* P0/P1 drive active-low LEDs. P2/P3 must stay high for input mode. */
    if (present) present = writePort((uint8_t)~(onMask & 3U));
}

uint8_t Panel_Keys(void)
{
    uint8_t pins;
    if (!present) return 0;
    IIC_Start();
    IIC_Send_Byte((PANEL_ADDRESS << 1) | 1U);
    if (IIC_Wait_Ack()) {
        present = 0;
        return 0;
    }
    pins = IIC_Read_Byte(0);
    IIC_Stop();
    if (!(pins & 8U)) return 4;
    if (!(pins & 4U)) return 3;
    return 0;
}
