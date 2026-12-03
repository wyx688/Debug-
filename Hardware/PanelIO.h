#ifndef PANEL_IO_H
#define PANEL_IO_H
#include <stdint.h>

/* Optional 3.3 V PCF8574 at 7-bit address 0x20 on the existing OLED bus. */
void Panel_Init(void);
uint8_t Panel_Present(void);
uint8_t Panel_Keys(void);
void Panel_Leds(uint8_t onMask);
#endif
