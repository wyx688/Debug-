#include "LED.h"
#include "PanelIO.h"
#include "Delay.h"

static uint8_t lamps;
static void setLamps(uint8_t onMask)
{
    lamps = onMask;
    Panel_Leds(lamps);
}

void LED_Init(void) { Panel_Init(); lamps = 0; }
void LED_On(void) { setLamps(3); }
void LED_Off(void) { setLamps(0); }
void LED_Alternate(uint8_t first) { setLamps(first ? 1U : 2U); }
void LED1_On(void) { setLamps(lamps | 1U); }
void LED1_Off(void) { setLamps(lamps & 2U); }
void LED2_On(void) { setLamps(lamps | 2U); }
void LED2_Off(void) { setLamps(lamps & 1U); }

void LED_shine(void)
{
    LED_Alternate(1); Delay_ms(500);
    LED_Alternate(0); Delay_ms(500);
}
