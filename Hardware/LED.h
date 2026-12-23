#ifndef __LED_H__
#define __LED_H__
#include <stdint.h>

void LED_Init(void);
void LED_Alternate(uint8_t first);
void LED_On(void);
void LED_Off(void);
void LED1_On(void);
void LED1_Off(void);
void LED2_On(void);
void LED2_Off(void);
void LED_shine(void);
#endif
