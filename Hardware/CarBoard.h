#ifndef CAR_BOARD_H
#define CAR_BOARD_H
#include "stm32f10x.h"
void CarBoard_Init(void);
uint32_t CarBoard_Millis(void);
void CarBoard_BeepFor(uint16_t durationMs);
void CarMenu_RunLine(void);
void CarMenu_RunTrack(char *title, uint8_t laps);
void CarMenu_RunSpeedTest(void);
void CarMenu_Remote(void);
#endif
