#ifndef SENSOR_LINERUN_H
#define SENSOR_LINERUN_H
#include "Pilot.h"

void LineRun_Ready(void);
void LineRun_Start(uint32_t now, uint16_t both);
void LineRun_Capture(uint16_t bits);
void LineRun_ReadHistory(Frame *f);
void LineRun_Poll(uint32_t now);
void LineRun_Halt(uint32_t now);
#endif
