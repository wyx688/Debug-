#ifndef SENSOR_DRIVE_H
#define SENSOR_DRIVE_H

#include "Pilot.h"

void Drive_Reset(void);
void Drive_ObserveStart(int16_t left, int16_t right);
uint8_t Drive_Tracking(void);
Result Drive_Sense(const Frame *f, Report *r, const Setup *cfg, float dt);
void Drive_Output(Report *r, const Setup *cfg, float dt, float speed, float omega);

#endif
