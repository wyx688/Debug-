#ifndef SENSOR_LAP_H
#define SENSOR_LAP_H
#include "Pilot.h"

/* 仅用来判定是否回到起步横线，不输出速度或转向。 */
void Lap_Reset(const Setup *setup);
void Lap_Move(const Report *r, float delta);
int Lap_Approaching(void);
uint8_t Lap_Mark(const Report *r, float firstBlack);
#endif
