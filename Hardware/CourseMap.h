#ifndef COURSE_MAP_H
#define COURSE_MAP_H
#include "Track_Control.h"

void CourseMap_Reset(uint32_t now, int arcTest);
LapStatus CourseMap_Step(uint32_t now, uint8_t bits, unsigned speed,
                        float distance, float wheelDifference, TrackMotion *motion);
#endif
