#ifndef __OBSTACLE_AVOIDANCE_H
#define __OBSTACLE_AVOIDANCE_H

#include "Car_Control.h"

void Obstacle_Avoidance_BuzzerInit(void);
void Obstacle_Avoidance_Init(void);
void Obstacle_Avoidance_Reset(void);
uint8_t Obstacle_Avoidance_Run(Car_ControlState_t *state);
uint8_t Obstacle_Avoidance_GetFrontDistance(uint16_t *distanceCm);

#endif
