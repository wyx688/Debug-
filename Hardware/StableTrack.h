#ifndef STABLE_TRACK_H
#define STABLE_TRACK_H

#include "Track_Control.h"

void StableTrack_Reset(Car_ControlState_t *state);
void StableTrack_SetImu(TrackImuSample sample);
void StableTrack_Observe(Car_ControlState_t *state, uint32_t now, uint8_t bits);
void StableTrack_RunMask(Car_ControlState_t *state, uint32_t now, uint8_t bits);
void StableTrack_Run(Car_ControlState_t *state);
Track_RouteStatus_t StableTrack_RouteStatus(void);
uint8_t StableTrack_OnMainLine(void);
void StableTrack_ForwardDeltas(const Encoder_Sample_t *enc, int *left, int *right);

#endif
