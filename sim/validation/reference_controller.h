#ifndef REFERENCE_CONTROLLER_H
#define REFERENCE_CONTROLLER_H
#include "../../Hardware/Track_Control.h"
void ReferenceTrack_Reset(Car_ControlState_t *state);
void ReferenceTrack_SetImu(TrackImuSample sample);
void ReferenceTrack_UseSpeedProfile(uint16_t setting);
void ReferenceTrack_Observe(Car_ControlState_t *state, uint32_t now, uint8_t bits);
void ReferenceTrack_RunMask(Car_ControlState_t *state, uint32_t now, uint8_t bits);
Track_RouteStatus_t ReferenceTrack_RouteStatus(void);
uint8_t ReferenceTrack_OnMainLine(void);
void ReferenceTrack_ForwardDeltas(const Encoder_Sample_t *enc, int *left, int *right);
#endif
