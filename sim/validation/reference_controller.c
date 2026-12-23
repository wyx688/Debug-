#include "reference_controller.h"
#include "../../Hardware/TrackProfile.h"
#define Track_Control_Reset            ReferenceTrack_Reset
#define Track_Control_SetImu           ReferenceTrack_SetImu
#define Track_Control_UseSpeedProfile  ReferenceTrack_UseSpeedProfile
#define Track_Control_Observe          ReferenceTrack_Observe
#define Track_Control_RunMask          ReferenceTrack_RunMask
#define Track_Control_Run              ReferenceTrack_Run
#define Track_Control_RouteStatus      ReferenceTrack_RouteStatus
#define Track_Control_OnMainLine       ReferenceTrack_OnMainLine
#define Track_Control_ForwardDeltas    ReferenceTrack_ForwardDeltas
#define TrackSettings_Get              TrackProfile_StableParameters
#include "../reference/OLD4.2_Track_Control.c"
