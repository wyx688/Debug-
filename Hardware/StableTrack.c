#include "StableTrack.h"
#include "TrackProfile.h"

/* Fixed-lap mode never enables the old optional speed-test boost. */
static void StableTrack_UnusedSpeedProfile(uint16_t setting) __attribute__((unused));

/* M1.0 differential drive for two motors and two passive casters.
   Four-side steering, forward corner recovery and time-normalized forks.
   Historical source remains under sim/reference/. */
#define STABLE_LINE_ONLY
#define Track_Control_Reset            StableTrack_Reset
#define Track_Control_SetImu           StableTrack_SetImu
#define Track_Control_UseSpeedProfile  StableTrack_UnusedSpeedProfile
#define Track_Control_Observe          StableTrack_Observe
#define Track_Control_RunMask          StableTrack_RunMask
#define Track_Control_Run              StableTrack_Run
#define Track_Control_RouteStatus      StableTrack_RouteStatus
#define Track_Control_OnMainLine       StableTrack_OnMainLine
#define Track_Control_ForwardDeltas    StableTrack_ForwardDeltas
#define TrackSettings_Get              TrackProfile_StableParameters

#include "StableTrack_OLD4_2.inc"
