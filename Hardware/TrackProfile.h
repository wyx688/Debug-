#ifndef TRACK_PROFILE_H
#define TRACK_PROFILE_H

#include "TrackSettings.h"

typedef enum {
    TRACK_PROFILE_STABLE,
    TRACK_PROFILE_SPEED_TEST,
    TRACK_PROFILE_RANDOM
} TrackRunProfile;

/* Select only while stopped; CarMenu selects before clearing the run state. */
void TrackProfile_Select(TrackRunProfile profile);
TrackRunProfile TrackProfile_Current(void);
const TrackParameters *TrackProfile_StableParameters(void);
const TrackParameters *TrackProfile_Parameters(void);

#endif
