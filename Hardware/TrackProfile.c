#include "TrackProfile.h"

static TrackRunProfile selected = TRACK_PROFILE_STABLE;
/* OLD4.2 defaults. Lap target is passed separately by CarMenu. */
static const TrackParameters stableParameters = {
    280, 1, 235, 235, 230, 0, 200, 260, 2200, 36, 100
};

void TrackProfile_Select(TrackRunProfile profile)
{
    selected = profile == TRACK_PROFILE_SPEED_TEST || profile == TRACK_PROFILE_RANDOM ?
               profile : TRACK_PROFILE_STABLE;
}

TrackRunProfile TrackProfile_Current(void) { return selected; }

const TrackParameters *TrackProfile_StableParameters(void) { return &stableParameters; }

const TrackParameters *TrackProfile_Parameters(void)
{
    return selected == TRACK_PROFILE_SPEED_TEST ? TrackSettings_Get() : &stableParameters;
}
