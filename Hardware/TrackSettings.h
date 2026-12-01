#ifndef TRACK_SETTINGS_H
#define TRACK_SETTINGS_H
#include <stdint.h>

#define TRACK_SPEED_MIN     180U
#define TRACK_SPEED_MAX     500U
#define TRACK_SPEED_STEP     20U
#define TRACK_SPEED_DEFAULT 260U

uint16_t TrackSettings_Speed(void);
int TrackSettings_Save(uint16_t speed);
#endif
