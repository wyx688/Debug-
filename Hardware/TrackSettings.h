#ifndef TRACK_SETTINGS_H
#define TRACK_SETTINGS_H
#include <stdint.h>

/* 速度单位 mm/s。速度档联动调整直道、转弯和环岛，用户只需选档。
 * gain、damping 是百分比。delay 为确认分支后的附加前移量 (mm)。
 * gap 是直道断线保护距离 (mm)。laps 为 0 时由用户手动停车。 */
typedef struct {
    uint16_t cruise, bend, ring, gain, damping, delay, gap, laps;
} TrackParameters;

#define LINE_DEFAULTS {215, 155, 140, 100, 100, 4, 155, 1}
enum { SPEED_SLOW, SPEED_STEADY, SPEED_NORMAL, SPEED_COUNT };

void TrackSettings_Init(void);
const TrackParameters *TrackSettings_Get(void);
unsigned TrackSettings_Profile(const TrackParameters *parameters);
int TrackSettings_Apply(TrackParameters *parameters, unsigned level);
int TrackSettings_SaveAll(const TrackParameters *parameters);
#endif
