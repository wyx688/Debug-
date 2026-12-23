#ifndef TRACK_SETTINGS_H
#define TRACK_SETTINGS_H
#include <stdint.h>

/* 全部功能共用这组实际控制量。速度为轮轴中心 mm/s，比例为百分数。
 * delay 仅在入环时使用。外侧探头确认分线后，按编码器再直行 delay mm。
 * gain 加大时纠偏更强，damping 加大时转向阻尼更强。
 * gap 是直道上保持原航向的最长白区距离（mm）。laps 取 0 时手动停。 */
typedef struct {
    uint16_t cruise, bend, ring, gain, damping, delay, gap, laps;
} TrackParameters;

#define LINE_DEFAULTS {240, 165, 145, 100, 100, 4, 155, 1}

typedef enum {
    TUNE_CRUISE, TUNE_BEND, TUNE_RING, TUNE_GAIN, TUNE_DAMPING,
    TUNE_DELAY, TUNE_GAP, TUNE_LAPS, TUNE_COUNT
} TrackSettingId;

typedef struct { uint16_t offset, minimum, maximum, step; } TrackSettingSpec;
void TrackSettings_Init(void);
const TrackParameters *TrackSettings_Get(void);
const TrackSettingSpec *TrackSettings_Spec(TrackSettingId id);
uint16_t TrackSettings_Read(const TrackParameters *parameters, TrackSettingId id);
int TrackSettings_Set(TrackParameters *parameters, TrackSettingId id, uint16_t value);
int TrackSettings_SaveAll(const TrackParameters *parameters);
#endif
