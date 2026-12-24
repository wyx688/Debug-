#ifndef TRACK_SETTINGS_H
#define TRACK_SETTINGS_H
#include <stdint.h>

/* 速度单位 mm/s。速度档联动调整直道、转弯和环岛，用户只需选档。
 * gain、damping 是百分比。delay 为确认分支后的附加前移量 (mm)。
 * gap 是确认直行后的断线距离上限 (mm)。laps 为 0 时由用户手动停车。 */
typedef struct {
    uint16_t cruise, bend, ring, gain, damping, delay, gap, laps;
} TrackParameters;

/* 这些值同时用于稳行档和陀螺数据无效时的速度上限。
   65 mm 轮稳行档直道从 215 提高到 380，弯道/环岛仍守住低速目标；
   陀螺数据无效时直道仍以这个保守上限行驶。 */
#define STEADY_CRUISE_MM_S 380U
#define STEADY_BEND_MM_S   155U
#define STEADY_RING_MM_S   140U
#define STRAIGHT_GAP_MM    210U
/* 65 mm 轮均衡档：编码器已按 65 mm 周长标定，直道目标提高到 560，
   过弯和环岛目标不变，保留 120% 转向阻尼与 4 帧前瞻。
   稳行档只提高直道目标，弯道和环岛仍保留在低速目标；
   快速档只再提高直道目标。 */
#define LINE_DEFAULTS {560, 225, 165, 100, 120, 4, STRAIGHT_GAP_MM, 1}
enum { SPEED_STEADY, SPEED_BOOST, SPEED_FAST, SPEED_COUNT };

void TrackSettings_Init(void);
const TrackParameters *TrackSettings_Get(void);
unsigned TrackSettings_Profile(const TrackParameters *parameters);
int TrackSettings_Apply(TrackParameters *parameters, unsigned level);
int TrackSettings_SaveAll(const TrackParameters *parameters);
#endif
