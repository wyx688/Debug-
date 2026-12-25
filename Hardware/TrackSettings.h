#ifndef TRACK_SETTINGS_H
#define TRACK_SETTINGS_H
#include <stdint.h>

/* 前八项与原来的 v8 记录一致。速度用 mm/s，距离用 mm，laps 为 0 时手动停车。
 * gain / ki / kd 分别为巡线 P、I、D 强度，turn 只缩放折弯差速。
 * pwm 是闭环允许的最大正向占空比，单位为百分数。 */
typedef struct {
    uint16_t cruise, bend, ring, gain, damping, delay, gap, laps;
    uint16_t custom, ki, kd, turn, pwm;
} TrackParameters;

#define STEADY_CRUISE_MM_S 380U
#define STEADY_BEND_MM_S   155U
#define STEADY_RING_MM_S   140U
#define STRAIGHT_GAP_MM    210U
#define LINE_DEFAULTS {560,225,165,100,120,4,STRAIGHT_GAP_MM,1,0,0,100,100,82}
#define CUSTOM_DEFAULTS {500,205,165,100,120,4,STRAIGHT_GAP_MM,1,1,0,100,100,82}
enum { SPEED_STEADY, SPEED_BOOST, SPEED_FAST, SPEED_CUSTOM, SPEED_COUNT };

#define CRUISE_MIN  300U
#define CRUISE_MAX 1000U
#define BEND_MIN    170U
#define BEND_MAX    500U
#define DUTY_MIN     46U
/* 只开放自定义档正向 PWM 上限。每次加减 2%，预设档仍用 82%。 */
#define DUTY_MAX    100U
#define TURN_MIN     80U
#define TURN_MAX    120U
#define KP_MIN       70U
#define KP_MAX      130U
#define KI_MAX      100U
#define KD_MIN       60U
#define KD_MAX      150U

void TrackSettings_Init(void);
const TrackParameters *TrackSettings_Get(void);
const TrackParameters *TrackSettings_Custom(void);
unsigned TrackSettings_Profile(const TrackParameters *p);
int TrackSettings_Apply(TrackParameters *p, unsigned level);
int TrackSettings_SaveAll(const TrackParameters *p);
int TrackSettings_Reset(void);
#endif
