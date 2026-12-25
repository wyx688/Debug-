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

/* MPU 未就绪或跟线组长时无效时保留旧版限速，独立于菜单档位。 */
#define STEADY_CRUISE_MM_S 380U
#define STEADY_BEND_MM_S   155U
#define STEADY_RING_MM_S   140U
#define STRAIGHT_GAP_MM    210U
#define STABLE_DEFAULTS {525,215,165,100,120,4,STRAIGHT_GAP_MM,1,0,0,100,100,82}
#define LINE_DEFAULTS {850,260,185,100,120,4,STRAIGHT_GAP_MM,1,0,0,100,100,92}
#define FAST_DEFAULTS {1200,330,200,100,120,4,STRAIGHT_GAP_MM,1,0,0,100,100,100}
#define CUSTOM_DEFAULTS {900,280,165,100,120,4,STRAIGHT_GAP_MM,1,1,0,100,100,92}
enum { SPEED_STEADY, SPEED_BOOST, SPEED_FAST, SPEED_CUSTOM, SPEED_COUNT };

#define CRUISE_MIN  300U
#define CRUISE_MAX 1300U
#define BEND_MIN    170U
#define BEND_MAX    500U
#define DUTY_MIN     46U
/* 各档独立限制正向 PWM。自定义每次加减 2%，不改变倒车和内轮反转的保护。 */
#define DUTY_MAX    100U
#define TURN_MIN     80U
#define TURN_MAX    120U
#define KP_MIN       70U
#define KP_MAX      130U
#define KI_MAX      100U
#define KD_MIN       60U
#define KD_MAX      150U

void TrackSettings_Init(void);
int TrackSettings_ValidCustom(const TrackParameters *p);
/* 保留原手控读取口的速度限制，巡线与菜单使用独立参数。 */
const TrackParameters *TrackSettings_Get(void);
const TrackParameters *TrackSettings_Auto(void);
const TrackParameters *TrackSettings_Custom(void);
unsigned TrackSettings_Profile(const TrackParameters *p);
int TrackSettings_Apply(TrackParameters *p, unsigned level);
int TrackSettings_SaveAll(const TrackParameters *p);
int TrackSettings_Reset(void);
#endif
