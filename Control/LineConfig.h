#ifndef SENSOR_LINE_CONFIG_H
#define SENSOR_LINE_CONFIG_H
#include "ChassisConfig.h"
/* 短距离控制和保护限值。无赛道坐标或路段表。 */
#define NOMINAL_MM_TICK    CHASSIS_MM_PER_TICK
#define WHEEL_TRACK_MM     CHASSIS_WHEEL_SPACING_MM
#define WHEEL_YAW_FACTOR   0.95f
#define MM_S_PER_PWM       0.95f
#define ACQUIRE_MM         9.0f
#define LAUNCH_TIMEOUT_MS  700U
#define LOOP_TIMEOUT_MS    45U
#define MAX_RUN_MS         360000U
#define DEG_TO_RAD         0.01745329252f
#define RAD_TO_DEG         57.29577951f
#endif
