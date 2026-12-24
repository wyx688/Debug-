#ifndef SENSOR_LINE_CONFIG_H
#define SENSOR_LINE_CONFIG_H
#include "ChassisConfig.h"
/* 短距离控制和保护限值。无赛道坐标或路段表。 */
#define NOMINAL_MM_TICK    CHASSIS_MM_PER_TICK
#define WHEEL_TRACK_MM     CHASSIS_WHEEL_SPACING_MM
#define WHEEL_YAW_FACTOR   0.95f
/* 根据 65 mm 车轮的实跑遥测估算，单位 (mm/s)/PWM。两轮仍各自用编码器闭环。 */
#define MM_S_PER_PWM       1.46f
#define ACQUIRE_MM         9.0f
#define LAUNCH_TIMEOUT_MS  700U
#define LOOP_TIMEOUT_MS    45U
#define MAX_RUN_MS         360000U
/* 按直道设定选择控制策略。快速档以更短的周期读取编码器并更新差速。 */
#define BOOST_MIN_MM_S     256U
#define FAST_MIN_MM_S      440U
#define FAST_PERIOD_MS     4U
#define DEG_TO_RAD         0.01745329252f
#define RAD_TO_DEG         57.29577951f
#endif
