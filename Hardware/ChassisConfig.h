#ifndef CHASSIS_CONFIG_H
#define CHASSIS_CONFIG_H

/* Two driven wheels + two passive swivel casters. Dimensions inherited
   from X1.8: measure the real chassis before changing these defaults. */
#define CHASSIS_DRIVEN_WHEELS          2U
#define CHASSIS_PASSIVE_CASTERS        2U
#define CHASSIS_WHEEL_CIRCUMFERENCE_MM 150.796f /* 48 mm nominal; original rounding */
#define CHASSIS_ENCODER_COUNTS_REV     520.0f
#define CHASSIS_WHEEL_SPACING_MM       145.0f
#define CHASSIS_MM_PER_TICK            (CHASSIS_WHEEL_CIRCUMFERENCE_MM / CHASSIS_ENCODER_COUNTS_REV)
/* H2.0: 12 ms was long enough that one OLED refresh (20-30 ms) swallowed the
   whole tick; 8 ms halves the per-step travel and keeps the corner windows
   inside the 12 ms gates the detector was tuned for. */
/* H2.2: 环岛入口/出口不再靠采样窗口猜，改用主环里程(从发车点起算)。
   两个六边形都只有一个顶点正好落在主线上，进出走的是同一个几何点，
   所以必须靠"走了几条边"区分进还是出。s_mm 由尺寸图矢量还原得到：
   上环岛 440 -> 12250 mm，下环岛 500 -> 8739 mm。 */
typedef struct { uint16_t s_mm; uint8_t edges; uint8_t side; } RingPlan;
extern const RingPlan ringPlan[2U];

/* H2.3: 8 -> 6 ms。采样率 +33%，等量的位置误差下修正次数更多，
   丢线前的"缓冲阶段"实际被拉长了；6 ms 仍远大于一次 GPIO 读的耗时。 */
#define CHASSIS_LINE_PERIOD_MS         6U

/* Legacy 7.4 V command units, converted to the existing 11.1 V scale.
   Inner probe: full corner speed; outer probe: 7/8. Tight forward recovery
   avoids repeatedly reversing passive caster orientation. */
#define CHASSIS_INNER_BEND_NUM         8
#define CHASSIS_OUTER_BEND_NUM         7
#define CHASSIS_BEND_DEN               8
#define CHASSIS_RECOVERY_INNER_PWM     35
#define CHASSIS_RECOVERY_OUTER_PWM     440
#define CHASSIS_BRANCH_PWM             225
#define CHASSIS_EXIT_PWM               210
#define CHASSIS_FORK_CONFIRM_MS        9U
#define CHASSIS_EXIT_CONFIRM_MS        36U

#endif
