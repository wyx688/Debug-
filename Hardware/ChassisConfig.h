#ifndef CHASSIS_CONFIG_H
#define CHASSIS_CONFIG_H

/* 65 mm 轮专用尺寸，单位 mm。以后实测时只需在这里修改。
 * WHEEL_SPACING 是左右轮中心距。LEAD 是驱动轮轴到探头排的前伸距离。
 * PITCH 是相邻探头的光斑中心距。编码器每转计数须与中断计数方式一致。 */
#define CHASSIS_WHEEL_CIRCUMFERENCE_MM  204.2035f
#define CHASSIS_ENCODER_COUNTS_REV      520.0f
#define CHASSIS_WHEEL_SPACING_MM        145.0f
#define CHASSIS_MM_PER_TICK   (CHASSIS_WHEEL_CIRCUMFERENCE_MM / CHASSIS_ENCODER_COUNTS_REV)
#define SENSOR_LEAD_MM         95.0f   /* 信息排，五路 */
#define REAR_LEAD_MM           40.0f   /* 跟线排，四路 */
#define ROW_GAP_MM             (SENSOR_LEAD_MM - REAR_LEAD_MM)
#define REAR_INNER_MM           4      /* 光点距中线，外内间距 26，内内间距 8 */
#define REAR_OUTER_MM          30
#define SENSOR_PITCH_MM        15.0f
#define CHASSIS_LINE_PERIOD_MS 6U
#endif
