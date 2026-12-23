#include "Lap.h"
#include <math.h>
#include <string.h>

/* 横线与十字的瞬时读数相同。只为计圈估计相对于发车处的位移和方向，
 * 这个模块不向控制器给出方向。没有看到横线时，绝不靠里程直接报完赛。 */
typedef struct { float x, y, heading; } Pose;
/* 陀螺失效时，持续的轮胎滑移会让多圈转角越积越偏。同步估算一组
 * 不同轮差比例下的相对位移，横线处仅接受方向、位移同时闭合的估计。
 * 不保存沿途路径。比例只是有效轮距的误差范围，不对应某一种赛道。 */
#define ESTIMATES 17
typedef struct { float x, y, c, s; } WheelPose;
static struct {
    Pose now, previous;
    WheelPose wheels[ESTIMATES];
    float missing;
    float lead, lastMark, lapDistance, straightTime, bias, biasSum, biasTime;
    uint32_t lastTime;
    uint8_t marked, havePrevious, away;
} lap;

static void resetWheels(void)
{
    int i;
    lap.missing = 0;
    for (i = 0; i < ESTIMATES; ++i) lap.wheels[i] = (WheelPose){0, 0, 1, 0};
}

static void moveWheels(float step, float yaw)
{
    int i;
    float scale = 0.78f;
    for (i = 0; i < ESTIMATES; ++i, scale += 0.0225f) {
        WheelPose *p = lap.wheels + i;
        float a = scale * yaw;
        /* 一次采样的转角很小，二阶展开避免在控制循环内重复求三角函数。 */
        float c = 1.0f - 0.5f * a * a;
        float cs = p->c * c - p->s * a;
        float sn = p->s * c + p->c * a;
        p->x += 0.5f * step * (cs + p->c);
        p->y += 0.5f * step * (sn + p->s);
        p->c = cs;
        p->s = sn;
    }
}

static float sq(float x) { return x * x; }

void Lap_Reset(float lead)
{
    memset(&lap, 0, sizeof(lap));
    lap.lead = lead;
    lap.now.x = -lead;
    lap.lastMark = -1000.0f;
    resetWheels();
}

void Lap_Move(const Report *r, float delta)
{
    float dt = 0.001f * (r->elapsed - lap.lastTime);
    float angle, direction;
    lap.lastTime = r->elapsed;
    if (lap.marked) {
        moveWheels(delta, r->wheelStep);
        if (!r->gyroGood) lap.missing += fabsf(delta);
    }
    /* 只在车头、左右轮都已稳定时估计角速度零点的小漂移，避免弯中把打滑当偏置。 */
    if (r->gyroGood && r->phase == PH_FOLLOW && fabsf(r->yawRate) < 0.115f &&
        fabsf(r->aimW) < 0.08f && (r->mask == 4U || r->mask == 14U)) {
        lap.straightTime += dt;
        if (lap.straightTime > 0.095f) {
            lap.biasSum += r->imuStep - r->wheelStep;
            lap.biasTime += dt;
            if (lap.biasTime > 0.28f) {
                float b = lap.biasSum / lap.biasTime;
                if (fabsf(b) < 0.04f) lap.bias = b;
            }
        }
    } else lap.straightTime = 0.0f;
    angle = r->imuStep - (r->gyroGood ? lap.bias * dt : 0.0f);
    direction = lap.now.heading + angle * 0.5f;
    lap.now.x += delta * cosf(direction);
    lap.now.y += delta * sinf(direction);
    lap.now.heading += angle;
    lap.lapDistance += delta;
    if (lap.marked && (fabsf(lap.now.x) > 260.0f ||
                       fabsf(lap.now.y) > 260.0f)) lap.away = 1U;
}

static void startLap(void)
{
    resetWheels();
    lap.marked = 1U;
    lap.away = lap.havePrevious = 0U;
    lap.now = (Pose){-lap.lead, 0.0f, 0.0f};
    lap.lapDistance = 0.0f;
}

static int wheelClosure(float radius)
{
    int i;
    for (i = 0; i < ESTIMATES; ++i) {
        WheelPose *p = lap.wheels + i;
        if (p->c > 0.94f && sq(p->x) + sq(p->y) < sq(radius)) return 1;
        if (i && p->c > 0.76f) {
            WheelPose *last = p - 1;
            if (last->c > 0.76f && last->s * p->s < 0.0f) {
                /* 相邻轮距估计的航向跨过发车方向，插值出同向时的位移。 */
                float u = last->s / (last->s - p->s);
                float x = last->x + u * (p->x - last->x);
                float y = last->y + u * (p->y - last->y);
                if (sq(x) + sq(y) < sq(radius)) return 1;
            }
        }
    }
    return 0;
}

uint8_t Lap_Mark(const Report *r, float firstBlack)
{
    Pose p;
    float radius;
    int cross;
    if (firstBlack - lap.lastMark < 65.0f || r->inRing) return 0U;
    lap.lastMark = firstBlack;
    if (!lap.marked) {
        if (firstBlack > 125.0f) return 0U;
        startLap();
        return 1U;
    }
    p = lap.now;
    p.x += lap.lead * cosf(p.heading);
    p.y += lap.lead * sinf(p.heading);
    /* 从近似垂直方向重过刚才的同一个路口，保持直行。 */
    cross = lap.havePrevious &&
        fabsf(cosf(p.heading - lap.previous.heading)) < 0.54f &&
        sq(p.x - lap.previous.x) + sq(p.y - lap.previous.y) < sq(165.0f);
    lap.previous = p;
    lap.havePrevious = 1;
    if (cross || !lap.away || lap.lapDistance < 850.0f)
        return 0U;
    radius = 86.0f + 0.017f * lap.lapDistance;
    if (radius > 490.0f) radius = 490.0f;
    /* 稳定直行样本太短时，少量偏置会随时间累积成较大的位置误差。
       此时改用同一圈的双轮估计，仍要求实际读到横线且方向闭合。 */
    if (lap.missing >= 0.08f * lap.lapDistance || lap.biasTime < 2.0f) {
        if (!wheelClosure(radius)) return 0U;
    } else {
        if (cosf(p.heading) < 0.84f) return 0U;
        /* 陀螺仍指向出发方向而位移略超容差时，要求双轮独立给出更紧的闭合。 */
        if (sq(p.x) + sq(p.y) > sq(radius) &&
            (sq(p.x) + sq(p.y) > sq(1.6f * radius) || !wheelClosure(0.72f * radius))) return 0U;
    }
    startLap();
    return 2U;
}
