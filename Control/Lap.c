#include "Lap.h"
#include <math.h>
#include <string.h>

/* 仅在五路观察到横线后判断是否回到起点，不参与转向。
 * 只保留相对起点、上一个路口的位姿，不保存路线或路口序号。
 * 轮胎打滑和 MPU 比例误差会积累。并行估计小范围内的传感器比例，
 * 每个估计都必须同时满足位置接近与回到原方向，才认可这条横线。 */
#define WHEEL_COUNT 17
#define GYRO_COUNT   9
typedef struct { float x, y, c, s; } Estimate;
static struct {
    Estimate wheel[WHEEL_COUNT], gyro[GYRO_COUNT], previous, lastWheel[WHEEL_COUNT];
    float lead, missing, lastMark, distance, turn, lastTurn, straightTime;
    float bias, biasSum, biasTime, diffSum, straightMm, wheelBias;
    uint32_t lastTime;
    uint8_t anchored, previousValid, paired, adjustBias;
} lap;

static float sq(float x) { return x * x; }

static void anchor(void)
{
    int i;
    lap.missing = lap.distance = lap.turn = 0.0f;
    lap.paired = lap.previousValid = 0U;
    for (i = 0; i < WHEEL_COUNT; ++i) lap.wheel[i] = (Estimate){0, 0, 1, 0};
    for (i = 0; i < GYRO_COUNT; ++i) lap.gyro[i] = (Estimate){0, 0, 1, 0};
}

void Lap_Reset(const Setup *setup)
{
    memset(&lap, 0, sizeof(lap));
    lap.lead = setup->lead;
    lap.adjustBias = (uint8_t)(setup->tune.cruise < BOOST_MIN_MM_S);
    lap.lastMark = -1000.0f;
    anchor();   /* 探头起步时已越线，也能从按下发车键的位置开始计圈。 */
}

static void integrate(Estimate *p, int count, float step, float yaw, float scale, float delta)
{
    int i;
    for (i = 0; i < count; ++i, ++p, scale += delta) {
        /* 每个采样周期的小转角用二阶近似。位移按这次采样的中间航向积分。 */
        float a = scale * yaw;
        float c = 1.0f - 0.5f * a * a;
        float cs = p->c * c - p->s * a;
        float sn = p->s * c + p->c * a;
        p->x += 0.5f * step * (cs + p->c);
        p->y += 0.5f * step * (sn + p->s);
        p->c = cs;
        p->s = sn;
    }
}

void Lap_Move(const Report *r, float delta)
{
    float dt = 0.001f * (r->elapsed - lap.lastTime);
    float a;
    lap.lastTime = r->elapsed;
    /* 只在平稳直行时修正零偏。左右轮径的微小差别不应成为陀螺零偏。 */
    if (r->gyroGood && r->phase == PH_FOLLOW && fabsf(r->yawRate) < 0.115f &&
        fabsf(r->aimW) < 0.08f && (r->mask == 4U || r->mask == 14U)) {
        lap.straightTime += dt;
        if (lap.straightTime > 0.095f) {
            /* 同一段平稳直行上估计两轮每毫米累计的虚假转角。
               仅修正计圈里程，实际转向闭环仍使用原始编码器。 */
            lap.diffSum += r->wheelStep;
            lap.straightMm += delta;
            if (lap.straightMm > 220.0f) {
                float trim = lap.diffSum / lap.straightMm;
                if (fabsf(trim) < 0.00024f) lap.wheelBias = trim;
            }
            /* 提速后平稳直行窗口较短，车身纠偏容易被当成陀螺漂移。
               此时沿用发车前的静止校准，只保留稳行档的在线零偏估计。 */
            if (lap.adjustBias) {
                lap.biasSum += r->imuStep;
                lap.biasTime += dt;
                if (lap.biasTime > 0.42f) {
                    float b = lap.biasSum / lap.biasTime;
                    if (fabsf(b) < 0.055f) lap.bias = b;
                    if (lap.biasTime > 6.0f) {
                        lap.biasSum *= 0.5f;
                        lap.biasTime *= 0.5f;
                    }
                }
            }
        }
    } else lap.straightTime = 0.0f;
    if (!r->gyroGood) lap.missing += fabsf(delta);
    a = r->imuStep - (r->gyroGood ? lap.bias * dt : 0.0f);
    integrate(lap.wheel, WHEEL_COUNT, delta, r->wheelStep - lap.wheelBias * delta, 0.78f, 0.0225f);
    integrate(lap.gyro, GYRO_COUNT, delta, a, 0.92f, 0.02f);
    lap.distance += delta;
    lap.turn += fabsf(a);
}

static int closes(const Estimate *p, int count, float radius)
{
    int i;
    for (i = 0; i < count; ++i, ++p) {
        if (p->c > 0.968f && sq(p->x) + sq(p->y) < sq(radius)) return 1;
        if (i && p->c > 0.76f) {
            const Estimate *last = p - 1;
            if (last->c > 0.76f && last->s * p->s < 0.0f) {
                /* 相邻两个估计的航向跨过出发方向，插值求同向时的位移。 */
                float u = last->s / (last->s - p->s);
                float x = last->x + u * (p->x - last->x);
                float y = last->y + u * (p->y - last->y);
                if (sq(x) + sq(y) < sq(radius)) return 1;
            }
        }
    }
    return 0;
}

static int atHome(void)
{
    /* 微小航向偏差的横向误差随行程累积。方向判据保持不变。 */
    float radius = 104.0f + 0.00000112f * sq(lap.distance);
    if (lap.distance < 850.0f || lap.turn < 4.1f) return 0;
    if (radius > 745.0f) radius = 745.0f;
    /* 已从垂直方向重过同一交点，保持直行又遇到不同的横线。
       路口本身已排除，此时适当容许长距离累积的滑移和陀螺偏差。 */
    if (lap.paired && lap.turn - lap.lastTurn < 0.52f) radius *= 1.95f;
    if (lap.missing < 0.08f * lap.distance) {
        if (closes(lap.gyro, GYRO_COUNT, radius)) return 1;
        /* 电机吃力或打滑时，极端轮距估计可能把垂直十字折算成起点。
           航向偏离较大时缩紧轮速估计的位置容差，同时允许长时间零漂。 */
        if (lap.gyro[GYRO_COUNT / 2].c < 0.25f &&
            !(lap.paired && lap.turn - lap.lastTurn < 0.52f)) {
            /* 陀螺持续有效却明显不同向时，不允许单个轮距假设独自判停。
               需要有一组靠近起点的陀螺估计共同支持。 */
            if (lap.missing < 0.015f * lap.distance &&
                !closes(lap.gyro, GYRO_COUNT, 1.30f * radius)) return 0;
            return closes(lap.wheel, WHEEL_COUNT, 0.52f * radius);
        }
        return closes(lap.wheel, WHEEL_COUNT, 0.87f * radius);
    }
    return closes(lap.wheel, WHEEL_COUNT, radius);
}

/* 外侧一路整段漏读时，仅在有回到起点的独立证据时接受弱标记。 */
int Lap_Approaching(void) { return atHome(); }

static int isCross(const Estimate *a, const Estimate *b, float radius)
{
    float dx = a->x - b->x + lap.lead * (a->c - b->c);
    float dy = a->y - b->y + lap.lead * (a->s - b->s);
    return fabsf(a->c * b->c + a->s * b->s) < 0.65f && sq(dx) + sq(dy) < sq(radius);
}

uint8_t Lap_Mark(const Report *r, float firstBlack)
{
    Estimate p = lap.gyro[GYRO_COUNT / 2];
    float spacing = firstBlack - lap.lastMark;
    int i, cross = 0;
    if (spacing < 65.0f || r->inRing) return 0U;
    lap.lastMark = firstBlack;
    if (!lap.anchored && firstBlack < 125.0f && p.c > 0.87f) {
        lap.anchored = 1U;
        anchor();
        return 1U;
    }
    lap.anchored = 1U;
    /* 从另一个近似垂直的方向重过同一交点，判为十字。探头位置比车轴
       靠前，比较交点时要按各自的航向补偿这段前伸。 */
    /* 一个十字从两个方向各过一次就已配对。不能把后一条横线
       再并入刚才那个十字，尤其在长距离漂移后。 */
    if (lap.previousValid && !lap.paired) {
        float tol = 80.0f + 0.08f * (spacing > 1600.0f ? 1600.0f : spacing);
        cross = isCross(&p, &lap.previous, tol);
        if (!cross && lap.turn - lap.lastTurn < 8.4f) {
            for (i = 0; i < WHEEL_COUNT; ++i)
                if (isCross(&lap.wheel[i], &lap.lastWheel[i], 0.64f * tol)) { cross = 1; break; }
        }
    }
    if (cross || !atHome()) {
        lap.previous = p;
        memcpy(lap.lastWheel, lap.wheel, sizeof(lap.wheel));
        lap.lastTurn = lap.turn;
        lap.previousValid = 1U;
        lap.paired = (uint8_t)cross;
        return 0U;
    }
    anchor();
    return 2U;
}
