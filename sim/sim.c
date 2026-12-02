/* Host simulation harness for LINE10.7 Track_Control.c */
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <math.h>

#include "Motor.h"
#include "Encoder.h"
#include "CarBoard.h"
#include "Track_Control.h"

#define MAXSEG 400
typedef struct { double x1, y1, x2, y2; } Seg;
static Seg segs[MAXSEG];
static int nseg = 0;

static void seg(double x1, double y1, double x2, double y2)
{
    if (nseg >= MAXSEG) return;
    segs[nseg].x1 = x1; segs[nseg].y1 = y1;
    segs[nseg].x2 = x2; segs[nseg].y2 = y2;
    nseg++;
}

/* closed polygon: points x,y arrays */
static void poly(const double *xs, const double *ys, int n)
{
    int i;
    for (i = 0; i < n; i++) {
        int j = (i + 1) % n;
        seg(xs[i], ys[i], xs[j], ys[j]);
    }
}

static double dist_seg(double px, double py, const Seg *s)
{
    double dx = s->x2 - s->x1, dy = s->y2 - s->y1;
    double len2 = dx * dx + dy * dy;
    double t, qx, qy;
    if (len2 < 1e-9) return hypot(px - s->x1, py - s->y1);
    t = ((px - s->x1) * dx + (py - s->y1) * dy) / len2;
    if (t < 0) t = 0; else if (t > 1) t = 1;
    qx = s->x1 + t * dx; qy = s->y1 + t * dy;
    return hypot(px - qx, py - qy);
}

static double g_halfwidth = 9.0;   /* 18 mm tape */
static double g_spot = 1.5;        /* sensor spot radius */
static double g_pitch = 15.0;
static double g_baroff = 70.0;
static double g_barlat = 0.0;      /* bar lateral mounting offset (left +) */
static double g_gain_l = 1.0, g_gain_r = 1.0;

static int black_at(double px, double py)
{
    int i;
    for (i = 0; i < nseg; i++)
        if (dist_seg(px, py, &segs[i]) <= g_halfwidth + g_spot) return 1;
    return 0;
}

/* car state */
static double car_x = 0, car_y = 0, car_th = 0;
static int g_period = 36;
static double g_y0 = 0.0;
static double wheel_l = 0, wheel_r = 0;   /* mm/s */
static double cmd_l = 0, cmd_r = 0;       /* packed PWM given to motors */
static double wheelbase = 145.0;
static double counts_per_mm = 520.0 / (M_PI * 48.0);
static double cnt_emit_l = 0, cnt_emit_r = 0;
static double cnt_l = 0, cnt_r = 0;

static uint32_t g_millis = 0;
static uint32_t g_stop_at = 0xFFFFFFFFu;
static int g_quiet = 0;

uint32_t CarBoard_Millis(void) { return g_millis; }
void CarBoard_BeepFor(uint16_t ms) { (void)ms; }

void Motor_SetSpeed(int16_t left, int16_t right)
{
    cmd_l = left; cmd_r = right;
}
void Motor_Stop(void) { cmd_l = cmd_r = 0; }
Motor_State_t Motor_GetState(void) { Motor_State_t m; memset(&m, 0, sizeof(m)); return m; }
void Motor_SetLeft(Motor_Direction_t d, uint16_t s) { (void)d; (void)s; }
void Motor_SetRight(Motor_Direction_t d, uint16_t s) { (void)d; (void)s; }

static double pwm_to_mmps(double pwm)
{
    double v = pwm * 0.95;
    if (v > 700) v = 700;
    if (v < -700) v = -700;
    return v;
}

void Encoder_Clear(void) { cnt_l = cnt_r = 0; cnt_emit_l = cnt_emit_r = 0; }
Encoder_Sample_t Encoder_GetSampleAndClear(void)
{
    Encoder_Sample_t s;
    double dl = cnt_l - cnt_emit_l;
    double dr = cnt_r - cnt_emit_r;
    cnt_emit_l = cnt_l;
    cnt_emit_r = cnt_r;
    s.LeftDelta = (int16_t)lround(dl);
    s.RightDelta = (int16_t)lround(dr);
    s.LeftTotal = (int32_t)lround(cnt_l);
    s.RightTotal = (int32_t)lround(cnt_r);
    return s;
}
void Encoder_Init(void) {}
Encoder_Count_t Encoder_GetCount(void) { Encoder_Count_t c; c.LeftCount = 0; c.RightCount = 0; return c; }
Track_SensorFrame_t Track_ReadSensors(void) { Track_SensorFrame_t f; memset(&f, 0, sizeof(f)); return f; }

#ifndef TRACK_SRC
#define TRACK_SRC "../Hardware/Track_Control.c"
#endif
#include TRACK_SRC

static const char *phase_name(int ph)
{
    static const char *n[] = {"FIND_ENTRY","SELECT_ENTRY","ON_HEXAGON","FIND_EXIT","SELECT_EXIT","ON_OUTER_LINE","JUNCTION_LOST","REJOIN_EXIT"};
    if (ph < 0 || ph > 7) return "?";
    return n[ph];
}

static uint8_t sample_bits(void)
{
    double fx = car_x + cos(car_th) * g_baroff;
    double fy = car_y + sin(car_th) * g_baroff;
    double lx = sin(car_th), ly = -cos(car_th);   /* car's left */
    fx += lx * g_barlat; fy += ly * g_barlat;
    uint8_t m = 0;
    int i;
    for (i = 0; i < 5; i++) {
        double off = (2 - i) * g_pitch;
        double px = fx + lx * off, py = fy + ly * off;
        if (black_at(px, py)) m |= (uint8_t)(1u << (4 - i));
    }
    return m;
}

static void physics_step(double dt)
{
    double ta = pwm_to_mmps(cmd_l) * g_gain_l, tb = pwm_to_mmps(cmd_r) * g_gain_r;
    double a = 1.0 - exp(-dt / 0.06);
    double v, w;
    wheel_l += (ta - wheel_l) * a;
    wheel_r += (tb - wheel_r) * a;
    v = 0.5 * (wheel_l + wheel_r);
    w = (wheel_l - wheel_r) / wheelbase; /* y-down screen coords */
    car_x += v * cos(car_th) * dt;
    car_y += v * sin(car_th) * dt;
    car_th += w * dt;
    cnt_l += wheel_l * dt * counts_per_mm;
    cnt_r += wheel_r * dt * counts_per_mm;
}

/* ---------------- scenarios ---------------- */
static void track_straight(double x0, double x1)
{
    seg(x0, 0, x1, 0);
}

static void track_gap(double x0, double g0, double g1, double x1)
{
    seg(x0, 0, g0, 0);
    seg(g1, 0, x1, 0);
}

/* regular hexagon, side a, top vertex on the line at (cx,0), body below (y+) */
static void track_hex(double cx, double a)
{
    double h = a * sqrt(3.0) / 2.0;
    double xs[6] = { cx, cx + h, cx + h, cx, cx - h, cx - h };
    double ys[6] = { 0, a / 2, a * 1.5, 2 * a, a * 1.5, a / 2 };
    poly(xs, ys, 6);
}

static void track_jog(double x0, double x1, double dy)
{
    seg(x0, 0, x1, 0);
    seg(x1, dy, x1 + 1800, dy);
}

static void track_cross(double cx)
{
    seg(cx, -600, cx, 600);
}

static int run_sim(const char *name, int ms, int trace)
{
    Car_ControlState_t st;
    int t;
    int last_l = 0, last_r = 0, maxjump = 0;
    int cycles = 0;
    double maxy = 0, miny = 0;
    int settle = -1, offband = 0;
    double peak = 0.0, tmax = -1e9, tmin = 1e9;
    printf("== %s\n", name);
    memset(&st, 0, sizeof(st));
    int st_prev_bits = -1;
    st.Mode = CAR_MODE_TRACK;
    Track_Control_Reset(&st);
    for (t = 0; t < ms; t++) {
        uint8_t bits;
        g_millis = (uint32_t)t;
        physics_step(0.001);
        if (t % 3 == 0) {
            bits = sample_bits();
            if (getenv("SIMBITS") && bits != st_prev_bits) {
                st_prev_bits = bits;
                printf("   bits %2d at t=%5d (x=%.0f y=%.0f th=%.0f phase=%s)\n", bits, t, car_x, car_y, car_th*180.0/M_PI, phase_name(route.phase));
            }
            Track_Control_Observe(&st, (uint32_t)t, bits);
        }
        if (t % g_period == 0) {
            bits = sample_bits();
            Track_Control_RunMask(&st, (uint32_t)t, bits);
            cycles++;
            if (abs((int)cmd_l - last_l) > maxjump) maxjump = abs((int)cmd_l - last_l);
            if (abs((int)cmd_r - last_r) > maxjump) maxjump = abs((int)cmd_r - last_r);
            last_l = (int)cmd_l; last_r = (int)cmd_r;
            {
                double ay = fabs(car_y);
                if (t > 200 && ay > peak) peak = ay;
                if (settle < 0) {
                    if (ay < 1.5) { if (t > 200) settle = t; }
                } else if (ay > 2.5) { settle = -1; }
            }
            if (t > ms - 1500) { if (car_y > tmax) tmax = car_y; if (car_y < tmin) tmin = car_y; }
            if (car_y > maxy) maxy = car_y;
            if (car_y < miny) miny = car_y;
            if (trace && (t % 360 == 0))
                printf("t=%5d x=%7.1f y=%6.1f th=%6.1f bits=%2d cmd=%4d/%4d st=%d ph=%-12s side=%d gap=%d trav=%5d yaw=%5d v=%5.1f\n",
                       t, car_x, car_y, car_th * 180.0 / M_PI, bits, (int)cmd_l, (int)cmd_r,
                       (int)st.TrackState, phase_name(route.phase), route.side, gap.phase,
                       route.travel, route.yaw, wheel_l);
        }
    }
    printf("end x=%.1f y=%.1f th=%.1f maxy=%.1f miny=%.1f maxjump=%d cycles=%d peak=%.2f settle=%d tail=%.2f\n",
           car_x, car_y, car_th * 180.0 / M_PI, maxy, miny, maxjump, cycles, peak, settle, (tmax > tmin) ? (tmax - tmin) : 0.0);
    return 0;
}

int main(int argc, char **argv)
{
    const char *sc = argc > 1 ? argv[1] : "straight";
    int ms = argc > 2 ? atoi(argv[2]) : 8000;
    int trace = argc > 3 ? atoi(argv[3]) : 1;
    if (argc > 4) g_pitch = atof(argv[4]);
    if (argc > 5) g_baroff = atof(argv[5]);
    if (argc > 6) g_barlat = atof(argv[6]);
    if (argc > 7) { g_gain_l = atof(argv[7]); g_gain_r = 1.0; }
    if (argc > 8) g_period = atoi(argv[8]);
    if (argc > 9) g_y0 = atof(argv[9]);
    car_x = -200; car_y = g_y0; car_th = 0;
    if (!strcmp(sc, "straight")) { track_straight(-400, 4000); run_sim("straight", ms, trace); }
    else if (!strcmp(sc, "gap")) {
        track_gap(-400, 1200, 1320, 3200);
        run_sim("gap120", ms, trace);
    } else if (!strcmp(sc, "hex")) {
        double a = (argc > 10) ? atof(argv[10]) : 440.0;
        track_straight(-400, 4000); track_hex(2000, a);
        run_sim("hex", ms, trace);
    } else if (!strcmp(sc, "step")) {
        track_straight(-400, 4000);
        run_sim("step", ms, trace);
    } else if (!strcmp(sc, "corner")) {
        seg(-400, 0, 1500, 0);
        seg(1500, 0, 1500, 1600);
        run_sim("corner90", ms, trace);
    } else if (!strcmp(sc, "box")) {
        seg(-400, 0, 4000, 0);
        seg(1200, 0, 1200, 400);
        seg(1200, 400, 1600, 400);
        seg(1600, 400, 1600, 0);
        run_sim("box400", ms, trace);
    } else if (!strcmp(sc, "seek")) {
        seg(-400, 0, 1200, 0);
        seg(1450, 0, 3200, 0);
        run_sim("seekgap250", ms, trace);
    } else if (!strcmp(sc, "deadend")) {
        track_straight(-400, 1200);
        run_sim("deadend", ms, trace);
    } else if (!strcmp(sc, "cross")) {
        track_straight(-400, 4000); track_cross(2000);
        run_sim("cross", ms, trace);
    } else {
        printf("unknown scenario\n");
    }
    return 0;
}
