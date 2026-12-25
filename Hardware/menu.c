#include <stdint.h>
#include <string.h>
#include "Key.h"
#include "OLED.h"
#include "CarBoard.h"
#include "TrackSettings.h"
#include "menu.h"

#define CUSTOM_SPEED_STEP_AT 600U
#define CUSTOM_SPEED_STEP     25U
#define BEND_STEP_AT         250U
#define BEND_STEP             10U

typedef struct {
    char *label;
    uint16_t low, high, step;
} Option;

static char *const levels[] = {"稳行", "提速", "快速", "自定义"};
static char *const laps[] = {"手动", "一圈", "两圈"};
static const Option fields[] = {
    {"直道速度", CRUISE_MIN, CRUISE_MAX, 10},
    {"弯道速度", BEND_MIN, BEND_MAX, 5},
    {"占空上限", DUTY_MIN, DUTY_MAX, 2},
    {"比例 Kp", KP_MIN, KP_MAX, 5},
    {"积分 Ki", 0, KI_MAX, 5},
    {"微分 Kd", KD_MIN, KD_MAX, 5},
    {"转弯力度", TURN_MIN, TURN_MAX, 5}
};

char *Menu_ProfileName(void)
{
    unsigned i = TrackSettings_Profile(TrackSettings_Auto());
    return i < SPEED_COUNT ? levels[i] : "--";
}

static uint8_t waitKey(void)
{
    uint8_t k;
    OLED_QueuePages(0, 7);
    do { k = Key_GetNum(); } while (!k);
    return k;
}

/* K1/K2 上下，K3 确认，K4 返回。板载双键长按 K1/K2 等同 K3/K4。 */
static unsigned move(unsigned row, unsigned n, uint8_t k)
{
    if (k == 1U) return row ? row - 1U : n - 1U;
    if (k == 2U) return (row + 1U) % n;
    return row;
}

static uint8_t highlight(unsigned y)
{
    OLED_ShowChar(1, y, '>', OLED_8X16);
    OLED_ReverseArea(0, y, 128, 16);
    return waitKey();
}

static int ask(char *title)
{
    uint8_t k;
    OLED_Clear();
    OLED_ShowString(16, 10, title, OLED_8X16);
    OLED_ShowString(8, 38, "3确认   4返回", OLED_8X16);
    do { k = waitKey(); } while (k != 3U && k != 4U);
    return k == 3U;
}

/* 跨过步长分界时，加减使用同一段的步长，按一下可以原路退回。 */
static unsigned editStep(unsigned id, uint16_t v, uint8_t key)
{
    unsigned start = key == 1U && v ? v - 1U : v;
    if (id == 0U && start >= CUSTOM_SPEED_STEP_AT) return CUSTOM_SPEED_STEP;
    if (id == 1U && start >= BEND_STEP_AT) return BEND_STEP;
    return fields[id].step;
}

/* 页面上只编辑一项。K3 只确认草稿，K4 保留进入本页时的值。 */
static void edit(unsigned id, uint16_t *value)
{
    const Option *o = &fields[id];
    uint16_t v = *value;
    for (;;) {
        uint8_t k;
        OLED_Clear();
        OLED_ShowString(32, 0, o->label, OLED_8X16);
        if (id < 2U) OLED_Printf(v >= 1000U ? 28 : 32, 20, OLED_8X16, "%u mm/s", (unsigned)v);
        else OLED_Printf(48, 20, OLED_8X16, "%3u%%", (unsigned)v);
        OLED_ShowString(4, 46, "1减 2加 3定 4退", OLED_8X16);
        k = waitKey();
        if (k == 4U) return;
        if (k == 3U) { *value = v; return; }
        if (k == 1U || k == 2U) {
            unsigned step = editStep(id, v, k);
            if (k == 1U) v = v >= o->low + step ? v - step : o->low;
            else v = v + step <= o->high ? v + step : o->high;
        }
    }
}

static void group(TrackParameters *p, unsigned start, unsigned count)
{
    uint16_t *values[] = {&p->cruise, &p->bend, &p->pwm, &p->gain, &p->ki, &p->kd, &p->turn};
    unsigned i, row = 0U, top = count == 4U ? 0U : 8U;
    for (;;) {
        uint8_t k;
        OLED_Clear();
        for (i = 0; i < count; ++i) {
            unsigned j = start + i;
            unsigned y = top + 16U * i;
            OLED_ShowString(12, y, fields[j].label, OLED_8X16);
            OLED_Printf(91, y, OLED_8X16, j < 2U ? "%4u" : "%3u%%", (unsigned)*values[j]);
        }
        k = highlight(top + row * 16U);
        if (k == 4U) return;
        if (k == 3U) edit(start + row, values[start + row]);
        row = move(row, count, k);
    }
}

static void customize(void)
{
    static char *const names[] = {"速度动力", "转向 PID", "保存并启用"};
    TrackParameters draft = *TrackSettings_Custom();
    unsigned row = 0U, i;
    for (;;) {
        uint8_t k;
        OLED_Clear();
        for (i = 0; i < 3U; ++i)
            OLED_ShowString(24, 8 + 16*i, names[i], OLED_8X16);
        k = highlight(8 + 16*row);
        if (k == 4U) {
            if (!memcmp(&draft, TrackSettings_Custom(), sizeof(draft)) || ask("放弃修改？")) return;
        }
        if (k == 3U) {
            if (!row) group(&draft, 0, 3);
            else if (row == 1U) group(&draft, 3, 4);
            else {
                do {
                    if (TrackSettings_SaveAll(&draft)) return;
                } while (ask("保存失败重试"));
            }
        }
        row = move(row, 3, k);
    }
}

/* 档位和圈数各自确认，不改动另一项和已经保存的自定义参数。 */
static void choose(unsigned speed)
{
    TrackParameters draft = *TrackSettings_Auto();
    unsigned n = speed ? SPEED_COUNT : 3U;
    unsigned row = speed ? TrackSettings_Profile(&draft) : draft.laps;
    unsigned top = speed ? 0U : 8U;
    unsigned i;
    for (;;) {
        uint8_t k;
        OLED_Clear();
        for (i = 0; i < n; ++i) {
            unsigned y = top + 16U * i;
            if (speed) {
                TrackParameters t = draft;
                TrackSettings_Apply(&t, i);
                OLED_ShowString(12, y, levels[i], OLED_8X16);
                OLED_Printf(64, y, OLED_8X16, t.cruise >= 1000U ? "%umm/s" : "%u mm/s", (unsigned)t.cruise);
            } else OLED_ShowString(48, y, laps[i], OLED_8X16);
        }
        k = highlight(top + row * 16U);
        if (k == 4U) return;
        if (k == 3U) {
            if (speed) TrackSettings_Apply(&draft, row);
            else draft.laps = (uint16_t)row;
            do {
                if (TrackSettings_SaveAll(&draft)) return;
            } while (ask("保存失败重试"));
        }
        row = move(row, n, k);
    }
}

static void settings(void)
{
    static char *const names[] = {"速度档位", "目标圈数", "自定义调节", "恢复默认"};
    unsigned i, row = 0U;
    for (;;) {
        uint8_t k;
        OLED_Clear();
        for (i = 0; i < 4U; ++i)
            OLED_ShowString(12, i*16, names[i], OLED_8X16);
        OLED_ShowString(80, 0, Menu_ProfileName(), OLED_8X16);
        OLED_ShowString(80, 16, laps[TrackSettings_Auto()->laps], OLED_8X16);
        k = highlight(16*row);
        if (k == 4U) return;
        if (k == 3U) {
            if (row <= 1U) choose(row == 0U);
            else if (row == 2U) customize();
            else if (ask("全部恢复默认")) {
                while (!TrackSettings_Reset() && ask("保存失败重试")) {}
            }
        }
        row = move(row, 4U, k);
    }
}

void Menu_Run(void)
{
    static char *const items[] = {"巡线功能", "拓展功能"};
    unsigned row = 0U;
    for (;;) {
        uint8_t k;
        OLED_Clear();
        OLED_ShowString(32, 12, items[0], OLED_8X16);
        OLED_ShowString(32, 36, items[1], OLED_8X16);
        k = highlight(12 + 24*row);
        if (k == 3U) {
            if (row == 0U) CarMenu_RunLine();
            else settings();
        }
        row = move(row, 2U, k);
    }
}
