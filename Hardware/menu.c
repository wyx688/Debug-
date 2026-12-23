#include "stm32f10x.h"
#include "Key.h"
#include "OLED.h"
#include "LED.h"
#include "PanelIO.h"
#include "Serial.h"
#include "CarBoard.h"
#include "TrackSettings.h"
#include "menu.h"

/* 上电箭头放第一行。K1/K2 上下，K3 确认，K4 返回。
   只有板载两键时，Key.c 已将长按 K1/K2 处理成 K3/K4。 */
static int choose(char *const items[], int selected)
{
    int row;
    for (;;) {
        OLED_Clear();
        for (row = 0; row < 4; ++row)
            OLED_ShowString(14, row * 16, items[row], OLED_8X16);
        OLED_ShowChar(1, selected * 16, '>', OLED_8X16);
        OLED_ReverseArea(0, selected * 16, 128, 16);
        OLED_QueuePages(0, 7);
        for (;;) {
            uint8_t k = Key_GetNum();
            if (k == 3) return selected;
            if (k == 1 || k == 2) {
                selected = (selected + (k == 1 ? 3 : 1)) % 4;
                break;
            }
        }
    }
}

/* 每次只写一次 PCF8574，两个灯同时换相。没有扩展板时不假报亮灯。 */
static void lamps(void)
{
    uint8_t state = 0, last = 255;
    uint32_t phaseAt = 0;
    if (!Panel_Present()) Panel_Init();
    OLED_Clear();
    OLED_ShowString(0, 0, "LED控制", OLED_8X16);
    OLED_ShowString(0, 48, "1 ON/OFF  2 ALT", OLED_6X8);
    OLED_ShowString(0, 56, "4 BACK", OLED_6X8);
    OLED_QueuePages(0, 7);
    for (;;) {
        uint8_t key = Key_GetNum();
        uint32_t now = CarBoard_Millis();
        if (key == 4) { LED_Off(); return; }
        if (key == 1) state = state == 3U ? 0U : 3U;
        if (key == 2 && state != 1U && state != 2U) {
            state = 1U;
            phaseAt = now;
        }
        if ((state == 1U || state == 2U) && now - phaseAt >= 500U) {
            phaseAt += 500U;
            state ^= 3U;
        }
        if (last == state && Panel_Present()) continue;
        if (!Panel_Present() && last == 254U) continue;
        if (state == 3U) LED_On();
        else if (!state) LED_Off();
        else LED_Alternate(state == 1U);
        OLED_ClearArea(0, 16, 128, 32);
        if (Panel_Present()) {
            last = state;
            OLED_ShowString(0, 16, (state & 1U) ? "LED1  ON" : "LED1  OFF", OLED_8X16);
            OLED_ShowString(0, 32, (state & 2U) ? "LED2  ON" : "LED2  OFF", OLED_8X16);
        } else {
            last = 254U;
            OLED_ShowString(0, 16, "PCF8574  NAK", OLED_8X16);
            OLED_ShowString(0, 32, "PB8 PB9  0x20", OLED_6X8);
        }
        OLED_QueuePages(2, 5);
    }
}

static int32_t valueA;  /* 上电清零，切换菜单不清零。 */
static void showValue(void)
{
    OLED_ClearArea(0, 32, 128, 16);
    OLED_Printf(0, 32, OLED_8X16, "a = %ld", (long)valueA);
    OLED_QueuePages(4, 5);
}

static void info(void)
{
    static const char query[] = "GET A";
    uint8_t match = 0, negative = 0;
    uint32_t magnitude = 0, lastAt = 0;
    Serial_Select(SERIAL_INFO);
    OLED_Clear();
    OLED_ShowString(0, 0, "姓名:wangyuxi", OLED_8X16);
    OLED_ShowString(0, 16, "学号:32602198", OLED_8X16);
    showValue();
    OLED_ShowString(0, 52, "9600   GET A   4 BACK", OLED_6X8);
    OLED_QueuePages(0, 7);
    for (;;) {
        int32_t before = valueA;
        if (Key_GetNum() == 4) { Serial_Select(SERIAL_IDLE); return; }
        while (Serial_GetRxFlag()) {
            uint8_t c = Serial_GetRxData();
            uint32_t now = CarBoard_Millis();
            /* 允许上位机不带换行。连续数字属于同一帧，空闲后重新起算。 */
            if (now - lastAt > 90U) { magnitude = 0; negative = 0; match = 0; }
            lastAt = now;
            if (c >= 'a' && c <= 'z') c = (uint8_t)(c - 'a' + 'A');
            if (c >= '0' && c <= '9') {
                uint32_t digit = c - '0';
                uint32_t bound = negative ? 2147483648UL : 2147483647UL;
                magnitude = magnitude > (bound - digit) / 10U ? bound : 10U * magnitude + digit;
                valueA = negative ? (magnitude == 2147483648UL ? (-2147483647L - 1L) :
                                     -(int32_t)magnitude) : (int32_t)magnitude;
            } else {
                magnitude = 0;
                negative = c == '-';
            }
            if (c == query[match]) ++match;
            else match = c == 'G' ? 1U : 0U;
            if (match == sizeof(query) - 1U) {
                match = 0;
                Serial_Printf("%ld\r\n", (long)valueA);
            }
        }
        if (valueA != before) showValue();
    }
}

/* 两行速度和一个环岛速度都用真实的 mm/s。延后量从再次分线开始量，
   两组四项连续翻页。K3 确认并保存，K4 丢弃当前未保存的更改。 */
typedef struct {
    TrackSettingId id;
    char *name;
    char *unit;
} MenuField;
static const MenuField fields[TUNE_COUNT] = {
    {TUNE_CRUISE, "直线速度", "mm/s"},
    {TUNE_BEND,   "弯道速度", "mm/s"},
    {TUNE_RING,   "环岛速度", "mm/s"},
    {TUNE_DELAY,  "入环延后", "mm"},
    {TUNE_GAIN,   "纠偏力度", "%"},
    {TUNE_DAMPING,"转向阻尼", "%"},
    {TUNE_GAP,    "断路上限", "mm"},
    {TUNE_LAPS,   "目标圈数", ""}
};

static void edit(unsigned choice)
{
    const MenuField *item = &fields[choice];
    TrackSettingId id = item->id;
    const TrackSettingSpec *spec = TrackSettings_Spec(id);
    TrackParameters params = *TrackSettings_Get();
    int value = TrackSettings_Read(&params, id);
    int lo = spec->minimum, hi = spec->maximum;
    uint8_t key, error = 0U;
    /* 保证直线速度 >= 弯道速度 >= 环岛速度，屏幕给出当前可调范围。 */
    if (id == TUNE_CRUISE && lo < params.bend) lo = (params.bend + 9) / 10 * 10;
    if (id == TUNE_BEND && lo < params.ring) lo = params.ring;
    if (id == TUNE_BEND && hi > params.cruise) hi = params.cruise;
    if (id == TUNE_RING && hi > params.bend) hi = params.bend;
    for (;;) {
        OLED_Clear();
        OLED_ShowString(0, 0, item->name, OLED_8X16);
        OLED_Printf(77, 0, OLED_6X8, "%d..%d", lo, hi);
        OLED_Printf(0, 19, OLED_8X16, "%d %s", value, item->unit);
        if (error) OLED_ShowString(83, 21, "ERROR", OLED_6X8);
        if (id == TUNE_LAPS && !value) OLED_ShowString(28, 19, "手动停", OLED_8X16);
        OLED_Printf(0, 39, OLED_6X8, "1 -%u    2 +%u", (unsigned)spec->step, (unsigned)spec->step);
        OLED_ShowString(0, 54, "3 SAVE     4 BACK", OLED_6X8);
        OLED_QueuePages(0, 7);
        do { key = Key_GetNum(); } while (!key);
        if (key == 4) return;
        if (key == 1 && value - spec->step >= lo) value -= spec->step;
        if (key == 2 && value + spec->step <= hi) value += spec->step;
        if (key == 3) {
            if (TrackSettings_Set(&params, id, (uint16_t)value) && TrackSettings_SaveAll(&params))
                return;
            error = 1U;
        }
    }
}

static void settings(void)
{
    unsigned row, choice = 0;
    for (;;) {
        uint8_t k;
        const TrackParameters *active = TrackSettings_Get();
        OLED_Clear();
        for (row = 0; row < 4; ++row) {
            unsigned n = (choice / 4) * 4 + row;
            unsigned value = TrackSettings_Read(active, fields[n].id);
            OLED_ShowString(12, 16 * row, fields[n].name, OLED_8X16);
            OLED_Printf(82, 16 * row, OLED_8X16, "%3u", value);
            if (fields[n].id == TUNE_GAIN || fields[n].id == TUNE_DAMPING)
                OLED_ShowChar(106, 16 * row, '%', OLED_8X16);
        }
        OLED_ShowChar(0, (choice % 4) * 16, '>', OLED_8X16);
        OLED_ReverseArea(0, (choice % 4) * 16, 128, 16);
        OLED_QueuePages(0, 7);
        do { k = Key_GetNum(); } while (!k);
        if (k == 4) return;
        if (k == 1) choice = (choice + TUNE_COUNT - 1U) % TUNE_COUNT;
        if (k == 2) choice = (choice + 1U) % TUNE_COUNT;
        if (k == 3) edit(choice);
    }
}

void Menu_Run(void)
{
    static char *const items[] = {"LED控制", "信息显示", "巡线功能", "拓展功能"};
    int row = 0;
    for (;;) {
        row = choose(items, row);
        switch (row) {
        case 0: lamps(); break;
        case 1: info(); break;
        case 2: CarMenu_RunLine(); break;
        case 3: settings(); break;
        }
    }
}
