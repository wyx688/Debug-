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

/* 拓展页内直接修改。K3 进入和保存，K4 取消，整组参数一起生效。
   恢复默认也须二次确认。失败时保留原值，不在行车时擦写 Flash。 */
static void settings(void)
{
    static char *const names[] = {"速度档位", "目标圈数", "恢复默认"};
    static char *const speeds[] = {"慢行", "稳行", "标准"};
    static char *const laps[] = {"手动", "一圈", "两圈"};
    const TrackParameters defaults = LINE_DEFAULTS;
    TrackParameters draft = *TrackSettings_Get();
    uint8_t editing = 0U, error = 0U;
    unsigned row, choice = 0U;
    for (;;) {
        unsigned level = TrackSettings_Profile(&draft);
        uint8_t k;
        if (level >= SPEED_COUNT || draft.laps > 2U) {
            draft = defaults;
            level = SPEED_STEADY;
        }
        OLED_Clear();
        for (row = 0U; row < 3U; ++row)
            OLED_ShowString(11, 16 * row, names[row], OLED_8X16);
        OLED_ShowString(88, 0, speeds[level], OLED_8X16);
        OLED_ShowString(88, 16, laps[draft.laps], OLED_8X16);
        if (editing && choice == 2U) OLED_ShowString(88, 32, "确认", OLED_8X16);
        OLED_ShowChar(0, 16 * choice, editing ? '*' : '>', OLED_8X16);
        OLED_ReverseArea(editing ? 82 : 0, 16 * choice, editing ? 46 : 128, 16);
        OLED_ShowString(1, 54, error ? "ERROR  3RETRY 4BACK" :
                        !editing ? "1UP 2DN  3SET  4BACK" :
                        choice == 2U ? "3 RESET       4BACK" :
                        "1-  2+   3SAVE 4BACK", OLED_6X8);
        OLED_QueuePages(0, 7);
        do { k = Key_GetNum(); } while (!k);
        error = 0U;
        if (k == 4U) {
            if (!editing) return;
            draft = *TrackSettings_Get();
            editing = 0U;
        } else if (k == 3U) {
            if (!editing) {
                editing = 1U;
                if (choice == 2U) draft = defaults;
            } else if (TrackSettings_SaveAll(&draft)) editing = 0U;
            else error = 1U;
        } else if (k == 1U || k == 2U) {
            unsigned step = k == 1U ? 2U : 1U;
            if (!editing) choice = (choice + step) % 3U;
            else if (choice == 0U)
                TrackSettings_Apply(&draft, (level + step) % SPEED_COUNT);
            else if (choice == 1U) draft.laps = (uint16_t)((draft.laps + step) % 3U);
        }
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
