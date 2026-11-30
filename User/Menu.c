#include "Menu.h"
#include "Info.h"
#include "CarBoard.h"
#include "Key.h"
#include "OLED.h"
#include "PanelIO.h"
#include "TrackSettings.h"

/* 两级菜单共用行选择。先更新箭头，再反显整行。 */
static void drawRow(char *label, int row, int selected)
{
    int y = row * 16;
    OLED_ClearArea(0, y, 128, 16);
    OLED_ShowString(12, y, label, OLED_8X16);
    if (selected) {
        OLED_ShowChar(0, y, '>', OLED_8X16);
        OLED_ReverseArea(0, y, 128, 16);
    }
}

static int selectItem(char *const items[], int selected, int allowBack)
{
    int row, previous;
    OLED_Clear();
    for (row = 0; row < 4; ++row) drawRow(items[row], row, row == selected);
    OLED_Update();
    for (;;) {
        previous = selected;
        switch (Key_GetNum()) {
        case 1: selected = (selected + 3) % 4; break;
        case 2: selected = (selected + 1) % 4; break;
        case 3: return selected;
        case 4: if (allowBack) return -1; continue;
        default: continue;
        }
        drawRow(items[previous], previous, 0);
        drawRow(items[selected], selected, 1);
        OLED_UpdateArea(0, previous * 16, 128, 16);
        OLED_UpdateArea(0, selected * 16, 128, 16);
    }
}

static void speedSettings(void)
{
    uint16_t speed = TrackSettings_Speed();
    char *status = "PWM";
    uint8_t key;
    OLED_Clear();
    for (;;) {
        OLED_ShowString(0, 0, "基础速度", OLED_8X16);
        OLED_Printf(72, 0, OLED_8X16, "%u", (unsigned)speed);
        OLED_ClearArea(0, 16, 128, 16);
        OLED_ShowString(0, 16, status, OLED_8X16);
        OLED_ShowString(0, 32, "1 -      2 +", OLED_8X16);
        OLED_ShowString(0, 48, "3 SAVE   4 BACK", OLED_8X16);
        OLED_Update();
        do { key = Key_GetNum(); } while (!key);
        if (key == 4) return;
        if (key == 3) status = TrackSettings_Save(speed) ? "SAVED" : "SAVE ERROR";
        if (key == 1 && speed > TRACK_SPEED_MIN) { speed -= TRACK_SPEED_STEP; status = "EDIT"; }
        if (key == 2 && speed < TRACK_SPEED_MAX) { speed += TRACK_SPEED_STEP; status = "EDIT"; }
    }
}

static void extraMenu(void)
{
    static char *const items[] = {"随机巡线", "速度设置", "蓝牙遥控", "速度测试"};
    int selected = 0;
    for (;;) {
        selected = selectItem(items, selected, 1);
        if (selected < 0) return;
        switch (selected) {
        case 0: CarMenu_RunTrack("RANDOM", 2); break;
        case 1: speedSettings(); break;
        case 2: CarMenu_Remote(); break;
        case 3: CarMenu_RunTrack("SPEED", 1); break;
        }
    }
}


/* P0、P1 对应灯 1、2。一次 I2C 写操作同时更新两个灯。 */
static void showLamps(uint8_t mask)
{
    Panel_Leds(mask);
    OLED_ShowString(0, 0,  mask & 1 ? "LED1 ON " : "LED1 OFF", OLED_8X16);
    OLED_ShowString(0, 16, mask & 2 ? "LED2 ON " : "LED2 OFF", OLED_8X16);
    OLED_ShowString(0, 48, Panel_Present() ? "1 BOTH 2 ALT 4 BACK" : "CHECK PCF8574", OLED_6X8);
    OLED_Update();
}

static void ledPage(void)
{
    uint8_t mask = 0, alternating = 0;
    uint32_t changed = 0;
    OLED_Clear();
    showLamps(mask);
    for (;;) {
        uint8_t key = Key_GetNum();
        uint32_t now = CarBoard_Millis();
        if (key == 4) {
            Panel_Leds(0);
            return;
        }
        if (key == 1) {
            alternating = 0;
            mask = mask == 3 ? 0 : 3;
        } else if (key == 2) {
            alternating = 1;
            mask = 1;
        } else if (alternating && now - changed >= 500U) {
            mask ^= 3U;
        } else {
            continue;
        }
        changed = now;
        showLamps(mask);
    }
}

void Menu_Main(void)
{
    static char *const pages[] = {"LED控制", "信息显示", "巡线功能", "拓展功能"};
    switch (selectItem(pages, 0, 0)) {
    case 0: ledPage(); break;
    case 1: Info_Page(); break;
    case 2: CarMenu_RunTrack("MAP", 1); break;
    case 3: extraMenu(); break;
    }
}
