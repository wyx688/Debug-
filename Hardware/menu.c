#include <stdint.h>
#include "Key.h"
#include "OLED.h"
#include "CarBoard.h"
#include "TrackSettings.h"
#include "menu.h"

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

/* 只保留两个入口。上电直接选中巡线，返回时仍选中原来那一行。
   仅有板载双键时，长按 K1 确认、长按 K2 返回。 */
void Menu_Run(void)
{
    static char *const items[] = {"巡线功能", "拓展功能"};
    unsigned row = 0U;
    for (;;) {
        uint8_t key;
        const TrackParameters *tune = TrackSettings_Get();
        OLED_Clear();
        OLED_ShowString(1, 0, "低速稳定", OLED_8X16);
        OLED_Printf(78, 4, OLED_6X8, "%u mm/s", (unsigned)tune->cruise);
        OLED_ShowString(32, 16, items[0], OLED_8X16);
        OLED_ShowString(32, 32, items[1], OLED_8X16);
        OLED_ShowChar(12, 16 + 16 * row, '>', OLED_8X16);
        OLED_ReverseArea(0, 16 + 16 * row, 128, 16);
        OLED_ShowString(8, 48, "1/2选择  3确认", OLED_8X16);
        OLED_QueuePages(0, 7);
        do { key = Key_GetNum(); } while (!key || key == 4U);
        if (key == 1U || key == 2U) row ^= 1U;
        else if (key == 3U) {
            if (!row) CarMenu_RunLine();
            else settings();
        }
    }
}
