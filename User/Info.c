#include "Info.h"
#include "Settings.h"
#include "Serial.h"
#include "OLED.h"
#include "Key.h"
#include <stdio.h>
#include <string.h>
#include <stdint.h>

/* a 在上电时清零，退出信息页后保留。 */
static int32_t value;

/* 先验证整行，再更新 a。累积绝对值前检查溢出，支持 -2147483648。 */
static int parseInteger(const char *text, int32_t *result)
{
    int negative = (*text == '-');
    uint32_t magnitude = 0;
    uint32_t limit = negative ? 2147483648UL : 2147483647UL;
    if (negative || *text == '+') ++text;
    if (*text == '\0') return 0;
    while (*text) {
        uint32_t digit;
        if (*text < '0' || *text > '9') return 0;
        digit = (uint32_t)(*text++ - '0');
        if (magnitude > (limit - digit) / 10U) return 0;
        magnitude = magnitude * 10U + digit;
    }
    if (negative && magnitude == 2147483648UL) *result = INT32_MIN;
    else *result = negative ? -(int32_t)magnitude : (int32_t)magnitude;
    return 1;
}

static void drawValue(void)
{
    OLED_ClearArea(0, 32, 128, 16);
    OLED_Printf(0, 32, OLED_8X16, "a = %ld", (long)value);
    OLED_UpdateArea(0, 32, 128, 16);
}

void Info_Page(void)
{
    char command[SERIAL_LINE_SIZE], reply[16];
    Serial_Reset();
    OLED_Clear();
    OLED_ShowString(0, 0, "Name " STUDENT_NAME, OLED_6X8);
    OLED_ShowString(0, 16, "ID   " STUDENT_ID, OLED_8X16);
    OLED_ShowString(0, 52, "GET A          4 BACK", OLED_6X8);
    OLED_Update();
    drawValue();
    for (;;) {
        if (Key_GetNum() == 4) return;
        if (!Serial_ReadLine(command)) continue;
        if (strcmp(command, "GET A") == 0) {
            sprintf(reply, "%ld\r\n", (long)value);
            Serial_Write(reply);
        } else if (parseInteger(command, &value)) {
            drawValue();
        } else {
            Serial_Write("ERR\r\n");
        }
    }
}
