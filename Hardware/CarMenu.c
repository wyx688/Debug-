#include "CarBoard.h"
#include "App_Config.h"
#include "Encoder.h"
#include "Key.h"
#include "Motor.h"
#include "OLED.h"
#include "Track.h"
#include "Track_Control.h"
#include "TrackSettings.h"
#include "Serial.h"

#include <string.h>

#define START_BEEP_MS 120U

static char *const statuses[] = {"READY", "RUN", "DONE", "STOP", "LOST", "ENCODER"};
static char *const motions[] = {"FOLLOW", "GAP", "CORNER", "FORK", "ARC"};

static uint8_t blackMask(void)
{
    Track_SensorFrame_t f = Track_ReadSensors();
    uint8_t mask = (f.Left << 4) | (f.MidLeft << 3) | (f.Center << 2) |
                   (f.MidRight << 1) | f.Right;
    return TRACK_ACTIVE_LEVEL == Bit_SET ? mask : (mask ^ 31U);
}

static void drawSensors(uint8_t bits)
{
    unsigned i;
    for (i = 0; i < 5; ++i)
        OLED_ShowChar(10 + 25*i, 24, (bits & (16U >> i)) ? '1' : '0', OLED_8X16);
    OLED_QueuePages(3, 4);
}

void CarMenu_RunTrack(char *title, uint8_t laps)
{
    uint32_t sampleAt, displayAt;
    uint8_t shown = 255U, bits = blackMask(), key;
    int selectable = !strcmp(title, "MAP");
    enum { LINE_MODE, MAP_MODE, ARC_TEST };
    static char *const names[] = {"LINE", "MAP", "ARC+GAP"};
    int mode = selectable || !strcmp(title, "SPEED") ? MAP_MODE : LINE_MODE;
    int align = 0;
    uint16_t speed = TrackSettings_Speed();
    char command[SERIAL_LINE_SIZE];
    Track_Ready();
    Serial_Reset();
    OLED_Clear();
    OLED_ShowString(0, 0, title, OLED_8X16);
    {
        static char *const labels[] = {"L2", "L1", "C", "R1", "R2"};
        unsigned i;
        for (i = 0; i < 5; ++i)
            OLED_ShowString(8 + 25*i, 16, labels[i], OLED_6X8);
    }
    OLED_ShowString(0, 56, selectable ? "1 GO 2 MODE 3 X 4 ESC" : "1 START 3 STOP 4 BACK", OLED_6X8);
    OLED_Update();
    sampleAt = displayAt = CarBoard_Millis() - 100U;
    for (;;) {
        uint32_t now = CarBoard_Millis();
        int received = Serial_ReadLine(command);
        key = Key_GetNum();
        if (key == 4) {
            Track_Halt(now);
            CarBoard_BeepFor(0);
            return;
        }
        if (selectable && key == 2 && Track_Status() != LAP_RUNNING) {
            mode = (mode + 1) % 3;
            align = 0;
            Track_Ready();
            OLED_ClearArea(0, 0, 64, 16);
            OLED_ShowString(0, 0, names[mode], OLED_8X16);
            OLED_QueuePages(0, 1);
        }
        if (key == 3 || (received && !strcmp(command, "stop"))) {
            Track_Halt(now);
            CarBoard_BeepFor(0);
        } else if (Track_Status() != LAP_RUNNING && (key == 1 || (received && !strcmp(command, "track")))) {
            bits = blackMask();
            Encoder_Clear();
            if (mode == LINE_MODE)
                align = (bits == 0);
            else
                align = !Track_StartMap(now, bits, speed, mode == ARC_TEST);
            if (align) { displayAt = now - 100U; continue; }
            if (mode == LINE_MODE) Track_Start(now, bits, laps, speed);
            CarBoard_BeepFor(START_BEEP_MS);
            sampleAt = now;
            displayAt = now - 100U;
        }
        if (now - sampleAt >= 10U) {
            Encoder_Sample_t sample = Encoder_GetSampleAndClear();
            bits = blackMask();
            sampleAt = now;
            Track_Step(now, bits, sample.LeftDelta, sample.RightDelta);
        }
        if (now - displayAt >= 100U) {
            uint32_t t = Track_Time(now);
            displayAt = now;
            if (shown != bits) { drawSensors(bits); shown = bits; }
            OLED_ClearArea(72, 0, 56, 16);
            OLED_ShowString(72, 0, Track_Status() == LAP_RUNNING ?
                            motions[Track_Motion()] : (align ? (mode == LINE_MODE ? "ON LINE" : "ON BAR") : statuses[Track_Status()]), OLED_8X16);
            OLED_ClearArea(0, 40, 128, 16);
            OLED_Printf(0, 43, OLED_6X8, "%lu.%02lus", (unsigned long)(t / 1000U),
                        (unsigned long)(t % 1000U / 10U));
            if (mode == ARC_TEST) OLED_ShowString(82, 43, "TEST", OLED_6X8);
            else OLED_Printf(82, 43, OLED_6X8, "LAP %u/%u", (unsigned)Track_Laps(), (unsigned)laps);
            OLED_QueuePages(0, 1);
            OLED_QueuePages(5, 6);
        }
    }
}


/* 上位机按住方向时每 200 ms 续发。断连后 600 ms 自动停车。 */
static void drive(char action, int speed)
{
    const char *status = "STOP";
    switch (action) {
    case 'f': Motor_SetSpeed(speed, speed); status = "FORWARD"; break;
    case 'b': Motor_SetSpeed(-speed, -speed); status = "BACKWARD"; break;
    case 'l': Motor_SetSpeed(0, speed); status = "LEFT"; break;
    case 'r': Motor_SetSpeed(speed, 0); status = "RIGHT"; break;
    default: Motor_Stop(); break;
    }
    Serial_Write(status);
    Serial_Write("\r\n");
    OLED_ClearArea(0, 22, 128, 16);
    OLED_ShowString(0, 22, (char *)status, OLED_8X16);
    OLED_UpdateArea(0, 22, 128, 16);
}

void CarMenu_Remote(void)
{
    char line[SERIAL_LINE_SIZE], active = 'x';
    int speed = TrackSettings_Speed();
    uint32_t lastCommand = CarBoard_Millis();
    Serial_Reset();
    OLED_Clear();
    OLED_ShowString(0, 0, "蓝牙遥控", OLED_8X16);
    OLED_ShowString(0, 48, "3 STOP   4 BACK", OLED_8X16);
    OLED_Update();
    drive('x', speed);
    for (;;) {
        uint32_t now = CarBoard_Millis();
        uint8_t key = Key_GetNum();
        char next = active;
        int requestedStop = 0;
        if (key == 4) {
            drive('x', speed);
            return;
        }
        if (Serial_ReadLine(line) && line[1] == '\0' && strchr("fblrx", line[0])) {
            next = line[0];
            requestedStop = (next == 'x');
            lastCommand = now;
        }
        if (key == 3 || now - lastCommand >= 600U) next = 'x';
        if (next != active || requestedStop) {
            active = next;
            drive(active, speed);
        }
    }
}
