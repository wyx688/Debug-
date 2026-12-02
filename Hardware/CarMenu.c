#include "CarBoard.h"
#include "App_Config.h"
#include "Bluetooth.h"
#include "Encoder.h"
#include "Key.h"
#include "Motor.h"
#include "OLED.h"
#include "Track.h"
#include "Track_Control.h"
#include "Param.h"
#include "Serial.h"

#define START_BEEP_MS 120U

static char *const statuses[] = {"READY", "RUN", "DONE", "STOP", "LOST", "ENCODER"};
static char *const motions[] = {"FOLLOW", "GAP", "CORNER", "FORK"};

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

/* Drain a framed command atomically with respect to the USART3 interrupt. */
static Bluetooth_Command_t readCommand(uint32_t now)
{
    static uint32_t lastPoll;
    Bluetooth_Command_t cmd;
    uint32_t primask;
    if (now - lastPoll >= 10U) {
        lastPoll = now;
        Bluetooth_Task();
    }
    primask = __get_PRIMASK();
    __disable_irq();
    cmd = Bluetooth_GetCommand();
    Bluetooth_ClearCommand();
    __set_PRIMASK(primask);
    return cmd;
}

void CarMenu_RunTrack(char *title, uint8_t laps)
{
    uint32_t sampleAt, displayAt;
    uint8_t shown = 255U, bits = blackMask(), key;
    uint16_t speed = Param_GetSpeed();
    Track_Ready();
    Serial_Select(SERIAL_CAR);
    OLED_Clear();
    OLED_ShowString(0, 0, title, OLED_8X16);
    {
        static char *const labels[] = {"L2", "L1", "C", "R1", "R2"};
        unsigned i;
        for (i = 0; i < 5; ++i)
            OLED_ShowString(8 + 25*i, 16, labels[i], OLED_6X8);
    }
    OLED_ShowString(0, 56, "1 START 3 STOP 4 BACK", OLED_6X8);
    OLED_Update();
    sampleAt = displayAt = CarBoard_Millis() - 100U;
    for (;;) {
        uint32_t now = CarBoard_Millis();
        Bluetooth_Command_t cmd = readCommand(now);
        key = Key_GetNum();
        if (key == 4) {
            Track_Halt(now);
            CarBoard_BeepFor(0);
            Serial_Select(SERIAL_IDLE);
            return;
        }
        if (key == 3 || cmd == BT_CMD_STOP) {
            Track_Halt(now);
            CarBoard_BeepFor(0);
        } else if (Track_Status() != LAP_RUNNING && (key == 1 || cmd == BT_CMD_TRACK_MODE)) {
            bits = blackMask();
            Encoder_Clear();
            Track_Start(now, bits, laps, speed);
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
                            motions[Track_Motion()] : statuses[Track_Status()], OLED_8X16);
            OLED_ClearArea(0, 40, 128, 16);
            OLED_Printf(0, 43, OLED_6X8, "%lu.%02lus", (unsigned long)(t / 1000U),
                        (unsigned long)(t % 1000U / 10U));
            OLED_Printf(82, 43, OLED_6X8, "LAP %u/%u", (unsigned)Track_Laps(), (unsigned)laps);
            OLED_QueuePages(0, 1);
            OLED_QueuePages(5, 6);
        }
    }
}

