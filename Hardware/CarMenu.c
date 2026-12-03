#include "CarBoard.h"
#include "App_Config.h"
#include "Bluetooth.h"
#include "Encoder.h"
#include "Key.h"
#include "Manual_Control.h"
#include "Motor.h"
#include "OLED.h"
#include "Track.h"
#include "Track_Control.h"
#include "LapTrack.h"
#include "TrackSettings.h"
#include "Serial.h"

#define START_BEEP_MS 120U
#define IMU_START_WAIT_MS 1600U
/* Original 72 MHz firmware in the Keil simulator: 35.86-35.90 ms
   per control loop, including its full OLED transfer and 20 ms delay. */
#define LINE_PERIOD_MS 36U

static char *const statuses[] = {"READY", "RUN", "DONE", "STOP", "LOST", "ENCODER", "BLACK", "SPIN"};
static char *const motions[] = {"FOLLOW", "GAP", "CORNER", "FORK"};

/* Encoder pulses belong to the command from the preceding sampling interval. */
#define TRACK_LOG_SIZE 96U
typedef struct {
    uint32_t duration;
    int32_t leftTicks, rightTicks;
    uint16_t leftPwm, rightPwm;
    uint8_t bits, motion;
} TrackLogEntry;

static TrackLogEntry trackLog[TRACK_LOG_SIZE];
static unsigned logNext, logCount;
static uint32_t logSince;

static void recordTrack(uint32_t now, uint8_t bits, int left, int right, int terminal)
{
    TrackLogEntry *entry = NULL;
    TrackMotion motion;
    Motor_State_t motor;
    if (logCount) {
        entry = &trackLog[(logNext + TRACK_LOG_SIZE - 1U) % TRACK_LOG_SIZE];
        entry->duration = now - logSince;
        entry->leftTicks += left;
        entry->rightTicks += right;
    }
    if (Track_Status() != LAP_RUNNING && !terminal) return;
    motion = Track_Motion();
    motor = Motor_GetState();
    if (!terminal && entry && entry->bits == bits && entry->motion == motion &&
        entry->leftPwm == motor.LeftSpeed && entry->rightPwm == motor.RightSpeed) return;
    entry = &trackLog[logNext];
    *entry = (TrackLogEntry){0};
    entry->bits = bits;
    entry->motion = (uint8_t)motion;
    entry->leftPwm = motor.LeftSpeed;
    entry->rightPwm = motor.RightSpeed;
    logSince = now;
    logNext = (logNext + 1U) % TRACK_LOG_SIZE;
    if (logCount < TRACK_LOG_SIZE) ++logCount;
}

static void showTrackLog(unsigned page)
{
    unsigned row, age, i;
    OLED_Clear();
    OLED_Printf(0, 0, OLED_6X8, "LOG %u/%u %s", page + 1U, (logCount + 1U) / 2U,
                statuses[Track_Status()]);
    for (row = 0; row < 2U; ++row) {
        char mask[6];
        int y = 8 + 24 * (int)row;
        const TrackLogEntry *e;
        age = page * 2U + row;
        if (age >= logCount) break;
        e = &trackLog[(logNext + TRACK_LOG_SIZE - 1U - age) % TRACK_LOG_SIZE];
        for (i = 0; i < 5U; ++i) mask[i] = (e->bits & (16U >> i)) ? '1' : '0';
        mask[5] = 0;
        OLED_Printf(0, y, OLED_6X8, "%s %s %lums", motions[e->motion], mask, (unsigned long)e->duration);
        OLED_Printf(0, y + 8, OLED_6X8, "PWM %u/%u", (unsigned)e->leftPwm, (unsigned)e->rightPwm);
        OLED_Printf(0, y + 16, OLED_6X8, "ENC %ld/%ld", (long)e->leftTicks, (long)e->rightTicks);
    }
    OLED_ShowString(0, 56, "2 OLDER   3 CLOSE", OLED_6X8);
    OLED_Update();
}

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

static void drawTrackPage(char *title, uint8_t originalLine)
{
    OLED_Clear();
    OLED_ShowString(0, 0, title, OLED_8X16);
    {
        static char *const labels[] = {"L2", "L1", "C", "R1", "R2"};
        unsigned i;
        for (i = 0; i < 5; ++i)
            OLED_ShowString(8 + 25*i, 16, labels[i], OLED_6X8);
    }
    OLED_ShowString(0, 56, originalLine ? "1GO 2MPU 3STOP 4BACK" : "1GO 2LOG 3STOP 4BACK", OLED_6X8);
    OLED_Update();
}

static void drawImuStatus(TrackImuStatus status)
{
    static char *const labels[] = {"OFF", "CAL", "OK", "BUS", "NAK", "ID", "CFG", "IO"};
    OLED_ClearArea(40, 0, 32, 16);
    OLED_ShowString(40, 0, "MPU", OLED_6X8);
    if (status == TRACK_IMU_BAD_ID)
        OLED_Printf(40, 8, OLED_6X8, "ID%02X", (unsigned)TrackImu_ChipId());
    else if (status == TRACK_IMU_READY)
        OLED_ShowString(40, 8, TrackImu_UsesSharedBus() ? "OK H4" : "OK P4", OLED_6X8);
    else
        OLED_ShowString(40, 8, labels[status], OLED_6X8);
}

static void runTrackPage(char *title, uint8_t laps, uint8_t originalLine)
{
    uint32_t sampleAt, displayAt, edgeAt = 0;
    uint8_t shown = 255U, bits = blackMask(), key, startPending = 0U;
    uint32_t startRequestedAt = 0U;
    uint8_t imuEnabled = 0U, showLogKey = 0U;
    TrackImuStatus imuStatus = TRACK_IMU_OFF;
    Car_ControlState_t line = {CAR_MODE_TRACK};
    uint32_t period = originalLine ? LINE_PERIOD_MS : 5U;
    int logPage = -1;
    logNext = logCount = 0;
    Track_Ready();
    Serial_Select(SERIAL_CAR);
    drawTrackPage(title, originalLine);
    if (originalLine) Track_Control_SetImu((TrackImuSample){0});
    sampleAt = displayAt = CarBoard_Millis() - 100U;
    for (;;) {
        uint32_t now = CarBoard_Millis();
        Bluetooth_Command_t cmd;
        if (imuEnabled) {
            TrackImu_Poll(now, Track_Status() != LAP_RUNNING);
            now = CarBoard_Millis();
            imuStatus = TrackImu_Status(now);
            Track_Control_SetImu(TrackImu_GetSample());
        }
        if (originalLine && Track_Status() == LAP_RUNNING && now - edgeAt >= 3U) {
            edgeAt = now;
            bits = blackMask();
            Track_LineMark(now, bits);
            if (Track_Status() == LAP_RUNNING) Track_Control_Observe(&line, now, bits);
        }
        if (now - sampleAt >= period) {
            bits = blackMask();
            sampleAt += period;
            if (now - sampleAt >= period) sampleAt = now;
            if (originalLine) Track_LineMark(now, bits);
            if (Track_Status() == LAP_RUNNING) {
                Encoder_Sample_t sample;
                if (originalLine) {
                    Track_Control_RunMask(&line, now, bits);
                    sample = line.Encoder;
                    Track_ObserveLine(now, line.TrackState, &sample);
                } else {
                    sample = Encoder_GetSampleAndClear();
                    Track_Step(now, bits, sample.LeftDelta, sample.RightDelta);
                }
                recordTrack(now, bits, sample.LeftDelta, sample.RightDelta,
                            originalLine && (Track_Status() == LAP_LOST || Track_Status() == LAP_ENCODER ||
                                             Track_Status() == LAP_SPIN));
            }
        }
        cmd = readCommand(now);
        key = Key_GetNum();
        if (key == 4) {
            Track_Halt(now);
            CarBoard_BeepFor(0);
            Serial_Select(SERIAL_IDLE);
            return;
        }
        if (Track_Status() != LAP_RUNNING) {
            if (logCount && ((key == 2 && (!originalLine || logPage >= 0)) ||
                             (originalLine && key == 3 && logPage < 0 && !startPending))) {
                logPage = (logPage + 1) % (int)((logCount + 1U) / 2U);
                showTrackLog((unsigned)logPage);
                key = 0;
            } else if (originalLine && key == 2 && logPage < 0 &&
                       imuStatus != TRACK_IMU_CALIBRATING && imuStatus != TRACK_IMU_READY) {
                TrackImu_Init();
                imuEnabled = 1;
                now = CarBoard_Millis();
                imuStatus = TrackImu_Status(now);
                Track_Control_SetImu(TrackImu_GetSample());
                displayAt = now - 100U;
            }
        }
        if (logPage >= 0 && (key == 1 || key == 3 || cmd == BT_CMD_TRACK_MODE)) {
            logPage = -1;
            drawTrackPage(title, originalLine);
            showLogKey = 0U;
            shown = 255U;
            now = CarBoard_Millis();
            displayAt = now - 100U;
        }
        if (key == 3 || cmd == BT_CMD_STOP) {
            startPending = 0;
            Track_Halt(now);
            CarBoard_BeepFor(0);
        } else if (!startPending && Track_Status() != LAP_RUNNING &&
                   (key == 1 || cmd == BT_CMD_TRACK_MODE)) {
            startPending = 1;
            startRequestedAt = now;
        }
        if (startPending && (imuStatus != TRACK_IMU_CALIBRATING ||
                             now - startRequestedAt >= IMU_START_WAIT_MS)) {
            startPending = 0;
            bits = blackMask();
            if (originalLine) {
                Track_Control_Reset(&line);
                Track_BeginRun(now, bits, laps);
                Track_LineMark(now, bits);
            } else {
                Encoder_Clear();
                Track_Start(now, bits, laps, TrackSettings_Speed());
            }
            logNext = logCount = 0;
            if (!originalLine) recordTrack(now, bits, 0, 0, 0);
            CarBoard_BeepFor(START_BEEP_MS);
            sampleAt = originalLine ? now - period : now;
            displayAt = now - 100U;
        }
        if (logPage < 0 && now - displayAt >= 100U) {
            uint32_t t = Track_Time(now);
            displayAt = now;
            if (shown != bits) { drawSensors(bits); shown = bits; }
            if (originalLine) {
                uint8_t logKey = Track_Status() != LAP_RUNNING && logCount && !startPending;
                if (logKey != showLogKey) {
                    showLogKey = logKey;
                    OLED_ClearArea(0, 56, 128, 8);
                    OLED_ShowString(0, 56, logKey ? "1GO 2MPU 3LOG 4BACK" :
                                                   "1GO 2MPU 3STOP 4BACK", OLED_6X8);
                    OLED_QueuePages(7, 7);
                }
                drawImuStatus(imuStatus);
            }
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

void CarMenu_RunLine(void)
{
    runTrackPage("LINE", 1, 1);
}

void CarMenu_RunTrack(char *title, uint8_t laps)
{
    runTrackPage(title, laps, 0);
}

static void remoteReport(Bluetooth_Command_t state)
{
    static const char *const serialNames[] = {"STOP","FORWARD","BACKWARD","LEFT","RIGHT","STOP"};
    static char *const screenNames[] = {"Í£Ö¹","Ç°½ø","ºóÍË","×ó×ª","ÓÒ×ª","Í£Ö¹"};
    const char *p = serialNames[state];
    while (*p) {
        while (USART_GetFlagStatus(BLUETOOTH_USART, USART_FLAG_TXE) == RESET) {}
        USART_SendData(BLUETOOTH_USART, (uint8_t)*p++);
    }
    while (USART_GetFlagStatus(BLUETOOTH_USART, USART_FLAG_TXE) == RESET) {}
    USART_SendData(BLUETOOTH_USART, '\r');
    while (USART_GetFlagStatus(BLUETOOTH_USART, USART_FLAG_TXE) == RESET) {}
    USART_SendData(BLUETOOTH_USART, '\n');
    OLED_ShowString(64, 16, screenNames[state], OLED_8X16);
    OLED_UpdateArea(64, 16, 32, 16);
}

static void remoteDrive(Car_ControlState_t *car, Bluetooth_Command_t cmd)
{
    car->Manual.DriveSpeed = 0;
    car->Manual.DirectLeftSpeed = car->Manual.DirectRightSpeed = 0;
    switch (cmd) {
    case BT_CMD_FORWARD:  car->Manual.DriveSpeed = 680; break;
    case BT_CMD_BACKWARD: car->Manual.DriveSpeed = -680; break;
    case BT_CMD_LEFT:
        car->Manual.DirectLeftSpeed = -204; car->Manual.DirectRightSpeed = 306; break;
    case BT_CMD_RIGHT:
        car->Manual.DirectLeftSpeed = 306; car->Manual.DirectRightSpeed = -204; break;
    default: Motor_Stop(); break;
    }
}

void CarMenu_Remote(void)
{
    Car_ControlState_t car = {CAR_MODE_MANUAL};
    Bluetooth_Command_t active = BT_CMD_STOP;
    uint32_t lastCmd, lastStep;
    Motor_Stop();
    OLED_Clear();
    OLED_ShowString(0, 0, "À¶ÑÀÒ£¿Ø", OLED_8X16);
    OLED_ShowString(0, 16, "×´Ì¬", OLED_8X16);
    /* Movement commands come from the Bluetooth controller. */
    OLED_ShowString(0, 48, "3 STOP   4 BACK", OLED_8X16);
    OLED_Update();
    Encoder_Clear();
    Serial_Select(SERIAL_CAR);
    remoteReport(BT_CMD_STOP);
    lastStep = lastCmd = CarBoard_Millis();
    for (;;) {
        uint32_t now = CarBoard_Millis();
        Bluetooth_Command_t cmd = readCommand(now);
        uint8_t key = Key_GetNum();
        if (key == 4) {
            remoteDrive(&car, BT_CMD_STOP);
            Manual_Control_Run(&car);
            remoteReport(BT_CMD_STOP);
            Serial_Select(SERIAL_IDLE);
            OLED_Clear();
            return;
        }
        if (cmd == BT_CMD_STOP && active == BT_CMD_STOP) remoteReport(BT_CMD_STOP);
        if (key == 3 || cmd == BT_CMD_MANUAL_MODE) cmd = BT_CMD_STOP;
        if (cmd >= BT_CMD_FORWARD && cmd <= BT_CMD_STOP) lastCmd = now;
        else if (now - lastCmd >= 600U) cmd = BT_CMD_STOP;
        if (cmd >= BT_CMD_FORWARD && cmd <= BT_CMD_STOP && cmd != active) {
            active = cmd;
            remoteDrive(&car, active);
            remoteReport(active);
        }
        if (now - lastStep >= 20U) {
            lastStep = now;
            car.Encoder = Encoder_GetSampleAndClear();
            Manual_Control_Run(&car);
        }
    }
}
