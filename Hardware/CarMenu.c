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
#include "TrackSettings.h"
#include "Serial.h"

#define START_BEEP_MS 120U

static char *const statuses[] = {"READY", "RUN", "DONE", "STOP", "LOST", "ENCODER"};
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

static void recordTrack(uint32_t now, uint8_t bits, int left, int right)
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
    if (Track_Status() != LAP_RUNNING) return;
    motion = Track_Motion();
    motor = Motor_GetState();
    if (entry && entry->bits == bits && entry->motion == motion &&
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

static void drawTrackPage(char *title)
{
    OLED_Clear();
    OLED_ShowString(0, 0, title, OLED_8X16);
    {
        static char *const labels[] = {"L2", "L1", "C", "R1", "R2"};
        unsigned i;
        for (i = 0; i < 5; ++i)
            OLED_ShowString(8 + 25*i, 16, labels[i], OLED_6X8);
    }
    OLED_ShowString(0, 56, "1GO 2LOG 3STOP 4BACK", OLED_6X8);
    OLED_Update();
}

void CarMenu_RunTrack(char *title, uint8_t laps)
{
    uint32_t sampleAt, displayAt;
    uint8_t shown = 255U, bits = blackMask(), key;
    uint16_t speed = TrackSettings_Speed();
    int logPage = -1;
    logNext = logCount = 0;
    Track_Ready();
    Serial_Select(SERIAL_CAR);
    drawTrackPage(title);
    sampleAt = displayAt = CarBoard_Millis() - 100U;
    for (;;) {
        uint32_t now = CarBoard_Millis();
        Bluetooth_Command_t cmd;
        if (now - sampleAt >= 5U) {
            Encoder_Sample_t sample = Encoder_GetSampleAndClear();
            bits = blackMask();
            sampleAt = now;
            if (Track_Status() == LAP_RUNNING) {
                Track_Step(now, bits, sample.LeftDelta, sample.RightDelta);
                recordTrack(now, bits, sample.LeftDelta, sample.RightDelta);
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
        if (key == 2 && Track_Status() != LAP_RUNNING && logCount) {
            logPage = (logPage + 1) % (int)((logCount + 1U) / 2U);
            showTrackLog((unsigned)logPage);
        }
        if (logPage >= 0 && (key == 1 || key == 3 || cmd == BT_CMD_TRACK_MODE)) {
            logPage = -1;
            drawTrackPage(title);
            shown = 255U;
            now = CarBoard_Millis();
            displayAt = now - 100U;
        }
        if (key == 3 || cmd == BT_CMD_STOP) {
            Track_Halt(now);
            CarBoard_BeepFor(0);
        } else if (Track_Status() != LAP_RUNNING && (key == 1 || cmd == BT_CMD_TRACK_MODE)) {
            bits = blackMask();
            Encoder_Clear();
            Track_Start(now, bits, laps, speed);
            logNext = logCount = 0;
            recordTrack(now, bits, 0, 0);
            CarBoard_BeepFor(START_BEEP_MS);
            sampleAt = now;
            displayAt = now - 100U;
        }
        if (logPage < 0 && now - displayAt >= 100U) {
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

#define MOTOR_TEST_PWM 300
#define MOTOR_TEST_TRIM_MAX 60
#define MOTOR_TEST_SAMPLE_MS 100U
#define MOTOR_TEST_COMPARE_MS 500U
#define MOTOR_TEST_NO_PULSE_MS 600U
#define MOTOR_TEST_DURATION_MS 2000U
#define MOTOR_TEST_COAST_MS 350U

void CarMenu_MotorTest(void)
{
    Encoder_Sample_t enc = {0};
    int32_t prevLeft = 0, prevRight = 0;
    int16_t trim = 0;
    long samePwmDiff = 0, speedDiff = 0;
    int direction = 0, running = 0, coasting = 0, baselineReady = 0;
    uint32_t start = 0, stoppedAt = 0, sampleAt = 0, displayAt = 0;
    uint32_t leftPulseAt = 0, rightPulseAt = 0;
    char *status = "READY";
    Motor_Stop();
    OLED_Clear();
    OLED_ShowString(0, 0, "READY", OLED_8X16);
    OLED_ShowString(0, 56, "1FWD 2REV 3STOP 4BACK", OLED_6X8);
    OLED_Update();
    for (;;) {
        uint8_t key = Key_GetNum();
        uint32_t now = CarBoard_Millis();
        if (key == 4) { Motor_Stop(); return; }
        if (running) {
            uint32_t elapsed = now - start;
            char *stopReason = NULL;
            enc = Encoder_GetSampleAndClear();
            if (enc.LeftDelta) leftPulseAt = now;
            if (enc.RightDelta) rightPulseAt = now;
            if (key == 3) stopReason = "STOP";
            else if (now - leftPulseAt >= MOTOR_TEST_NO_PULSE_MS)
                stopReason = now - rightPulseAt >= MOTOR_TEST_NO_PULSE_MS ? "NO ENC" : "NO L";
            else if (now - rightPulseAt >= MOTOR_TEST_NO_PULSE_MS) stopReason = "NO R";
            else if (elapsed >= MOTOR_TEST_DURATION_MS) stopReason = "DONE";
            if (now - sampleAt >= MOTOR_TEST_SAMPLE_MS) {
                /* Signs can differ on mirrored encoders. Preserve signed totals
                   on screen and use pulse magnitudes to balance speed. */
                long left = enc.LeftTotal - prevLeft;
                long right = enc.RightTotal - prevRight;
                if (left < 0) left = -left;
                if (right < 0) right = -right;
                speedDiff = (left - right) * 100L / (long)(now - sampleAt);
                prevLeft = enc.LeftTotal;
                prevRight = enc.RightTotal;
                sampleAt = now;
                if (!baselineReady && elapsed >= MOTOR_TEST_COMPARE_MS) {
                    baselineReady = 1;
                    samePwmDiff = speedDiff;
                    status = "SYNC";
                }
                if (baselineReady && left && right && !stopReason) {
                    long adjusted = trim + speedDiff * 2L;
                    if (adjusted > MOTOR_TEST_TRIM_MAX) adjusted = MOTOR_TEST_TRIM_MAX;
                    if (adjusted < -MOTOR_TEST_TRIM_MAX) adjusted = -MOTOR_TEST_TRIM_MAX;
                    trim = (int16_t)adjusted;
                    Motor_SetSpeed(direction * (MOTOR_TEST_PWM - trim),
                                   direction * (MOTOR_TEST_PWM + trim));
                }
            }
            if (stopReason) {
                Motor_Stop();
                status = stopReason;
                running = 0;
                coasting = 1;
                stoppedAt = now;
            }
        } else if (coasting) {
            if (now - stoppedAt >= MOTOR_TEST_COAST_MS) coasting = 0;
        } else if (key == 1 || key == 2) {
            direction = (key == 1) ? 1 : -1;
            Encoder_Clear();
            enc = (Encoder_Sample_t){0};
            prevLeft = prevRight = 0;
            trim = 0;
            samePwmDiff = speedDiff = 0;
            baselineReady = 0;
            leftPulseAt = rightPulseAt = sampleAt = start = now;
            running = 1;
            status = "EQUAL";
            Motor_SetSpeed(direction * MOTOR_TEST_PWM, direction * MOTOR_TEST_PWM);
        }
        if (now - displayAt >= 100U) {
            displayAt = now;
            OLED_ClearArea(0, 0, 128, 48);
            if (direction) OLED_Printf(0, 0, OLED_8X16, "%s %s", direction < 0 ? "REV" : "FWD", status);
            else OLED_ShowString(0, 0, status, OLED_8X16);
            OLED_Printf(0, 20, OLED_6X8, "L %+ld R %+ld", (long)enc.LeftTotal, (long)enc.RightTotal);
            OLED_Printf(0, 32, OLED_6X8, "EQ %+ld D100 %+ld", samePwmDiff, speedDiff);
            OLED_QueuePages(0, 5);
        }
    }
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
    Car_ControlState_t car = {0};
    Bluetooth_Command_t active = BT_CMD_STOP;
    uint32_t lastCmd, lastStep;
    uint8_t imu;
    Motor_Stop();
    OLED_Clear();
    OLED_ShowString(0, 0, "À¶ÑÀÒ£¿Ø", OLED_8X16);
    OLED_ShowString(0, 16, "×´Ì¬", OLED_8X16);
    /* Movement commands come from the Bluetooth controller. */
    OLED_ShowString(0, 48, "3 STOP   4 BACK", OLED_8X16);
    OLED_Update();
    imu = MPU_Init() == 0;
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
            CarBoard_BeepFor(0);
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
            if (active == BT_CMD_STOP) CarBoard_BeepFor(START_BEEP_MS);
            if (cmd == BT_CMD_STOP) CarBoard_BeepFor(0);
            active = cmd;
            if (cmd == BT_CMD_FORWARD || cmd == BT_CMD_BACKWARD) MPU6050_ResetYaw(0.0f);
            remoteDrive(&car, active);
            remoteReport(active);
        }
        if (now - lastStep >= 20U) {
            if (imu) {
                MPU6050_UpdateAttitude((float)(now - lastStep) / 1000.0f);
                car.MpuAttitude = MPU6050_GetAttitude();
            }
            lastStep = now;
            car.Encoder = Encoder_GetSampleAndClear();
            Manual_Control_Run(&car);
        }
    }
}
