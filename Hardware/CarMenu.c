#include "CarBoard.h"
#include "App_Config.h"
#include "Bluetooth.h"
#include "Encoder.h"
#include "Key.h"
#include "Manual_Control.h"
#include "Motor.h"
#include "MotionControl.h"
#include "OLED.h"
#include "Track.h"
#include "Track_Control.h"
#include "LapTrack.h"
#include "TrackSettings.h"
#include "TrackProfile.h"
#include "Serial.h"
#include "ChassisConfig.h"
#include <stdlib.h>

#define START_BEEP_MS 120U
#define TRACK_EMERGENCY_BRAKE_MS 100U
#define IMU_START_WAIT_MS 1600U
/* Keep route timing and encoder units consistent with the 3 ms probe poll. */
#define LINE_PERIOD_MS CHASSIS_LINE_PERIOD_MS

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
static Bluetooth_Command_t readCommand(uint32_t now, uint8_t *driveLevel)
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
    if (driveLevel) *driveLevel = Bluetooth_GetDriveLevel();
    Bluetooth_ClearCommand();
    __set_PRIMASK(primask);
    return cmd;
}

static void drawTrackPage(char *title, uint8_t fixedCourse)
{
    OLED_Clear();
    OLED_ShowString(0, 0, title, OLED_8X16);
    {
        static char *const labels[] = {"L2", "L1", "C", "R1", "R2"};
        unsigned i;
        for (i = 0; i < 5; ++i)
            OLED_ShowString(8 + 25*i, 16, labels[i], OLED_6X8);
    }
    OLED_ShowString(0, 56, "1GO 2MPU 3STOP 4BACK", OLED_6X8);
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

typedef enum { LINE_MODE, RANDOM_MODE, SPEED_TEST_MODE } TrackPageMode;

static void runTrackPage(char *title, uint8_t laps, TrackPageMode mode)
{
    const uint8_t fixedCourse = mode != RANDOM_MODE;
    uint32_t sampleAt, displayAt, edgeAt = 0;
    uint8_t shown = 255U, bits = blackMask(), key, startPending = 0U;
    uint32_t startRequestedAt = 0U;
    uint8_t imuEnabled = 0U, showLogKey = 0U;
    uint8_t emergencyStopped = 0U, braking = 0U, completedLaps = 0U;
    uint32_t brakeAt = 0U;
    TrackImuStatus imuStatus = TRACK_IMU_OFF;
    Car_ControlState_t line = {CAR_MODE_TRACK};
    uint32_t period = fixedCourse ? LINE_PERIOD_MS : 5U;
    int logPage = -1;
    logNext = logCount = 0;
    TrackProfile_Select(mode == LINE_MODE ? TRACK_PROFILE_STABLE :
                        mode == SPEED_TEST_MODE ? TRACK_PROFILE_SPEED_TEST : TRACK_PROFILE_RANDOM);
    Track_Ready();
    Serial_Select(SERIAL_CAR);
    drawTrackPage(title, fixedCourse);
    Track_Control_SetImu((TrackImuSample){0});
    sampleAt = displayAt = CarBoard_Millis() - 100U;
    for (;;) {
        uint32_t now = CarBoard_Millis();
        Bluetooth_Command_t cmd = readCommand(now, NULL);
        key = Key_GetNum();
        now = CarBoard_Millis();
        if (braking && now - brakeAt >= TRACK_EMERGENCY_BRAKE_MS) {
            Motor_Stop();
            braking = 0U;
        }
        if (key == 4) {
            Track_Halt(now);
            CarBoard_BeepFor(0);
            Serial_Select(SERIAL_IDLE);
            return;
        }
        if ((key == 3 || cmd == BT_CMD_STOP ||
             (key == 2 && Track_Status() == LAP_RUNNING)) &&
            (Track_Status() == LAP_RUNNING || startPending)) {
            uint8_t wasRunning = Track_Status() == LAP_RUNNING;
            startPending = 0U;
            emergencyStopped = 1U;
            Track_Halt(now);
            CarBoard_BeepFor(0);
            if (wasRunning) {
                Motor_ShortBrake();
                brakeAt = now;
                braking = 1U;
                recordTrack(now, bits, 0, 0, 1);
            }
            key = 0U;
            cmd = BT_CMD_NONE;
        }
        if (imuEnabled) {
            TrackImu_Poll(now, Track_Status() != LAP_RUNNING);
            now = CarBoard_Millis();
            imuStatus = TrackImu_Status(now);
            Track_Control_SetImu(TrackImu_GetSample());
        }
        if (mode != LINE_MODE && Track_Status() == LAP_RUNNING) MotionControl_Poll(now);
        if (fixedCourse && Track_Status() == LAP_RUNNING && now - edgeAt >= 3U) {
            edgeAt = now;
            bits = blackMask();
            Track_LineMark(now, bits);
            if (Track_Status() == LAP_RUNNING) Track_Control_Observe(&line, now, bits);
        }
        if (now - sampleAt >= period) {
            bits = blackMask();
            sampleAt += period;
            if (now - sampleAt >= period) sampleAt = now;
            if (fixedCourse) Track_LineMark(now, bits);
            if (Track_Status() == LAP_RUNNING) {
                Encoder_Sample_t sample;
                if (fixedCourse) {
                    if (completedLaps != Track_Laps()) {
                        completedLaps = Track_Laps();
                        Track_Control_Reset(&line);
                    }
                    Track_Control_RunMask(&line, now, bits);
                    sample = line.Encoder;
                    Track_ObserveLine(now, line.TrackState, &sample);
                } else {
                    sample = Encoder_GetSampleAndClear();
                    Track_Step(now, bits, sample.LeftDelta, sample.RightDelta);
                }
                recordTrack(now, bits, sample.LeftDelta, sample.RightDelta,
                            fixedCourse && (Track_Status() == LAP_LOST || Track_Status() == LAP_ENCODER ||
                                             Track_Status() == LAP_SPIN));
            }
        }
        if (Track_Status() != LAP_RUNNING) {
            if (logCount && ((key == 2 && logPage >= 0) ||
                             (key == 3 && logPage < 0 && !startPending))) {
                logPage = (logPage + 1) % (int)((logCount + 1U) / 2U);
                showTrackLog((unsigned)logPage);
                key = 0;
            } else if (key == 2 && logPage < 0 &&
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
            drawTrackPage(title, fixedCourse);
            showLogKey = 0U;
            shown = 255U;
            now = CarBoard_Millis();
            displayAt = now - 100U;
        }
        if (key == 3 || cmd == BT_CMD_STOP) {
            startPending = 0;
            if (!braking) Track_Halt(now);
            CarBoard_BeepFor(0);
        } else if (!braking && !startPending && Track_Status() != LAP_RUNNING &&
                   (key == 1 || (!emergencyStopped && cmd == BT_CMD_TRACK_MODE))) {
            emergencyStopped = 0U;
            startPending = 1;
            startRequestedAt = now;
        }
        if (startPending && (imuStatus != TRACK_IMU_CALIBRATING ||
                             now - startRequestedAt >= IMU_START_WAIT_MS)) {
            startPending = 0;
            bits = blackMask();
            if (imuStatus != TRACK_IMU_READY) {
                displayAt = now - 100U;
                continue;
            }
            if (fixedCourse) {
                Track_Control_UseSpeedProfile(mode == SPEED_TEST_MODE ? TrackSettings_Speed() : 0U);
                Track_Control_Reset(&line);
                Track_BeginRun(now, bits, laps);
                Track_LineMark(now, bits);
            } else {
                uint16_t speed = TrackProfile_Parameters()->baseSpeed;
                if (speed > TRACK_RANDOM_SPEED_MAX) speed = TRACK_RANDOM_SPEED_MAX;
                Encoder_Clear();
                Track_Start(now, bits, laps, speed);
            }
            completedLaps = 0U;
            logNext = logCount = 0;
            if (!fixedCourse) recordTrack(now, bits, 0, 0, 0);
            CarBoard_BeepFor(START_BEEP_MS);
            sampleAt = fixedCourse ? now - period : now;
            displayAt = now - 100U;
        }
        /* H2.0: OLED 走软 SPI，一帧 20-30 ms。现在只在控制器空闲时刷新，
           刷新完立刻重采样并重对齐相位。 */
        if (logPage < 0 && now - displayAt >= 250U && !Track_Control_Busy()) {
            uint32_t t = Track_Time(now);
            displayAt = now;
            if (shown != bits) { drawSensors(bits); shown = bits; }
            {
                uint8_t logKey = Track_Status() != LAP_RUNNING && logCount && !startPending;
                if (logKey != showLogKey) {
                    showLogKey = logKey;
                    OLED_ClearArea(0, 56, 128, 8);
                    OLED_ShowString(0, 56, logKey ? "1GO 2MPU 3LOG 4BACK" :
                                                   "1GO 2MPU 3STOP 4BACK", OLED_6X8);
                    OLED_QueuePages(7, 7);
                }
            }
            drawImuStatus(imuStatus);
            OLED_ClearArea(72, 0, 56, 16);
            OLED_ShowString(72, 0, Track_Status() == LAP_RUNNING ?
                            motions[Track_Motion()] : statuses[Track_Status()], OLED_8X16);
            OLED_ClearArea(0, 40, 128, 16);
            OLED_Printf(0, 43, OLED_6X8, "%lu.%02lus", (unsigned long)(t / 1000U),
                        (unsigned long)(t % 1000U / 10U));
            if (mode == SPEED_TEST_MODE && Track_Status() == LAP_READY) {
                unsigned speed = TrackSettings_Speed();
                if (speed > TRACK_SPEED_TEST_MAX) speed = TRACK_SPEED_TEST_MAX;
                OLED_Printf(46, 43, OLED_6X8, "P%u", speed);
            }
            OLED_Printf(80, 43, OLED_6X8, "LAP %u/%u", (unsigned)Track_Laps(), (unsigned)laps);
            OLED_QueuePages(0, 1);
            OLED_QueuePages(5, 6);
            now = CarBoard_Millis();
            displayAt = now;
            sampleAt = now - period;
            bits = blackMask();
            shown = bits;
        }
    }
}

void CarMenu_RunLine(void)
{
    runTrackPage("LINE", (uint8_t)TrackSettings_Get()->targetLaps, LINE_MODE);
}

void CarMenu_RunTrack(char *title, uint8_t laps)
{
    runTrackPage(title, laps, RANDOM_MODE);
}

void CarMenu_RunSpeedTest(void)
{
    runTrackPage("M1.0", (uint8_t)TrackSettings_Get()->targetLaps, SPEED_TEST_MODE);
}

#define REMOTE_TIMEOUT_MS 450U
#define REMOTE_CONTROL_MS 20U

static int remoteMoving(Bluetooth_Command_t cmd)
{
    return (cmd >= BT_CMD_FORWARD && cmd <= BT_CMD_RIGHT) ||
           (cmd >= BT_CMD_FORWARD_LEFT && cmd <= BT_CMD_BACKWARD_RIGHT);
}

static char *remoteDirection(Bluetooth_Command_t cmd)
{
    switch (cmd) {
    case BT_CMD_FORWARD:        return "FORWARD";
    case BT_CMD_BACKWARD:       return "BACKWARD";
    case BT_CMD_LEFT:           return "LEFT";
    case BT_CMD_RIGHT:          return "RIGHT";
    case BT_CMD_FORWARD_LEFT:   return "FORWARD_LEFT";
    case BT_CMD_FORWARD_RIGHT:  return "FORWARD_RIGHT";
    case BT_CMD_BACKWARD_LEFT:  return "BACKWARD_LEFT";
    case BT_CMD_BACKWARD_RIGHT: return "BACKWARD_RIGHT";
    default:                   return "STOP";
    }
}

static void remoteReport(Bluetooth_Command_t state)
{
    Serial_SendString(remoteDirection(state));
    Serial_SendString("\r\n");
}

static void remoteReportSensors(void)
{
    char frame[] = "S 00000\r\n";
    uint8_t mask = blackMask();
    unsigned i;
    for (i = 0; i < 5U; ++i)
        frame[2U + i] = (mask & (16U >> i)) ? '1' : '0';
    Serial_SendString(frame);
}

static void remoteDraw(Bluetooth_Command_t state, uint8_t level)
{
    OLED_ClearArea(0, 16, 128, 24);
    OLED_ShowString(0, 16, remoteDirection(state), OLED_8X16);
    OLED_Printf(0, 32, OLED_6X8, "SPEED %u/3", (unsigned)level);
    OLED_QueuePages(2, 4);
}

static void remoteDrive(Car_ControlState_t *car, Bluetooth_Command_t cmd, uint8_t level)
{
    static const int16_t drive[] = {280, 450, 680};
    static const int16_t pivot[] = {215, 260, 306};
    int16_t speed = drive[level - 1U];
    int16_t outer = pivot[level - 1U];
    int16_t inner = (int16_t)(speed * 55 / 100);

    car->Manual.DriveSpeed = 0;
    car->Manual.DirectLeftSpeed = car->Manual.DirectRightSpeed = 0;
    switch (cmd) {
    case BT_CMD_FORWARD:  car->Manual.DriveSpeed = speed; break;
    case BT_CMD_BACKWARD: car->Manual.DriveSpeed = -speed; break;
    case BT_CMD_LEFT:
        car->Manual.DirectLeftSpeed = (int16_t)(-outer * 2 / 3);
        car->Manual.DirectRightSpeed = outer;
        break;
    case BT_CMD_RIGHT:
        car->Manual.DirectLeftSpeed = outer;
        car->Manual.DirectRightSpeed = (int16_t)(-outer * 2 / 3);
        break;
    case BT_CMD_FORWARD_LEFT:
        car->Manual.DirectLeftSpeed = inner;
        car->Manual.DirectRightSpeed = speed;
        break;
    case BT_CMD_FORWARD_RIGHT:
        car->Manual.DirectLeftSpeed = speed;
        car->Manual.DirectRightSpeed = inner;
        break;
    case BT_CMD_BACKWARD_LEFT:
        car->Manual.DirectLeftSpeed = -inner;
        car->Manual.DirectRightSpeed = -speed;
        break;
    case BT_CMD_BACKWARD_RIGHT:
        car->Manual.DirectLeftSpeed = -speed;
        car->Manual.DirectRightSpeed = -inner;
        break;
    default:
        Manual_Control_Run(car);
        break;
    }
}

void CarMenu_Remote(void)
{
    Car_ControlState_t car = {CAR_MODE_MANUAL};
    Bluetooth_Command_t active = BT_CMD_STOP;
    uint8_t level = 3U;
    uint8_t localStop = 0U;
    uint8_t sensorsRequested = 0U;
    uint32_t lastCmd, lastStep;

    remoteDrive(&car, BT_CMD_STOP, level);
    OLED_Clear();
    OLED_ShowString(0, 0, "BT REMOTE", OLED_8X16);
    remoteDraw(active, level);
    OLED_ShowString(0, 48, "3 STOP   4 BACK", OLED_8X16);
    OLED_Update();
    Encoder_Clear();
    Serial_Select(SERIAL_CAR);
    remoteReport(active);
    lastStep = lastCmd = CarBoard_Millis();
    for (;;) {
        uint32_t now = CarBoard_Millis();
        uint8_t requestedLevel;
        Bluetooth_Command_t cmd = readCommand(now, &requestedLevel);
        uint8_t key = Key_GetNum();

        if (key == 4) {
            remoteDrive(&car, BT_CMD_STOP, level);
            remoteReport(BT_CMD_STOP);
            Serial_Select(SERIAL_IDLE);
            OLED_Clear();
            return;
        }
        if (cmd == BT_CMD_STOP) localStop = 0U;
        if (key == 3) {
            localStop = active != BT_CMD_STOP || remoteMoving(cmd);
            cmd = BT_CMD_STOP;
        } else if (cmd == BT_CMD_MANUAL_MODE) cmd = BT_CMD_STOP;

        if (remoteMoving(cmd) && !localStop) {
            lastCmd = now;
            if (active != cmd || (requestedLevel && requestedLevel != level)) {
                active = cmd;
                if (requestedLevel) level = requestedLevel;
                remoteDrive(&car, active, level);
                remoteDraw(active, level);
                remoteReport(active);
            }
        } else if (cmd == BT_CMD_STOP || (active != BT_CMD_STOP && now - lastCmd >= REMOTE_TIMEOUT_MS)) {
            active = BT_CMD_STOP;
            remoteDrive(&car, active, level);
            remoteDraw(active, level);
            remoteReport(active);
        } else if (cmd == BT_CMD_REMOTE_STATUS) {
            remoteReport(active);
        } else if (cmd == BT_CMD_REMOTE_SENSORS) {
            sensorsRequested = 1U;
        }
        if (now - lastStep >= REMOTE_CONTROL_MS) {
            lastStep = now;
            car.Encoder = Encoder_GetSampleAndClear();
            Manual_Control_Run(&car);
            if (sensorsRequested) {
                sensorsRequested = 0U;
                remoteReportSensors();
            }
        }
        OLED_Service(now);
    }
}
