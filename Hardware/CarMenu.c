#include "CarBoard.h"
#include "App_Config.h"
#include "LineRun.h"
#include "Encoder.h"
#include "Track.h"
#include "TrackImu.h"
#include "Motor.h"
#include "Key.h"
#include "OLED.h"
#include "Serial.h"
#include "Bluetooth.h"

#define BEEP_MS 120U
#define BRAKE_MS 100U
#define REMOTE_TIMEOUT_MS 450U

/* 蓝牙遥测的固定字段偏移；总长 74 字节，协议与电脑端 PROTOCOL.md v1 一致。 */
#define TM_OFF_SEQ          5U
#define TM_OFF_UPTIME       7U
#define TM_OFF_ELAPSED     11U
#define TM_OFF_RESULT      15U
#define TM_OFF_PHASE       16U
#define TM_OFF_MASK        17U
#define TM_OFF_FLAGS       18U
#define TM_OFF_LAPS        19U
#define TM_OFF_RINGS       20U
#define TM_OFF_CROSSES     21U
#define TM_OFF_GAPS        22U
#define TM_OFF_BENDS       23U
#define TM_OFF_LEFT_PWM    24U
#define TM_OFF_RIGHT_PWM   26U
#define TM_OFF_MAX_STEP    28U
#define TM_OFF_GYRO_MISS   30U
#define TM_OFF_FLT_SPEED   32U
#define TM_OFF_FLT_AIMV    36U
#define TM_OFF_FLT_AIMW    40U
#define TM_OFF_FLT_ERROR   44U
#define TM_OFF_FLT_REF     48U
#define TM_OFF_FLT_LSPEED  52U
#define TM_OFF_FLT_RSPEED  56U
#define TM_OFF_FLT_YAW_RATE 60U
#define TM_OFF_FLT_YAW     64U
#define TM_OFF_FLT_DIST    68U
#define TM_OFF_CRC         72U

static uint8_t readLine(void)
{
    Track_SensorFrame_t f = Track_ReadSensors();
    uint8_t mask = (f.Left << 4) | (f.MidLeft << 3) | (f.Center << 2) |
                   (f.MidRight << 1) | f.Right;
    return TRACK_ACTIVE_LEVEL == Bit_SET ? mask : (mask ^ 31U);
}

static void drawBase(void)
{
    static char *const heads[] = {"L2", "L1", "C", "R1", "R2"};
    unsigned i;
    OLED_Clear();
    for (i = 0; i < 5U; ++i)
        OLED_ShowString(8 + 25*i, 16, heads[i], OLED_6X8);
    OLED_QueuePages(0, 7);
}

static void drawSensors(uint8_t bits)
{
    unsigned i;
    for (i = 0; i < 5U; ++i)
        OLED_ShowChar(10 + 25*i, 24, bits & (16U >> i) ? '1' : '0', OLED_8X16);
    OLED_QueuePages(3, 4);
}

/* BT 仅在停车状态按 K3 后允许手控。不通过串口自动发车。 */
static Bluetooth_Command_t command(uint32_t now, uint8_t *level)
{
    static uint32_t lastRead;
    uint32_t primask;
    Bluetooth_Command_t cmd;
    if (now - lastRead >= 10U) { lastRead = now; Bluetooth_Task(); }
    primask = __get_PRIMASK();
    __disable_irq();
    cmd = Bluetooth_GetCommand();
    *level = Bluetooth_GetDriveLevel();
    Bluetooth_ClearCommand();
    __set_PRIMASK(primask);
    return cmd;
}

static char *direction(Bluetooth_Command_t cmd)
{
    switch (cmd) {
    case BT_CMD_FORWARD: return "FORWARD";
    case BT_CMD_BACKWARD: return "BACKWARD";
    case BT_CMD_LEFT: return "LEFT";
    case BT_CMD_RIGHT: return "RIGHT";
    case BT_CMD_FORWARD_LEFT: return "FORWARD_LEFT";
    case BT_CMD_FORWARD_RIGHT: return "FORWARD_RIGHT";
    case BT_CMD_BACKWARD_LEFT: return "BACKWARD_LEFT";
    case BT_CMD_BACKWARD_RIGHT: return "BACKWARD_RIGHT";
    default: return "STOP";
    }
}

static void report(Bluetooth_Command_t state)
{
    Serial_SendString(direction(state));
    Serial_SendString("\r\n");
}

static void sendLine(uint8_t bits)
{
    unsigned i;
    char buf[] = "S 00000\r\n";
    for (i = 0; i < 5U; ++i) buf[i+2] = bits & (16U >> i) ? '1' : '0';
    Serial_SendString(buf);
}

static void tmPutU16(uint8_t *p, uint16_t v)
{
    p[0] = (uint8_t)(v & 0xFFU);
    p[1] = (uint8_t)((v >> 8) & 0xFFU);
}

static void tmPutU32(uint8_t *p, uint32_t v)
{
    p[0] = (uint8_t)(v & 0xFFU);
    p[1] = (uint8_t)((v >> 8) & 0xFFU);
    p[2] = (uint8_t)((v >> 16) & 0xFFU);
    p[3] = (uint8_t)((v >> 24) & 0xFFU);
}

static void tmPutFloat(uint8_t *p, float v)
{
    union { float f; uint32_t u; } raw;
    raw.f = v;
    tmPutU32(p, raw.u);
}

/* CRC-16/CCITT-FALSE：poly 0x1021，init 0xFFFF，覆盖帧头、序号和全部浮点负载。 */
static uint16_t tmCrc16(const uint8_t *p, uint16_t n)
{
    uint16_t crc = 0xFFFFU;
    uint8_t bit;
    while (n--) {
        crc ^= (uint16_t)((uint16_t)*p++ << 8);
        for (bit = 0U; bit < 8U; ++bit)
            crc = (crc & 0x8000U) ? (uint16_t)((crc << 1) ^ 0x1021U) : (uint16_t)(crc << 1);
    }
    return crc;
}

/*
 * 只读 Pilot_Report() 的快照，不改任何控制状态。
 * 整帧在栈外的静态缓冲构建完再交给中断队列；队列满则本帧丢弃，主循环不等串口。
 */
static void telemetrySend(uint32_t now, uint8_t bits)
{
    static uint8_t f[SERIAL_TM_FRAME_BYTES];
    static uint16_t seq;
    const Report *r = Pilot_Report();
    uint8_t flags = 0U;
    uint16_t crc;

    if (r->signsReady) flags |= 1U;
    if (r->gyroGood) flags |= 2U;
    if (r->inRing) flags |= 4U;
    if (r->entering) flags |= 8U;
    f[0] = 0xA5U;                 /* 魔数高字节 */
    f[1] = 0x5AU;                 /* 魔数低字节 */
    f[2] = 1U;                    /* 协议版本 */
    f[3] = 0x01U;                 /* 帧类型：行驶快照 */
    f[4] = 59U;                   /* v1 固定标志，保留与原接收端的兼容性 */
    tmPutU16(&f[TM_OFF_SEQ], seq);
    tmPutU32(&f[TM_OFF_UPTIME], now);
    tmPutU32(&f[TM_OFF_ELAPSED], r->elapsed);
    f[TM_OFF_RESULT] = (uint8_t)r->result;
    f[TM_OFF_PHASE] = (uint8_t)r->phase;
    f[TM_OFF_MASK] = bits & 31U;
    f[TM_OFF_FLAGS] = flags;
    f[TM_OFF_LAPS] = r->laps;
    f[TM_OFF_RINGS] = r->rings;
    f[TM_OFF_CROSSES] = r->crosses;
    f[TM_OFF_GAPS] = r->gaps;
    f[TM_OFF_BENDS] = r->bends;
    tmPutU16(&f[TM_OFF_LEFT_PWM], (uint16_t)r->leftPwm);
    tmPutU16(&f[TM_OFF_RIGHT_PWM], (uint16_t)r->rightPwm);
    tmPutU16(&f[TM_OFF_MAX_STEP], r->maxStep);
    tmPutU16(&f[TM_OFF_GYRO_MISS], r->gyroMisses);
    tmPutFloat(&f[TM_OFF_FLT_SPEED], r->speed);
    tmPutFloat(&f[TM_OFF_FLT_AIMV], r->aimV);
    tmPutFloat(&f[TM_OFF_FLT_AIMW], r->aimW);
    tmPutFloat(&f[TM_OFF_FLT_ERROR], r->error);
    tmPutFloat(&f[TM_OFF_FLT_REF], r->reference);
    tmPutFloat(&f[TM_OFF_FLT_LSPEED], r->leftSpeed);
    tmPutFloat(&f[TM_OFF_FLT_RSPEED], r->rightSpeed);
    tmPutFloat(&f[TM_OFF_FLT_YAW_RATE], r->yawRate);
    tmPutFloat(&f[TM_OFF_FLT_YAW], r->yaw);
    tmPutFloat(&f[TM_OFF_FLT_DIST], r->distance); /* 编码器里程，单位 mm。 */
    crc = tmCrc16(f, TM_OFF_CRC);
    tmPutU16(&f[TM_OFF_CRC], crc);
    (void)Serial_TelemetryWrite(f, SERIAL_TM_FRAME_BYTES);
    ++seq;
}

/* 每 200 ms 最多生成一帧（5 Hz）。蓝牙手控时暂停，把串口留给原来的文字命令应答。 */
static void telemetryTick(uint32_t now, uint8_t bits, uint8_t bt)
{
    static uint32_t lastAt;
    static uint8_t started;

    if (!started) {
        lastAt = now - SERIAL_TM_PERIOD_MS;
        started = 1U;
    }
    if (bt) {
        lastAt = now;
        return;
    }
    if ((uint32_t)(now - lastAt) >= SERIAL_TM_PERIOD_MS) {
        lastAt = now;
        telemetrySend(now, bits);
    }
}

static void manual(Bluetooth_Command_t cmd, uint8_t level)
{
    static const int16_t speeds[] = {220, 265, 315};
    int16_t v = speeds[level-1U], slow = (int16_t)(v * 55 / 100);
    switch (cmd) {
    case BT_CMD_FORWARD: Motor_SetSpeed(v, v); break;
    case BT_CMD_BACKWARD: Motor_SetSpeed(-v, -v); break;
    case BT_CMD_LEFT: Motor_SetSpeed(-slow, v); break;
    case BT_CMD_RIGHT: Motor_SetSpeed(v, -slow); break;
    case BT_CMD_FORWARD_LEFT: Motor_SetSpeed(slow, v); break;
    case BT_CMD_FORWARD_RIGHT: Motor_SetSpeed(v, slow); break;
    case BT_CMD_BACKWARD_LEFT: Motor_SetSpeed(-slow, -v); break;
    case BT_CMD_BACKWARD_RIGHT: Motor_SetSpeed(-v, -slow); break;
    default: Motor_Stop(); break;
    }
}

/* 运行时仅分块更新发生变化的页。传感器实时显示与闭环控制互不等待。 */
static void drawState(uint32_t now, uint8_t bt, Bluetooth_Command_t active, uint8_t pending)
{
    static char *const names[] = {"OFF", "CAL", "OK", "BUS", "NAK", "ID", "CFG", "IO"};
    TrackImuStatus imu = TrackImu_Status(now);
    const Report *r = Pilot_Report();
    const TrackParameters *v = TrackSettings_Get();
    char *status = (char *)Pilot_Action();
    uint32_t ms = r->elapsed;
    unsigned speed = r->result == IDLE ? v->cruise :
                     r->speed > 0.0f && r->result == RUN ? (unsigned)(r->speed + 0.5f) : 0U;
    OLED_ClearArea(0, 0, 128, 16);
    OLED_ClearArea(0, 40, 128, 24);
    if (bt) {
        OLED_ShowString(0, 0, "BT", OLED_8X16);
        OLED_ShowString(20, 4, direction(active), OLED_6X8);
        OLED_ShowString(0, 43, "450ms AUTO STOP", OLED_6X8);
        OLED_ShowString(0, 56, "2STOP  3LINE   4BACK", OLED_6X8);
    } else {
        OLED_ShowString(0, 0, pending ? "WAIT" : status, OLED_8X16);
        OLED_ShowString(66, 0, "MPU", OLED_6X8);
        OLED_ShowString(66, 8, imu == TRACK_IMU_READY ?
                        (TrackImu_UsesSharedBus() ? "OK H4" : "OK P4") : names[imu], OLED_6X8);
        /* 保留本次运行累计值，停车后也能核实是否直穿、是否出环。 */
        OLED_Printf(101, 0, OLED_6X8, "X%u", (unsigned)r->crosses);
        OLED_Printf(101, 8, OLED_6X8, "R%u", (unsigned)r->rings);
        OLED_Printf(0, 43, OLED_6X8, "%lu.%02lus", (unsigned long)(ms/1000U),
                    (unsigned long)((ms%1000U)/10U));
        /* 停车后原速度位置显示成功接线的次数，便于区分漏判断路和漏环。 */
        if (r->result == RUN || r->result == IDLE || pending)
            OLED_Printf(52, 43, OLED_6X8, "V%u", speed);
        else OLED_Printf(52, 43, OLED_6X8, "G%u", (unsigned)r->gaps);
        if (v->laps) OLED_Printf(90, 43, OLED_6X8, "L%u/%u",
                                 (unsigned)r->laps, (unsigned)v->laps);
        else OLED_ShowString(90, 43, "FREE", OLED_6X8);
        OLED_ShowString(0, 56, (r->result == RUN || pending) ? "2/3 STOP       4BACK" :
                        "1GO 2MPU 3BT   4BACK", OLED_6X8);
    }
    OLED_QueuePages(0, 1);
    OLED_QueuePages(5, 7);
}

void CarMenu_RunLine(void)
{
    uint32_t now, displayAt, sensorAt, brakeAt = 0, waitAt = 0, remoteAt = 0;
    uint8_t shown = 255U, bt = 0, braking = 0, pending = 0, remoteLevel = 2;
    Bluetooth_Command_t active = BT_CMD_STOP;
    const Report *r = Pilot_Report();
    LineRun_Ready();
    Serial_Select(SERIAL_CAR);
    drawBase();
    TrackImu_Init();
    displayAt = sensorAt = CarBoard_Millis() - 300U;
    for (;;) {
        uint8_t key, bits, level, changed = 0U;
        Bluetooth_Command_t cmd;
        Key_ArmStop(r->result == RUN || pending || bt);
        key = Key_GetNum();
        now = CarBoard_Millis();
        cmd = command(now, &level);
        if (key == 4) {
            LineRun_Halt(now);
            CarBoard_BeepFor(0);
            if (bt) report(BT_CMD_STOP);
            Serial_Select(SERIAL_IDLE);
            return;
        }
        if (braking && now - brakeAt >= BRAKE_MS) {
            Motor_Stop();
            braking = 0U;
        }
        if ((r->result == RUN || pending || bt) &&
            (key == 2 || key == 3 || (!bt && cmd == BT_CMD_STOP))) {
            uint8_t moving = r->result == RUN || (bt && active != BT_CMD_STOP);
            LineRun_Halt(now);
            CarBoard_BeepFor(0);
            if (moving) { Motor_ShortBrake(); brakeAt = now; braking = 1U; }
            if (bt) report(BT_CMD_STOP);
            active = BT_CMD_STOP;
            changed = 1U;
            key = pending = bt = 0U;
            cmd = BT_CMD_NONE;
        }
        if (!braking && !pending && !bt && r->result != RUN) {
            if (key == 2) { TrackImu_Init(); changed = 1U; }
            if (key == 3) {
                bt = 1U;
                Serial_Select(SERIAL_CAR);
                active = BT_CMD_STOP;
                remoteLevel = 2;
                cmd = BT_CMD_NONE;
                report(active);
                changed = 1U;
            }
            if (key == 1 && cmd != BT_CMD_STOP) { waitAt = now; pending = changed = 1U; }
        }
        TrackImu_Poll(now, !bt && r->result != RUN);
        now = CarBoard_Millis();
        bits = readLine();
        if (bt) {
            int moving = (cmd >= BT_CMD_FORWARD && cmd <= BT_CMD_RIGHT) ||
                         (cmd >= BT_CMD_FORWARD_LEFT && cmd <= BT_CMD_BACKWARD_RIGHT);
            if (moving) {
                if (level && level <= 3U) remoteLevel = level;
                remoteAt = now;
                manual(cmd, remoteLevel);
                if (active != cmd) {
                    active = cmd;
                    report(active);
                    changed = 1U;
                }
            } else if (cmd == BT_CMD_STOP || cmd == BT_CMD_MANUAL_MODE ||
                       (active != BT_CMD_STOP && now - remoteAt >= REMOTE_TIMEOUT_MS)) {
                active = BT_CMD_STOP;
                Motor_Stop();
                report(active);
                changed = 1U;
            } else if (cmd == BT_CMD_REMOTE_STATUS) report(active);
            else if (cmd == BT_CMD_REMOTE_SENSORS) sendLine(bits);
        } else if (pending && (TrackImu_Status(now) != TRACK_IMU_CALIBRATING ||
                              now - waitAt >= 1600U)) {
            LineRun_Start(now, bits);
            pending = 0;
            changed = 1U;
            if (r->result == RUN) CarBoard_BeepFor(BEEP_MS);
        } else if (r->result == RUN) {
            LineRun_Poll(now, bits);
            if (r->result != RUN) {
                Motor_ShortBrake();
                braking = changed = 1U;
                brakeAt = now;
            }
        }
        telemetryTick(now, bits, bt);
        if (now - sensorAt >= 72U) {
            sensorAt = now;
            if (shown != bits) { drawSensors(bits); shown = bits; }
        }
        if (changed || now - displayAt >= 155U) {
            drawState(now, bt, active, pending);
            displayAt = now;
        }
    }
}
