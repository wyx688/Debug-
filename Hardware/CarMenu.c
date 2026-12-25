#include "CarBoard.h"
#include "App_Config.h"
#include "LineRun.h"
#include "Encoder.h"
#include "Track.h"
#include "TrackImu.h"
#include "Motor.h"
#include "Key.h"
#include "menu.h"
#include "OLED.h"
#include "Serial.h"
#include "Bluetooth.h"
#include "RadioDrive.h"

#define BEEP_MS 120U
#define BRAKE_MS 100U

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

static void drawSensors(uint8_t bits)
{
    unsigned i;
    OLED_ClearArea(0, 16, 128, 16);
    for (i = 0; i < 5U; ++i)
        OLED_DrawRectangle(16 + 21*i, 19, 12, 10,
                           (bits & (16U >> i)) ? OLED_FILLED : OLED_UNFILLED);
    OLED_QueuePages(2, 3);
}

/* 车头在上。前排看元素，后排看偏差，实心格始终表示见黑。 */
static void drawBoth(uint16_t both)
{
    unsigned i;
    static const uint8_t rearX[4] = { 28, 61, 75, 108 };
    OLED_ClearArea(0, 16, 128, 16);
    OLED_ShowString(5, 16, "F", OLED_6X8);
    OLED_ShowString(5, 24, "R", OLED_6X8);
    for (i = 0; i < 5U; ++i)
        OLED_DrawRectangle(28 + 20*i, 17, 11, 6,
                           (both & (16U >> i)) ? OLED_FILLED : OLED_UNFILLED);
    for (i = 0; i < 4U; ++i)
        OLED_DrawRectangle(rearX[i], 25, 11, 6,
                           (both & (256U >> i)) ? OLED_FILLED : OLED_UNFILLED);
    OLED_QueuePages(2, 3);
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

/* 保留 v1 固定长度和低四位含义。K3 下从独立的遥控报告取值。 */
static void telemetrySend(uint32_t now, uint8_t bits, uint8_t bt)
{
    static uint8_t f[SERIAL_TM_FRAME_BYTES];
    static uint16_t seq;
    const Report *r = bt ? RadioDrive_Report() : Pilot_Report();
    uint8_t flags = bt ? RadioDrive_Flags(now) : 0U;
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
    /* 仅 K3 的 phase 高位标识摇杆协议，低 7 位回传本次按压编号。 */
    f[TM_OFF_PHASE] = bt ? RadioDrive_Tag() : (uint8_t)r->phase;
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
    crc = Bluetooth_Crc16(f, TM_OFF_CRC);
    tmPutU16(&f[TM_OFF_CRC], crc);
    if (Serial_TelemetryWrite(f, SERIAL_TM_FRAME_BYTES) && bt)
        RadioDrive_Published(seq, now, flags);
    ++seq;
}

/* 巡线每秒 5 帧，遥控每秒 8 帧。9600 8N1 下一帧约占 77 ms，收发独立。 */
static void telemetryTick(uint32_t now, uint8_t bits, uint8_t bt)
{
    static uint32_t lastAt;
    static uint8_t lastMode = 255U;
    if (bt != lastMode || now - lastAt >= (bt ? 125U : SERIAL_TM_PERIOD_MS)) {
        lastMode = bt;
        lastAt = now;
        telemetrySend(now, bits, bt);
    }
}

/* 静止时用两排方框方便压线，运行时只显示状态、圈数、用时和实测速度。 */
static void drawState(uint32_t now, uint8_t bt, uint8_t pending, uint16_t both)
{
    static char *const names[] = {"OFF", "CAL", "OK", "BUS", "NAK", "ID", "CFG", "IO"};
    const Report *r = Pilot_Report();
    const TrackParameters *v = TrackSettings_Auto();
    uint32_t ms = r->elapsed;
    OLED_Clear();
    if (bt) {
        const Report *rc = RadioDrive_Report();
        uint8_t flags = RadioDrive_Flags(now);
        char *label = (char *)Pilot_ResultName(rc->result);
        if (rc->result == RUN) {
            if (flags & RC_REVERSE) label = "BACK";
            else if (flags & RC_ASSIST) label = "ASSIST";
            else if (rc->aimW > 0.2f) label = "RIGHT";
            else if (rc->aimW < -0.2f) label = "LEFT";
            else label = "GO";
        } else if (rc->result == IDLE && !(flags & RC_READY)) label = "CAL";
        OLED_ShowString(0, 0, "蓝牙手控", OLED_8X16);
        OLED_ShowString(76, 0, label, OLED_8X16);
        drawSensors((uint8_t)(both & 31U));
        OLED_ShowString(4, 46, "2停车    4返回", OLED_8X16);
    } else if (pending || r->result == IDLE) {
        OLED_ShowString(2, 0, pending ? "等待" : Menu_ProfileName(), OLED_8X16);
        OLED_Printf(64, 0, OLED_8X16, "MPU %s", names[TrackImu_Status(now)]);
        drawBoth(both);
        if (pending) OLED_ShowString(40, 42, "2停车", OLED_8X16);
        else {
            OLED_ShowString(4, 32, "1发车    2校准", OLED_8X16);
            OLED_ShowString(4, 48, "3蓝牙    4返回", OLED_8X16);
        }
    } else {
        OLED_ShowString(4, 0, (char *)Pilot_Action(), OLED_8X16);
        if (v->laps) OLED_Printf(84, 0, OLED_8X16, "L%u/%u", (unsigned)r->laps, (unsigned)v->laps);
        else OLED_ShowString(88, 0, "FREE", OLED_8X16);
        OLED_Printf(32, 21, OLED_8X16, "%lu.%02lu s", (unsigned long)(ms / 1000U),
                    (unsigned long)((ms % 1000U) / 10U));
        if (r->result == RUN) {
            unsigned speed = r->speed > 0.0f ? (unsigned)(r->speed + 0.5f) : 0U;
            OLED_Printf(28, 44, OLED_8X16, "%3u mm/s", speed);
        } else {
            OLED_Printf(8, 43, OLED_6X8, "X%-3u   R%-3u   G%u", (unsigned)r->crosses,
                        (unsigned)r->rings, (unsigned)r->gaps);
            OLED_Printf(4, 56, OLED_6X8, "1GO MAX%4u mm/s 4<", (unsigned)(r->peakSpeed + 0.5f));
        }
    }
    OLED_QueuePages(0, 7);
}

void CarMenu_RunLine(void)
{
    uint32_t now, displayAt, sensorAt, brakeAt = 0U, waitAt = 0U;
    uint16_t shown = 0xFFFFU, both;
    uint8_t bt = 0U, braking = 0U, pending = 0U;
    const Report *r = Pilot_Report();
    uint8_t quit = 0U;
    LineRun_Ready();
    Serial_Select(SERIAL_CAR);
    TrackImu_Init();
    displayAt = sensorAt = CarBoard_Millis() - 300U;
    for (;;) {
        uint8_t key, bits, changed = 0U;
        Bluetooth_Command cmd;
        Bluetooth_Input input;
        Key_ArmStop(r->result == RUN || pending || bt);
        key = Key_GetNum();
        now = CarBoard_Millis();
        cmd = Bluetooth_Read(now, &input);
        if (key == 4U) quit = 1U;
        if (braking && now - brakeAt >= BRAKE_MS) {
            Motor_Stop();
            braking = 0U;
        }
        if ((r->result == RUN || pending || bt) &&
            (quit || key == 2U || key == 3U || (!bt && (cmd == BT_STOP || cmd == BT_LIFT)))) {
            uint8_t moving = r->result == RUN || (bt && RadioDrive_Report()->result == RUN);
            if (bt) {
                if (moving) {
                    RadioDrive_Poll(now, BT_STOP, &input);
                    telemetrySend(now, Track_ReadMask(), 1U);
                }
                RadioDrive_Exit();
                Serial_Select(SERIAL_CAR);
            }
            LineRun_Halt(now);
            if (moving) CarBoard_BeepFor(BEEP_MS);
            if (moving && (bt || !quit)) { Motor_ShortBrake(); brakeAt = now; braking = 1U; }
            changed = 1U;
            key = pending = bt = 0U;
            cmd = BT_NONE;
        }
        if (quit) {
            if (braking) continue;
            LineRun_Halt(now);
            Serial_Select(SERIAL_IDLE);
            return;
        }
        if (!braking && !pending && !bt && r->result != RUN) {
            if (key == 2U) { TrackImu_Init(); changed = 1U; }
            if (key == 3U) {
                LineRun_Ready();
                Serial_Select(SERIAL_CAR);
                RadioDrive_Enter(now);
                bt = changed = 1U;
                cmd = BT_NONE;
            }
            if (key == 1U && cmd != BT_STOP && cmd != BT_LIFT) { waitAt = now; pending = changed = 1U; }
        }
        TrackImu_Poll(now, bt ? RadioDrive_Report()->result != RUN : r->result != RUN);
        now = CarBoard_Millis();
        both = Track_ReadBoth();
        bits = (uint8_t)(both & 31U);
        if (bt) {
            Result before = RadioDrive_Report()->result;
            RadioDrive_Poll(now, cmd, &input);
            if (before != RadioDrive_Report()->result) changed = 1U;
            if ((before == RUN) != (RadioDrive_Report()->result == RUN)) CarBoard_BeepFor(BEEP_MS);
        } else if (pending && (TrackImu_Status(now) != TRACK_IMU_CALIBRATING ||
                              now - waitAt >= 1600U)) {
            LineRun_Start(now, both);
            pending = 0;
            changed = 1U;
            if (r->result == RUN) CarBoard_BeepFor(BEEP_MS);
        } else if (r->result == RUN) {
            LineRun_Poll(now);
            if (r->result != RUN) {
                Motor_ShortBrake();
                braking = changed = 1U;
                brakeAt = now;
                CarBoard_BeepFor(BEEP_MS);
            }
        }
        telemetryTick(now, bits, bt);
        if (changed || now - displayAt >= 205U) {
            drawState(now, bt, pending, both);
            displayAt = sensorAt = now;
            shown = both;
        } else if (!bt && (r->result == IDLE || pending) && now - sensorAt >= 72U) {
            sensorAt = now;
            if (shown != both) { drawBoth(both); shown = both; }
        }
    }
}
