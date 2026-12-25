#include "Bluetooth.h"
#include "stm32f10x.h"
#include "CarBoard.h"
#include <string.h>

/* 接收中断只收一条最新指令，刹车优先。旧的单字母方向指令不再驱动电机。
 * 与原版兼容的 x / 0 / stop 在巡线和遥控两种模式下都可停车。 */
static char text[18];
static volatile uint8_t size, drop, wantStop, waiting;
static volatile uint32_t lastByte, received;
static volatile char pending[16];
static uint8_t compact[9];
static volatile uint8_t pos;
static volatile uint8_t packed;

static void halt(uint8_t hard)
{
    /* 1 为急停，2 为普通松手。急停覆盖同批次的所有运动请求。 */
    if (hard || !wantStop) wantStop = hard ? 1U : 2U;
    waiting = pos = drop = size = 0U;
}

void Bluetooth_Init(void)
{
    size = drop = wantStop = waiting = pos = packed = 0U;
}

uint8_t Bluetooth_StopPending(void) { return wantStop; }

uint16_t Bluetooth_Crc16(const uint8_t *p, uint16_t n)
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

static void finish(uint8_t complete)
{
    unsigned i;
    if (!drop && size) {
        if ((size == 1U && (text[0] == 'x' || text[0] == '0')) ||
            (size == 4U && memcmp(text, "stop", 4) == 0)) {
            halt(1U);
        } else if (complete && !wantStop && size == 17U && text[0] == '~') {
            packed = 0U;
            for (i = 0U; i < 16U; ++i) pending[i] = text[i+1U];
            received = lastByte;
            waiting = 1U;
        }
    }
    size = drop = 0U;
}

uint8_t Bluetooth_ParseByte(uint8_t data)
{
    uint32_t now = CarBoard_Millis();
    unsigned i;
    /* 控制帧内不含 ASCII。半帧丢失时始终可以重新同步，刹车不等余下字节。 */
    if (data == '!') { halt(0U); return 1U; }
    if (!size && !drop && (data == 'x' || data == 'X')) { halt(1U); return 1U; }
    if (data == '|') {
        size = drop = 0U;
        lastByte = now;
        pos = 1U;
        return 0U;
    }
    if (data & 0x80U) {
        if (!pos || now - lastByte > 35U) { pos = 0U; return 0U; }
        lastByte = now;
        compact[pos - 1U] = data;
        if (++pos < 10U) return 0U;
        pos = 0U;
        /* 松手之后完整到达的新按下可以保留，迟到的续控不能覆盖首帧。 */
        if (wantStop == 1U || (wantStop == 2U && !(compact[3] & 4U))) return 0U;
        if (waiting && packed && ((uint8_t)pending[3] & 4U) && !(compact[3] & 4U) &&
            now - received < 40U) return 0U;
        for (i = 0U; i < 9U; ++i) pending[i] = (char)compact[i];
        received = now;
        packed = waiting = 1U;
        return 1U;
    }
    pos = 0U;
    if ((size || drop) && now - lastByte > 35U) finish(0U);
    if (data == '\r' || data == '\n') {
        finish(1U);
        return 1U;
    }
    if (data == '~') finish(0U);
    lastByte = now;
    if (data >= 'A' && data <= 'Z') data += 'a' - 'A';
    if (size < sizeof(text)) text[size++] = (char)data;
    else drop = 1U;
    /* 旧遥控器可能不带换行。新帧始终以 ~ 开头，帧内的 0 不会触发停车。 */
    if (!drop && ((size == 1U && (data == 'x' || data == '0')) ||
                  (size == 4U && data == 'p' && memcmp(text, "stop", 4) == 0))) {
        finish(0U);
        return 1U;
    }
    return 0U;
}

static int digit(char ch)
{
    if (ch >= '0' && ch <= '9') return ch - '0';
    if (ch >= 'a' && ch <= 'f') return ch - 'a' + 10;
    return -1;
}

Bluetooth_Command Bluetooth_Read(uint32_t now, Bluetooth_Input *out)
{
    char copy[16];
    uint8_t raw[8], binary, reason;
    unsigned i;
    uint32_t saved;
    if (!wantStop && !waiting && !size && !drop) return BT_NONE;
    saved = __get_PRIMASK();
    __disable_irq();
    /* now 可能在刚收到一个字节前采集，不能把 1 ms 的时差当作长时间空闲。 */
    if ((size || drop) && (int32_t)(now - lastByte) > 35) finish(0U);
    if (wantStop) {
        reason = wantStop;
        wantStop = 0U;
        if (reason == 1U) waiting = 0U;
        __set_PRIMASK(saved);
        return reason == 1U ? BT_STOP : BT_LIFT;
    }
    if (!waiting) { __set_PRIMASK(saved); return BT_NONE; }
    binary = packed;
    for (i = 0U; i < (binary ? 9U : 16U); ++i) copy[i] = pending[i];
    out->received = received;
    waiting = 0U;
    __set_PRIMASK(saved);
    if ((int32_t)(now - out->received) > 60) return BT_NONE;
    if (binary) {
        uint8_t *p = (uint8_t *)copy;
        uint16_t crc = Bluetooth_Crc16(p, 6U);
        if (p[6] != (uint8_t)(0x80U | (crc & 127U)) ||
            p[7] != (uint8_t)(0x80U | ((crc >> 7) & 127U)) ||
            p[8] != (uint8_t)(0x80U | (crc >> 14)) ||
            (p[3] & 0x60U) || p[0] == 128U || p[4] > 228U || p[5] > 228U)
            return BT_NONE;
        out->id = p[0] & 127U;
        out->echo = (uint16_t)((p[1] & 127U) | ((p[2] & 127U) << 7) | ((p[3] & 3U) << 14));
        out->x = (int8_t)(p[4] & 127U);
        out->y = (int8_t)(p[5] & 127U);
        if (p[3] & 8U) out->x = (int8_t)-out->x;
        if (p[3] & 16U) out->y = (int8_t)-out->y;
        if (!out->x && !out->y) return BT_LIFT;
        return (p[3] & 4U) ? BT_PRESS : BT_DRAG;
    }
    for (i = 0U; i < 8U; ++i) {
        int hi = digit(copy[2U*i]), lo = digit(copy[2U*i+1U]);
        if (hi < 0 || lo < 0) return BT_NONE;
        raw[i] = (uint8_t)(hi * 16 + lo);
    }
    if (Bluetooth_Crc16(raw,6U) != (uint16_t)(raw[6] | (raw[7] << 8)) ||
        (raw[0] != 'A' && raw[0] != 'H') || raw[1] == 0U) return BT_NONE;
    out->id = raw[1];
    out->echo = (uint16_t)(raw[2] | (raw[3] << 8));
    out->x = (int8_t)raw[4];
    out->y = (int8_t)raw[5];
    if (out->x < -100 || out->x > 100 || out->y < -100 || out->y > 100) return BT_NONE;
    if (!out->x && !out->y) return BT_STOP;
    return raw[0] == 'A' ? BT_START : BT_HOLD;
}
