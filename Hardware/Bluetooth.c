#include "Bluetooth.h"
#include <string.h>

#define BT_QUEUE_SIZE 8U
#define BT_IDLE_TICKS 2U

/* USART3 assembles delimited frames. The main loop can finish a bare text frame after idle. */
static char frame[32];
static volatile uint8_t length, idleTicks, discard;
static volatile Bluetooth_Message_t queue[BT_QUEUE_SIZE];
static volatile uint8_t head, tail;

static const struct {
    const char *text;
    Bluetooth_Command_t command;
} commands[] = {
    {"forward", BT_CMD_FORWARD}, {"f", BT_CMD_FORWARD}, {"w", BT_CMD_FORWARD}, {"1", BT_CMD_FORWARD},
    {"back", BT_CMD_BACKWARD}, {"backward", BT_CMD_BACKWARD},
    {"b", BT_CMD_BACKWARD}, {"s", BT_CMD_BACKWARD}, {"2", BT_CMD_BACKWARD},
    {"left", BT_CMD_LEFT}, {"l", BT_CMD_LEFT}, {"a", BT_CMD_LEFT}, {"3", BT_CMD_LEFT},
    {"right", BT_CMD_RIGHT}, {"r", BT_CMD_RIGHT}, {"d", BT_CMD_RIGHT}, {"4", BT_CMD_RIGHT},
    {"stop", BT_CMD_STOP}, {"x", BT_CMD_STOP}, {"0", BT_CMD_STOP},
    {"manual", BT_CMD_MANUAL_MODE}, {"track", BT_CMD_TRACK_MODE},
    {"avoid", BT_CMD_OBSTACLE_TRACK_MODE}, {"obstacle", BT_CMD_OBSTACLE_TRACK_MODE},
    {"avoidtrack", BT_CMD_OBSTACLE_TRACK_MODE},
    {"ping", BT_CMD_PING}, {"status", BT_CMD_STATUS}, {"get a", BT_CMD_GET_A}
};

static uint8_t ParseValue(const char *p, int32_t *value)
{
    uint32_t magnitude = 0;
    uint8_t negative = (*p == '-');
    uint32_t limit = negative ? 2147483648U : 2147483647U;
    if (negative || *p == '+') p++;
    if (*p == 0) return 0;
    for (; *p; p++)
    {
        if (*p < '0' || *p > '9') return 0;
        uint32_t digit = (uint32_t)(*p - '0');
        if (magnitude > (limit - digit) / 10U) return 0;
        magnitude = magnitude * 10U + digit;
    }
    *value = (negative && magnitude == 2147483648U) ? (-2147483647 - 1) :
             (negative ? -(int32_t)magnitude : (int32_t)magnitude);
    return 1;
}

static Bluetooth_Message_t Decode(char *text)
{
    Bluetooth_Message_t message = {BT_CMD_UNKNOWN, 0};
    if (strncmp(text, "set a ", 6) == 0)
    {
        if (ParseValue(text + 6, &message.value)) message.command = BT_CMD_SET_A;
        return message;
    }
    for (unsigned i = 0; i < sizeof commands / sizeof commands[0]; i++)
        if (strcmp(text, commands[i].text) == 0)
        {
            message.command = commands[i].command;
            break;
        }
    return message;
}

static void FinishFrame(void)
{
    char *start = frame;
    while (length && (frame[length-1] == ' ' || frame[length-1] == '\t')) length--;
    frame[length] = 0;
    while (*start == ' ' || *start == '\t') start++;
    if (*start && !discard)
    {
        Bluetooth_Message_t message = Decode(start);
        uint8_t next = (head + 1U) % BT_QUEUE_SIZE;
        /* If the consumer falls behind, a release/stop still takes effect. */
        if (next == tail && message.command == BT_CMD_STOP) tail = head;
        if (next != tail)
        {
            queue[head] = message;
            head = next;
        }
    }
    length = idleTicks = discard = 0;
}

void Bluetooth_Init(void)
{
    length = idleTicks = discard = head = tail = 0;
}

void Bluetooth_ParseByte(uint8_t data)
{
    idleTicks = 0;
    if (data == '\r' || data == '\n' || data == ';') FinishFrame();
    else if (data == 0 || data > 127U || length >= sizeof(frame) - 1U) discard = 1;
    else if (!discard) frame[length++] = (data >= 'A' && data <= 'Z') ? (char)(data + 32) : (char)data;
}

void Bluetooth_Task(void)
{
    uint32_t mask = __get_PRIMASK();
    __disable_irq();
    if ((length || discard) && ++idleTicks >= BT_IDLE_TICKS) FinishFrame();
    __set_PRIMASK(mask);
}

Bluetooth_Message_t Bluetooth_Take(void)
{
    Bluetooth_Message_t message = {BT_CMD_NONE, 0};
    uint32_t mask = __get_PRIMASK();
    __disable_irq();
    if (tail != head)
    {
        message = queue[tail];
        tail = (tail + 1U) % BT_QUEUE_SIZE;
    }
    __set_PRIMASK(mask);
    return message;
}
