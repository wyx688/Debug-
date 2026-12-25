#include "stm32f10x.h"                  // Device header
#include "Serial.h"
#include "Bluetooth.h"
#include "App_Config.h"
#include "Uart_Drv.h"

/* USART3 只负责蓝牙。离开巡线界面后仍读取数据寄存器以清除 RXNE。 */
static volatile Serial_Use_t serialUse;

/*
 * 遥测发送队列：主循环写 head，USART3 TXE 中断读 tail。
 * 缓冲区留一个空位区分满/空，最多容纳 255 字节（三帧 74 字节）。
 * 中断只做“取一个字节写入 DR”，不做浮点、CRC 或格式化，也不等待。
 */
#define SERIAL_TX_CAPACITY 256U
static volatile uint16_t txHead;
static volatile uint16_t txTail;
static volatile uint8_t txBytes[SERIAL_TX_CAPACITY];

void Serial_Init(void)
{
    NVIC_PriorityGroupConfig(NVIC_PriorityGroup_2);
    UART2_Bluetooth_Init(BLUETOOTH_BAUDRATE);
}

void Serial_Select(Serial_Use_t use)
{
    uint32_t mask = __get_PRIMASK();
    __disable_irq();
    serialUse = use;
    Bluetooth_Init();
    if (USART_GetFlagStatus(BLUETOOTH_USART, USART_FLAG_RXNE) != RESET)
        (void)USART_ReceiveData(BLUETOOTH_USART);
    __set_PRIMASK(mask);
}

static uint8_t queueWrite(const uint8_t *data, uint16_t length)
{
    uint16_t head = txHead;
    uint16_t tail = txTail;
    uint16_t freeBytes, i;

    if (data == 0 || length == 0U || length > SERIAL_TX_CAPACITY - 1U)
        return 0U;
    /* tail 只会被中断向 head 推进；这里读到的 freeBytes 是保守值。 */
    freeBytes = (tail > head) ? (uint16_t)(tail - head - 1U) :
                               (uint16_t)(SERIAL_TX_CAPACITY - 1U - (head - tail));
    if (length > freeBytes)
        return 0U;
    for (i = 0U; i < length; ++i) {
        txBytes[head] = data[i];
        ++head;
        if (head == SERIAL_TX_CAPACITY) head = 0U;
    }
    /* 先写好整帧并一次发布 head，再开 TXE；ISR 不会看到半帧。 */
    txHead = head;
    USART_ITConfig(BLUETOOTH_USART, USART_IT_TXE, ENABLE);
    return 1U;
}

/* 遥测和文字应答只有一个发送者。中断发送期间主循环不会忙等，
   满队列时舍弃本条消息，遥测帧内不会插入文字。 */
uint8_t Serial_TelemetryWrite(const uint8_t *data, uint16_t length)
{
    if (serialUse != SERIAL_CAR || length != SERIAL_TM_FRAME_BYTES) return 0U;
    return queueWrite(data, length);
}

void Serial_SendByte(uint8_t byte)
{
    (void)queueWrite(&byte, 1U);
}

void Serial_SendString(const char *text)
{
    uint16_t count = 0U;
    if (!text) return;
    while (text[count]) {
        ++count;
        if (count == SERIAL_TX_CAPACITY) return;
    }
    (void)queueWrite((const uint8_t *)text, count);
}

void USART3_IRQHandler(void)
{
    uint8_t data;
    uint16_t tail;

    if (USART_GetITStatus(BLUETOOTH_USART, USART_IT_RXNE) != RESET) {
        data = (uint8_t)USART_ReceiveData(BLUETOOTH_USART);
        if (serialUse == SERIAL_CAR) Bluetooth_ParseByte(data);
    }
    if (USART_GetITStatus(BLUETOOTH_USART, USART_IT_TXE) != RESET) {
        tail = txTail;
        if (tail != txHead) {
            USART_SendData(BLUETOOTH_USART, txBytes[tail]);
            ++tail;
            if (tail == SERIAL_TX_CAPACITY) tail = 0U;
            txTail = tail;
        } else {
            USART_ITConfig(BLUETOOTH_USART, USART_IT_TXE, DISABLE);
        }
    }
}
