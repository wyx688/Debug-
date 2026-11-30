#include "Serial.h"
#include "App_Config.h"
#include "CarBoard.h"
#include <string.h>

/* 中断只收字节。主循环按 CR/LF 分行，也接受一次发送后空闲 50 ms 的整条指令。 */
#define RX_CAPACITY 128U
static volatile uint8_t buffer[RX_CAPACITY], head, tail, overflow;
static char pending[SERIAL_LINE_SIZE];
static uint8_t length, discard;
static uint32_t lastRead;

void Serial_Init(void)
{
    GPIO_InitTypeDef gpio;
    USART_InitTypeDef uart;
    NVIC_InitTypeDef irq;
    RCC_APB2PeriphClockCmd(BLUETOOTH_GPIO_CLK, ENABLE);
    RCC_APB1PeriphClockCmd(BLUETOOTH_USART_CLK, ENABLE);
    gpio.GPIO_Speed = GPIO_Speed_50MHz;
    gpio.GPIO_Pin = BLUETOOTH_TX_PIN;
    gpio.GPIO_Mode = GPIO_Mode_AF_PP;
    GPIO_Init(BLUETOOTH_TX_PORT, &gpio);
    gpio.GPIO_Pin = BLUETOOTH_RX_PIN;
    gpio.GPIO_Mode = GPIO_Mode_IPU;
    GPIO_Init(BLUETOOTH_RX_PORT, &gpio);

    USART_StructInit(&uart);
    uart.USART_BaudRate = BLUETOOTH_BAUDRATE;
    USART_Init(BLUETOOTH_USART, &uart);
    NVIC_PriorityGroupConfig(NVIC_PriorityGroup_2);
    irq.NVIC_IRQChannel = USART3_IRQn;
    irq.NVIC_IRQChannelPreemptionPriority = 1;
    irq.NVIC_IRQChannelSubPriority = 1;
    irq.NVIC_IRQChannelCmd = ENABLE;
    NVIC_Init(&irq);
    USART_ITConfig(BLUETOOTH_USART, USART_IT_RXNE, ENABLE);
    USART_Cmd(BLUETOOTH_USART, ENABLE);
}

void USART3_IRQHandler(void)
{
    uint32_t status = BLUETOOTH_USART->SR;
    if (status & (USART_SR_RXNE | USART_SR_ORE)) {
        uint8_t next = (head + 1U) % RX_CAPACITY;
        uint8_t byte = (uint8_t)BLUETOOTH_USART->DR;
        if ((status & (USART_SR_ORE | USART_SR_FE | USART_SR_NE)) || next == tail) {
            overflow = 1;
        } else {
            buffer[head] = byte;
            head = next;
        }
    }
}

void Serial_Reset(void)
{
    uint32_t mask = __get_PRIMASK();
    __disable_irq();
    tail = head;
    overflow = length = discard = 0;
    __set_PRIMASK(mask);
}

static int finishLine(char *line)
{
    int ready = length && !discard;
    pending[length] = '\0';
    if (ready) strcpy(line, pending);
    length = discard = 0;
    return ready;
}

int Serial_ReadLine(char line[SERIAL_LINE_SIZE])
{
    if (overflow) {
        Serial_Reset();
        discard = 1;
        lastRead = CarBoard_Millis();
    }
    while (tail != head) {
        char ch = (char)buffer[tail];
        tail = (tail + 1U) % RX_CAPACITY;
        lastRead = CarBoard_Millis();
        if (ch == '\r' || ch == '\n') {
            if (finishLine(line)) return 1;
        } else if (length < sizeof pending - 1 && ch >= ' ' && ch <= '~') {
            pending[length++] = ch;
        } else {
            discard = 1;
        }
    }
    if ((length || discard) && CarBoard_Millis() - lastRead >= 50U)
        return finishLine(line);
    return 0;
}

void Serial_Write(const char *text)
{
    while (*text) {
        while (USART_GetFlagStatus(BLUETOOTH_USART, USART_FLAG_TXE) == RESET) {}
        USART_SendData(BLUETOOTH_USART, (uint8_t)*text++);
    }
}
