#include "PanelIO.h"
#include "stm32f10x.h"
#include "Delay.h"

#define PANEL_ADDRESS 0x20U
static uint8_t present;


/* OLED_Init 已将 PB8、PB9 配为开漏输出。写 1 释放总线，由上拉电阻拉高。 */
static void scl(int high) { GPIO_WriteBit(GPIOB, GPIO_Pin_8, high ? Bit_SET : Bit_RESET); Delay_us(5); }
static void sda(int high) { GPIO_WriteBit(GPIOB, GPIO_Pin_9, high ? Bit_SET : Bit_RESET); Delay_us(5); }
static void start(void) { sda(1); scl(1); sda(0); scl(0); }
static void stop(void)  { sda(0); scl(1); sda(1); }

static int sendByte(uint8_t value)
{
    int bit, ack;
    for (bit = 0; bit < 8; ++bit) {
        sda(value & 0x80U);
        scl(1);
        scl(0);
        value <<= 1;
    }
    sda(1);
    scl(1);
    ack = !GPIO_ReadInputDataBit(GPIOB, GPIO_Pin_9);
    scl(0);
    return ack;
}

static uint8_t readLastByte(void)
{
    int bit;
    uint8_t value = 0;
    sda(1);
    for (bit = 0; bit < 8; ++bit) {
        scl(1);
        value = (uint8_t)((value << 1) | GPIO_ReadInputDataBit(GPIOB, GPIO_Pin_9));
        scl(0);
    }
    scl(1);  /* 最后一个字节回 NACK。 */
    scl(0);
    return value;
}

static uint8_t writePort(uint8_t value)
{
    int ack;
    start();
    ack = sendByte(PANEL_ADDRESS << 1) && sendByte(value);
    stop();
    return (uint8_t)ack;
}
void Panel_Init(void) { present = writePort(0xFFU); }
uint8_t Panel_Present(void) { return present; }

void Panel_Leds(uint8_t onMask)
{
    /* P0/P1 drive active-low LEDs. P2/P3 must stay high for input mode. */
    if (present) present = writePort((uint8_t)~(onMask & 3U));
}

uint8_t Panel_Keys(void)
{
    uint8_t pins;
    if (!present) return 0;
    start();
    if (!sendByte((PANEL_ADDRESS << 1) | 1U)) {
        stop();
        present = 0;
        return 0;
    }
    pins = readLastByte();
    stop();
    if (!(pins & 8U)) return 4;
    if (!(pins & 4U)) return 3;
    return 0;
}
