#include "LED.h"
#include "App_Config.h"

void LED_Set(uint8_t firstOn, uint8_t secondOn)
{
    GPIO_WriteBit(LED1_PORT, LED1_PIN, firstOn ? Bit_RESET : Bit_SET);
    GPIO_WriteBit(LED2_PORT, LED2_PIN, secondOn ? Bit_RESET : Bit_SET);
}

void LED_Init(void)
{
    GPIO_InitTypeDef gpio;
    RCC_APB2PeriphClockCmd(RCC_APB2Periph_GPIOA | RCC_APB2Periph_GPIOB, ENABLE);
    LED_Set(0, 0);
    gpio.GPIO_Mode = GPIO_Mode_Out_PP;
    gpio.GPIO_Speed = GPIO_Speed_2MHz;
    gpio.GPIO_Pin = LED1_PIN;
    GPIO_Init(LED1_PORT, &gpio);
    gpio.GPIO_Pin = LED2_PIN;
    GPIO_Init(LED2_PORT, &gpio);
}
