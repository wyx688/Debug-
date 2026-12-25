#include "CarBoard.h"
#include "App_Config.h"
#include "Encoder.h"
#include "Motor.h"
#include "Track.h"
#include "LineRun.h"
#include "RadioDrive.h"

static volatile uint32_t millis;
static volatile uint16_t beepRemainingMs;

void TIM2_IRQHandler(void)
{
    uint16_t pending = (uint16_t)(TIM2->SR & TIM2->DIER & (TIM_IT_Update | TIM_IT_CC1));
    if (!pending) return;
    TIM2->SR = (uint16_t)~pending;
    /* 两个标志同时置位说明中断被推迟。只取一次真值，不复制历史样本。 */
    LineRun_Capture(Track_ReadMask());
    if (pending & TIM_IT_Update) {
        ++millis;
        RadioDrive_Tick1ms();
        if (beepRemainingMs && --beepRemainingMs == 0)
            GPIO_SetBits(BUZZER_GPIO_PORT, BUZZER_GPIO_PIN);
    }
}

uint32_t CarBoard_Millis(void)
{
    return millis;
}

void CarBoard_BeepFor(uint16_t durationMs)
{
    uint32_t mask = __get_PRIMASK();
    __disable_irq();
    beepRemainingMs = durationMs;
    GPIO_WriteBit(BUZZER_GPIO_PORT, BUZZER_GPIO_PIN, durationMs ? Bit_RESET : Bit_SET);
    __set_PRIMASK(mask);
}

void CarBoard_Init(void)
{
    GPIO_InitTypeDef gpio;
    TIM_TimeBaseInitTypeDef timer;
    NVIC_InitTypeDef irq;
    RCC_APB2PeriphClockCmd(RCC_APB2Periph_AFIO | BUZZER_GPIO_CLK, ENABLE);
    Motor_Init();
    CarBoard_BeepFor(0);
    gpio.GPIO_Pin = BUZZER_GPIO_PIN;
    gpio.GPIO_Speed = GPIO_Speed_2MHz;
    gpio.GPIO_Mode = GPIO_Mode_Out_PP;
    GPIO_Init(BUZZER_GPIO_PORT, &gpio);
    Track_Init();
    Encoder_Init();

    /* APB1=36 MHz with prescaler 2, so the timer receives 72 MHz. */
    RCC_APB1PeriphClockCmd(RCC_APB1Periph_TIM2, ENABLE);
    TIM_TimeBaseStructInit(&timer);
    timer.TIM_Prescaler = SystemCoreClock / 1000000U - 1U;
    timer.TIM_Period = 999;
    TIM_TimeBaseInit(TIM2, &timer);
    /* 0..999 每 1 ms 溢出一次，半周期用内部比较，不启用 PA0 输出。 */
    TIM2->CCR1 = 500U;
    TIM_ClearITPendingBit(TIM2, TIM_IT_Update | TIM_IT_CC1);
    irq.NVIC_IRQChannel = TIM2_IRQn;
    irq.NVIC_IRQChannelPreemptionPriority = 1;
    irq.NVIC_IRQChannelSubPriority = 0;
    irq.NVIC_IRQChannelCmd = ENABLE;
    NVIC_Init(&irq);
    TIM_ITConfig(TIM2, TIM_IT_Update | TIM_IT_CC1, ENABLE);
    TIM_Cmd(TIM2, ENABLE);
}
