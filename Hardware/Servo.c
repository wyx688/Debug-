#include "Servo.h"
#include "App_Config.h"

#define SERVO_TIMEBASE_PERIOD_TICKS (SERVO_TIMER_PERIOD_US - 1U)

static volatile uint32_t g_ServoTimeBaseUs = 0U;

void Servo_Init(void)
{
    RCC_ClocksTypeDef clocks;
    GPIO_InitTypeDef gpio;
    TIM_TimeBaseInitTypeDef timebase;
    TIM_OCInitTypeDef output;
    NVIC_InitTypeDef nvic;
    uint32_t timerClock;
    uint32_t prescaler;

    RCC_APB2PeriphClockCmd(SERVO_GPIO_CLK, ENABLE);
    RCC_APB1PeriphClockCmd(SERVO_TIM_CLK, ENABLE);
    RCC_GetClocksFreq(&clocks);
    timerClock = clocks.PCLK1_Frequency;
    if ((RCC->CFGR & RCC_CFGR_PPRE1) != RCC_CFGR_PPRE1_DIV1)
    {
        timerClock *= 2U;
    }
    if (timerClock < SERVO_TIMER_HZ)
    {
        timerClock = SERVO_TIMER_HZ;
    }
    prescaler = (timerClock / SERVO_TIMER_HZ) - 1U;
    if (prescaler > 0xFFFFU)
    {
        prescaler = 0xFFFFU;
    }

    gpio.GPIO_Pin = SERVO_GPIO_PIN;
    gpio.GPIO_Mode = GPIO_Mode_AF_PP;
    gpio.GPIO_Speed = GPIO_Speed_50MHz;
    GPIO_Init(SERVO_GPIO_PORT, &gpio);

    TIM_TimeBaseStructInit(&timebase);
    timebase.TIM_Prescaler = (uint16_t)prescaler;
    timebase.TIM_Period = (uint16_t)SERVO_TIMEBASE_PERIOD_TICKS;
    timebase.TIM_ClockDivision = TIM_CKD_DIV1;
    timebase.TIM_CounterMode = TIM_CounterMode_Up;
    timebase.TIM_RepetitionCounter = 0U;
    TIM_TimeBaseInit(SERVO_TIM, &timebase);

    TIM_OCStructInit(&output);
    output.TIM_OCMode = TIM_OCMode_PWM1;
    output.TIM_OutputState = TIM_OutputState_Enable;
    output.TIM_OCPolarity = TIM_OCPolarity_High;
    output.TIM_Pulse = (uint16_t)((SERVO_MIN_PULSE_US + SERVO_MAX_PULSE_US) / 2U);
    TIM_OC3Init(SERVO_TIM, &output);
    TIM_OC3PreloadConfig(SERVO_TIM, TIM_OCPreload_Enable);
    TIM_ARRPreloadConfig(SERVO_TIM, ENABLE);

    g_ServoTimeBaseUs = 0U;
    TIM_SetCounter(SERVO_TIM, 0U);
    TIM_ClearITPendingBit(SERVO_TIM, TIM_IT_Update);
    TIM_ITConfig(SERVO_TIM, TIM_IT_Update, ENABLE);

    nvic.NVIC_IRQChannel = TIM2_IRQn;
    nvic.NVIC_IRQChannelPreemptionPriority = 3U;
    nvic.NVIC_IRQChannelSubPriority = 0U;
    nvic.NVIC_IRQChannelCmd = ENABLE;
    NVIC_Init(&nvic);

    TIM_Cmd(SERVO_TIM, ENABLE);
    Servo_SetAngle(180);
}

void Servo_SetAngle(int16_t angleDeg)
{
    uint32_t pulse;

    if (angleDeg < 0)
    {
        angleDeg = 0;
    }
    else if (angleDeg > 360)
    {
        angleDeg = 360;
    }

    pulse = SERVO_MIN_PULSE_US +
            (((uint32_t)angleDeg * (SERVO_MAX_PULSE_US - SERVO_MIN_PULSE_US)) / 360U);
    TIM_SetCompare3(SERVO_TIM, (uint16_t)pulse);
}

uint32_t Servo_GetTimeUs(void)
{
    uint32_t primask;
    uint32_t baseUs;
    uint16_t counter;

    primask = __get_PRIMASK();
    __disable_irq();
    baseUs = g_ServoTimeBaseUs;
    counter = (uint16_t)TIM_GetCounter(SERVO_TIM);
    if ((SERVO_TIM->SR & TIM_SR_UIF) != 0U)
    {
        /* A wrap between the first counter read and the flag read belongs to the new period. */
        counter = (uint16_t)TIM_GetCounter(SERVO_TIM);
        baseUs += SERVO_TIMER_PERIOD_US;
    }
    __set_PRIMASK(primask);
    return baseUs + counter;
}

void TIM2_IRQHandler(void)
{
    if (TIM_GetITStatus(SERVO_TIM, TIM_IT_Update) != RESET)
    {
        TIM_ClearITPendingBit(SERVO_TIM, TIM_IT_Update);
        g_ServoTimeBaseUs += SERVO_TIMER_PERIOD_US;
    }
}
