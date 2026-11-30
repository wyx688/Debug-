#include "Ultrasonic.h"
#include "Delay.h"
#include "Servo.h"

#define ULTRASONIC_TIMEOUT_US        12000U
#define ULTRASONIC_MAX_VALID_CM      200U
#define ULTRASONIC_MIN_VALID_CM      2U

static uint16_t g_Distance = 999;
static uint8_t g_Valid = 0;

static uint8_t Ultrasonic_WaitForEchoLevel(uint8_t highLevel, uint32_t timeoutUs)
{
    uint32_t startUs = Servo_GetTimeUs();

    while (((GPIO_ReadInputDataBit(ULTRASONIC_NEW_GPIO, ULTRASONIC_NEW_ECHO_PIN) == Bit_SET) ? 1U : 0U) != highLevel)
    {
        if ((uint32_t)(Servo_GetTimeUs() - startUs) >= timeoutUs)
        {
            return 0U;
        }
    }

    return 1U;
}

void Ultrasonic_Init(void)
{
    GPIO_InitTypeDef GPIO_InitStructure;

    RCC_APB2PeriphClockCmd(ULTRASONIC_NEW_GPIO_CLK, ENABLE);

    GPIO_InitStructure.GPIO_Pin = ULTRASONIC_NEW_TRIG_PIN;
    GPIO_InitStructure.GPIO_Mode = GPIO_Mode_Out_PP;
    GPIO_InitStructure.GPIO_Speed = GPIO_Speed_50MHz;
    GPIO_Init(ULTRASONIC_NEW_GPIO, &GPIO_InitStructure);
    GPIO_ResetBits(ULTRASONIC_NEW_GPIO, ULTRASONIC_NEW_TRIG_PIN);

    GPIO_InitStructure.GPIO_Pin = ULTRASONIC_NEW_ECHO_PIN;
    GPIO_InitStructure.GPIO_Mode = GPIO_Mode_IPD;
    GPIO_Init(ULTRASONIC_NEW_GPIO, &GPIO_InitStructure);

    g_Distance = 999;
    g_Valid = 0U;
}

static void Ultrasonic_Trigger(void)
{
    GPIO_ResetBits(ULTRASONIC_NEW_GPIO, ULTRASONIC_NEW_TRIG_PIN);
    Delay_us(2);
    GPIO_SetBits(ULTRASONIC_NEW_GPIO, ULTRASONIC_NEW_TRIG_PIN);
    Delay_us(10);
    GPIO_ResetBits(ULTRASONIC_NEW_GPIO, ULTRASONIC_NEW_TRIG_PIN);
}

uint16_t Ultrasonic_GetDistance(void)
{
    uint32_t echoStartUs;
    uint32_t echoTimeUs;
    uint16_t distance;

    Ultrasonic_Trigger();

    if (Ultrasonic_WaitForEchoLevel(1U, ULTRASONIC_TIMEOUT_US) == 0U)
    {
        g_Distance = 999;
        g_Valid = 0U;
        return g_Distance;
    }

    echoStartUs = Servo_GetTimeUs();
    if (Ultrasonic_WaitForEchoLevel(0U, ULTRASONIC_TIMEOUT_US) == 0U)
    {
        g_Distance = 999;
        g_Valid = 0U;
        return g_Distance;
    }

    echoTimeUs = Servo_GetTimeUs() - echoStartUs;
    if (echoTimeUs == 0U)
    {
        g_Distance = 999;
        g_Valid = 0U;
        return g_Distance;
    }

    distance = (uint16_t)((echoTimeUs + 29U) / 58U);
    if ((distance < ULTRASONIC_MIN_VALID_CM) || (distance > ULTRASONIC_MAX_VALID_CM))
    {
        g_Distance = 999;
        g_Valid = 0U;
        return g_Distance;
    }

    g_Distance = distance;
    g_Valid = 1U;
    return g_Distance;
}

uint16_t Ultrasonic_GetLastDistance(void)
{
    return g_Distance;
}

Ultrasonic_Result_t Ultrasonic_GetResult(void)
{
    Ultrasonic_Result_t result;
    result.Distance = g_Distance;
    result.Valid = g_Valid;
    return result;
}
