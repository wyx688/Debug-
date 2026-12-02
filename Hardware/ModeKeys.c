/*
 * 模块说明：ModeKeys.c
 * 主要职责：该文件实现本模块的核心逻辑与对外函数。
 * 维护提示：修改行为逻辑时优先在该实现文件内保持接口语义一致。
 */

#include "ModeKeys.h"
#include "stm32f10x.h"
#include "App_Config.h"

#define MODE_KEY_PREV_MASK           0x04U
#define MODE_KEY_BACK_MASK           0x08U
#define MODE_KEY_NEXT_MASK           0x01U
#define MODE_KEY_CONFIRM_MASK        0x02U

static uint8_t ModeKeys_LastRawState = 0U;
static uint8_t ModeKeys_StableState = 0U;
static uint8_t ModeKeys_StableCount = 0U;

/* 函数说明：执行 ModeKeys_ReadRawState 读操作并返回采样或寄存器数据。 */
static uint8_t ModeKeys_ReadRawState(void)
{
    uint8_t state = 0U;

    if (GPIO_ReadInputDataBit(MODE_KEY_NEXT_PORT, MODE_KEY_NEXT_PIN) == Bit_RESET)
        state |= MODE_KEY_NEXT_MASK;

    if (GPIO_ReadInputDataBit(MODE_KEY_CONFIRM_PORT, MODE_KEY_CONFIRM_PIN) == Bit_RESET)
        state |= MODE_KEY_CONFIRM_MASK;

    if (GPIO_ReadInputDataBit(MODE_KEY_PREV_PORT, MODE_KEY_PREV_PIN) == Bit_RESET)
        state |= MODE_KEY_PREV_MASK;
    if (GPIO_ReadInputDataBit(MODE_KEY_BACK_PORT, MODE_KEY_BACK_PIN) == Bit_RESET)
        state |= MODE_KEY_BACK_MASK;
    return state;
}

/* 函数说明：完成 ModeKeys_Init 相关模块的初始化配置。 */
void ModeKeys_Init(void)
{
    GPIO_InitTypeDef gpio_init_structure;

    RCC_APB2PeriphClockCmd(RCC_APB2Periph_GPIOA | RCC_APB2Periph_GPIOB | RCC_APB2Periph_GPIOC, ENABLE);

    gpio_init_structure.GPIO_Pin = MODE_KEY_NEXT_PIN | MODE_KEY_CONFIRM_PIN;
    gpio_init_structure.GPIO_Mode = GPIO_Mode_IPU;
    gpio_init_structure.GPIO_Speed = GPIO_Speed_50MHz;
    GPIO_Init(GPIOA, &gpio_init_structure);

    gpio_init_structure.GPIO_Pin = MODE_KEY_PREV_PIN;
    GPIO_Init(MODE_KEY_PREV_PORT, &gpio_init_structure);
    gpio_init_structure.GPIO_Pin = MODE_KEY_BACK_PIN;
    GPIO_Init(MODE_KEY_BACK_PORT, &gpio_init_structure);

    ModeKeys_LastRawState = ModeKeys_ReadRawState();
    ModeKeys_StableState = ModeKeys_LastRawState;
    ModeKeys_StableCount = 0U;
}

/* 函数说明：实现 ModeKeys_Scan 的核心业务处理流程。 */
ModeKeyEvent_t ModeKeys_Scan(void)
{
    uint8_t raw_state;
    uint8_t new_press;

    raw_state = ModeKeys_ReadRawState();
    if (raw_state == ModeKeys_LastRawState)
    {
        if (ModeKeys_StableCount < 2U)
            ModeKeys_StableCount++;
    }
    else
    {
        ModeKeys_StableCount = 0U;
        ModeKeys_LastRawState = raw_state;
    }

    if ((ModeKeys_StableCount >= 1U) && (raw_state != ModeKeys_StableState))
    {
        new_press = (uint8_t)(raw_state & (uint8_t)(~ModeKeys_StableState));
        ModeKeys_StableState = raw_state;

        if ((new_press & MODE_KEY_BACK_MASK) != 0U) return MODE_KEY_EVENT_BACK;
        if ((new_press & MODE_KEY_PREV_MASK) != 0U) return MODE_KEY_EVENT_PREV;
        if ((new_press & MODE_KEY_NEXT_MASK) != 0U) return MODE_KEY_EVENT_NEXT;
        if ((new_press & MODE_KEY_CONFIRM_MASK) != 0U) return MODE_KEY_EVENT_CONFIRM;
    }

    return MODE_KEY_EVENT_NONE;
}
