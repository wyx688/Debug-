/*
 * 模块说明：Param.c
 * 主要职责：把可调参数（巡线速度、圈数）保存进 STM32 内部 Flash，掉电不丢。
 * 维护提示：参数块只有 12 字节，固定放在 64KB Flash 的最后一页（Page 63，1KB）。
 */

#include "Param.h"
#include "stm32f10x_flash.h"

/* STM32F103C8 有 64KB Flash，每页 1KB，程序用不满，最后一页专留给参数。 */
#define PARAM_FLASH_ADDR   0x0800FC00UL
#define PARAM_MAGIC        0x50415241UL   /* 'PARA' */

typedef struct
{
    uint32_t Magic;
    uint16_t Speed;
    uint8_t  Laps;
    uint8_t  Reserved;
    uint32_t Check;
} Param_Block_t;

static Param_Block_t s_Param;
static uint8_t s_Dirty;

static void Param_UseDefault(void)
{
    s_Param.Magic = PARAM_MAGIC;
    s_Param.Speed = PARAM_SPEED_DEFAULT;
    s_Param.Laps  = PARAM_LAPS_DEFAULT;
    s_Param.Reserved = 0;
}

static uint32_t Param_MakeCheck(const Param_Block_t *p)
{
    return p->Magic ^ ((uint32_t)p->Speed * 131UL) ^ ((uint32_t)p->Laps * 7UL) ^ 0x5A5A0000UL;
}

static uint8_t Param_InRange(const Param_Block_t *p)
{
    if (p->Magic != PARAM_MAGIC) return 0;
    if (p->Speed < PARAM_SPEED_MIN || p->Speed > PARAM_SPEED_MAX) return 0;
    if (p->Laps  < PARAM_LAPS_MIN  || p->Laps  > PARAM_LAPS_MAX)  return 0;
    if (p->Check != Param_MakeCheck(p)) return 0;
    return 1;
}

void Param_Load(void)
{
    const Param_Block_t *flash = (const Param_Block_t *)PARAM_FLASH_ADDR;

    s_Param = *flash;                 /* 直接按地址读，没写过的页全是 0xFF */
    if (Param_InRange(&s_Param))
    {
        s_Dirty = 0;
    }
    else
    {
        Param_UseDefault();
        s_Dirty = 1;                  /* 第一次上电先用默认值，等用户按保存 */
    }
}

void Param_Reset(void)
{
    Param_UseDefault();
    s_Dirty = 1;
}

uint8_t Param_Save(void)
{
    const uint16_t *half = (const uint16_t *)&s_Param;
    uint16_t count = (uint16_t)(sizeof(Param_Block_t) / 2U);
    uint16_t i;
    uint8_t ok = 1;

    s_Param.Magic = PARAM_MAGIC;
    s_Param.Check = Param_MakeCheck(&s_Param);

    FLASH_Unlock();
    FLASH_ClearFlag(FLASH_FLAG_EOP | FLASH_FLAG_PGERR | FLASH_FLAG_WRPRTERR);
    if (FLASH_ErasePage(PARAM_FLASH_ADDR) != FLASH_COMPLETE) ok = 0;
    for (i = 0; ok && i < count; ++i)
    {
        if (FLASH_ProgramHalfWord(PARAM_FLASH_ADDR + (uint32_t)i * 2U, half[i]) != FLASH_COMPLETE)
        {
            ok = 0;
        }
    }
    FLASH_Lock();

    if (ok)
    {
        const Param_Block_t *back = (const Param_Block_t *)PARAM_FLASH_ADDR;
        if (!Param_InRange(back) || back->Speed != s_Param.Speed || back->Laps != s_Param.Laps) ok = 0;
    }
    if (ok) s_Dirty = 0;
    return ok;
}

uint16_t Param_GetSpeed(void)
{
    return s_Param.Speed;
}

void Param_SetSpeed(uint16_t Speed)
{
    if (Speed < PARAM_SPEED_MIN) Speed = PARAM_SPEED_MIN;
    if (Speed > PARAM_SPEED_MAX) Speed = PARAM_SPEED_MAX;
    if (Speed != s_Param.Speed) { s_Param.Speed = Speed; s_Dirty = 1; }
}

uint8_t Param_GetLaps(void)
{
    return s_Param.Laps;
}

void Param_SetLaps(uint8_t Laps)
{
    if (Laps < PARAM_LAPS_MIN) Laps = PARAM_LAPS_MIN;
    if (Laps > PARAM_LAPS_MAX) Laps = PARAM_LAPS_MAX;
    if (Laps != s_Param.Laps) { s_Param.Laps = Laps; s_Dirty = 1; }
}

uint8_t Param_IsDirty(void)
{
    return s_Dirty;
}
