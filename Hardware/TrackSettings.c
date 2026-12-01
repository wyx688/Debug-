#include "TrackSettings.h"
#include "stm32f10x_flash.h"
#include <stddef.h>

/* 两页交替，先写数据，最后提交有效标志。断电时上一页仍有效。 */
typedef struct { uint16_t generation, speed, check, valid; } SpeedRecord;
#define VALID_MARK 0x7350U
static const volatile SpeedRecord *const pages[] = {
    (const volatile SpeedRecord *)0x0800F800UL,
    (const volatile SpeedRecord *)0x0800FC00UL
};

static int validSpeed(uint16_t speed)
{
    return speed >= TRACK_SPEED_MIN && speed <= TRACK_SPEED_MAX &&
           (speed-TRACK_SPEED_MIN) % TRACK_SPEED_STEP == 0;
}

static int validPage(int i)
{
    const volatile SpeedRecord *p = pages[i];
    return p->valid == VALID_MARK && validSpeed(p->speed) &&
           (uint16_t)(p->generation ^ p->speed ^ p->check) == 0xFFFFU;
}

static int latest(void)
{
    if (!validPage(0)) return validPage(1) ? 1 : -1;
    if (!validPage(1)) return 0;
    return (uint16_t)(pages[1]->generation - pages[0]->generation) < 0x8000U ? 1 : 0;
}

uint16_t TrackSettings_Speed(void)
{
    int i = latest();
    return i < 0 ? TRACK_SPEED_DEFAULT : pages[i]->speed;
}

int TrackSettings_Save(uint16_t speed)
{
    int old = latest(), next = old == 0 ? 1 : 0;
    uint32_t address = (uint32_t)(uintptr_t)pages[next];
    uint16_t generation = old < 0 ? 0U : (uint16_t)(pages[old]->generation + 1U);
    FLASH_Status rc;
    if (!validSpeed(speed)) return 0;
    if (old >= 0 && pages[old]->speed == speed) return 1;
    FLASH_Unlock();
    FLASH_ClearFlag(FLASH_FLAG_EOP | FLASH_FLAG_PGERR | FLASH_FLAG_WRPRTERR);
    rc = FLASH_ErasePage(address);
    if (rc == FLASH_COMPLETE) rc = FLASH_ProgramHalfWord(address + offsetof(SpeedRecord,generation), generation);
    if (rc == FLASH_COMPLETE) rc = FLASH_ProgramHalfWord(address + offsetof(SpeedRecord,speed), speed);
    if (rc == FLASH_COMPLETE) rc = FLASH_ProgramHalfWord(address + offsetof(SpeedRecord,check), (uint16_t)~(generation ^ speed));
    if (rc == FLASH_COMPLETE) rc = FLASH_ProgramHalfWord(address + offsetof(SpeedRecord,valid), VALID_MARK);
    FLASH_Lock();
    return rc == FLASH_COMPLETE && latest() == next && pages[next]->speed == speed;
}
