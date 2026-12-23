#define WIN32_LEAN_AND_MEAN
#define NOMINMAX
#include <windows.h>
#undef ERROR
#undef near
#undef far
#include <assert.h>
#include <stdio.h>
#include <string.h>
#include "../../Hardware/TrackSettings.c"

static int hostWritesBeforeFailure = -1;
static unsigned hostErases;
static void hostFreshFlash(void)
{
    static void *memory;
    if (!memory) memory = VirtualAlloc((void *)0x08000000U, 0x10000U,
                                      MEM_RESERVE | MEM_COMMIT, PAGE_READWRITE);
    assert(memory == (void *)0x08000000U);
    memset(memory, 0xff, 0x10000U);
    hostWritesBeforeFailure = -1;
    hostErases = 0;
    loaded = 0;
}
void FLASH_Unlock(void) { }
void FLASH_Lock(void) { }
void FLASH_ClearFlag(uint32_t flags) { (void)flags; }
FLASH_Status FLASH_ErasePage(uint32_t address)
{
    assert(address == pageAddresses[0] || address == pageAddresses[1]);
    memset((void *)(uintptr_t)address, 0xff, 1024U);
    ++hostErases;
    return FLASH_COMPLETE;
}
FLASH_Status FLASH_ProgramHalfWord(uint32_t address, uint16_t value)
{
    volatile uint16_t *destination = (volatile uint16_t *)(uintptr_t)address;
    if (hostWritesBeforeFailure == 0) return FLASH_ERROR_PG;
    if (hostWritesBeforeFailure > 0) --hostWritesBeforeFailure;
    assert(address >= pageAddresses[0] && address < 0x08010000U);
    *destination &= value;
    return FLASH_COMPLETE;
}

static void hostLegacyRecord(uint16_t generation, uint16_t speed)
{
    SpeedRecord *legacy = (SpeedRecord *)(uintptr_t)pageAddresses[0];
    legacy->generation = generation;
    legacy->speed = speed;
    legacy->check = (uint16_t)~(generation ^ speed);
    legacy->valid = LEGACY_VALID_MARK;
}
