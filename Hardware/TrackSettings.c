#include "TrackSettings.h"
#include "stm32f10x_flash.h"
#include <stddef.h>
#include <string.h>

/* 单独的参数格式，旧工程的高速档不会在这个版本直接生效。 */
typedef struct {
    uint16_t generation, magic, version, size;
    TrackParameters parameters;
    uint32_t crc;
    uint16_t valid;
} ParameterRecord;

#define PARAMETER_MAGIC   0x534CU
#define PARAMETER_VERSION 1U
#define PARAMETER_VALID   0xA55AU
static const uint32_t pageAddresses[] = {0x0800F800UL, 0x0800FC00UL};
static const TrackParameters defaults = LINE_DEFAULTS;
static const TrackSettingSpec specs[TUNE_COUNT] = {
    {offsetof(TrackParameters, cruise),  160, 320, 10},
    {offsetof(TrackParameters, bend),    125, 210,  5},
    {offsetof(TrackParameters, ring),    110, 180,  5},
    {offsetof(TrackParameters, gain),     70, 130,  5},
    {offsetof(TrackParameters, damping),  60, 150,  5},
    {offsetof(TrackParameters, delay),     0,  20,  2},
    {offsetof(TrackParameters, gap),      75, 185,  5},
    {offsetof(TrackParameters, laps),      0,   2,  1}
};

static TrackParameters current;
static uint8_t loaded;

const TrackSettingSpec *TrackSettings_Spec(TrackSettingId id)
{
    return (unsigned)id < TUNE_COUNT ? &specs[id] : NULL;
}

uint16_t TrackSettings_Read(const TrackParameters *parameters, TrackSettingId id)
{
    const TrackSettingSpec *spec = TrackSettings_Spec(id);
    if (!parameters || !spec) return 0;
    return *(const uint16_t *)((const uint8_t *)parameters + spec->offset);
}

int TrackSettings_Set(TrackParameters *parameters, TrackSettingId id, uint16_t value)
{
    const TrackSettingSpec *spec = TrackSettings_Spec(id);
    if (!parameters || !spec || value < spec->minimum || value > spec->maximum ||
        (value - spec->minimum) % spec->step) return 0;
    *(uint16_t *)((uint8_t *)parameters + spec->offset) = value;
    return 1;
}

static int validParameters(const TrackParameters *parameters)
{
    unsigned i;
    if (parameters->ring > parameters->bend || parameters->bend > parameters->cruise) return 0;
    for (i = 0; i < TUNE_COUNT; ++i) {
        uint16_t value = TrackSettings_Read(parameters, (TrackSettingId)i);
        if (value < specs[i].minimum || value > specs[i].maximum ||
            (value - specs[i].minimum) % specs[i].step) return 0;
    }
    return 1;
}

static uint32_t recordCrcBytes(const volatile void *record, unsigned length)
{
    const volatile uint8_t *bytes = (const volatile uint8_t *)record;
    uint32_t crc = 0xFFFFFFFFUL;
    unsigned i, bit;
    for (i = 0; i < length; ++i) {
        crc ^= bytes[i];
        for (bit = 0; bit < 8; ++bit)
            crc = (crc >> 1) ^ ((crc & 1U) ? 0xEDB88320UL : 0U);
    }
    return ~crc;
}

static uint32_t recordCrc(const volatile void *record)
{
    return recordCrcBytes(record, offsetof(ParameterRecord, crc));
}

static int readPage(int index, TrackParameters *parameters)
{
    const volatile ParameterRecord *record =
        (const volatile ParameterRecord *)(uintptr_t)pageAddresses[index];
    if (record->valid == PARAMETER_VALID && record->magic == PARAMETER_MAGIC &&
        record->version == PARAMETER_VERSION && record->size == sizeof(TrackParameters) &&
        record->crc == recordCrc(record)) {
        *parameters = record->parameters;
        return validParameters(parameters);
    }
    return 0;
}

static int latest(void)
{
    TrackParameters parameters;
    int first = readPage(0, &parameters), second = readPage(1, &parameters);
    uint16_t difference;
    if (!first) return second ? 1 : -1;
    if (!second) return 0;
    difference = (uint16_t)(*(const volatile uint16_t *)(uintptr_t)pageAddresses[1] -
                            *(const volatile uint16_t *)(uintptr_t)pageAddresses[0]);
    return difference && difference < 0x8000U ? 1 : 0;
}

void TrackSettings_Init(void)
{
    int index = latest();
    current = defaults;
    if (index >= 0) readPage(index, &current);
    loaded = 1U;
}

const TrackParameters *TrackSettings_Get(void)
{
    if (!loaded) TrackSettings_Init();
    return &current;
}

int TrackSettings_SaveAll(const TrackParameters *parameters)
{
    ParameterRecord record;
    TrackParameters saved;
    int old, next;
    uint32_t address;
    unsigned offset;
    FLASH_Status status;
    if (!parameters || !validParameters(parameters)) return 0;
    old = latest();
    if (old >= 0 && readPage(old, &saved) && !memcmp(&saved, parameters, sizeof(saved)) &&
        ((const volatile ParameterRecord *)(uintptr_t)pageAddresses[old])->version == PARAMETER_VERSION &&
        ((const volatile ParameterRecord *)(uintptr_t)pageAddresses[old])->valid == PARAMETER_VALID) {
        current = *parameters;
        loaded = 1U;
        return 1;
    }
    next = old == 0 ? 1 : 0;
    address = pageAddresses[next];
    memset(&record, 0xFF, sizeof(record));
    record.generation = old < 0 ? 0U :
        (uint16_t)(*(const volatile uint16_t *)(uintptr_t)pageAddresses[old] + 1U);
    record.magic = PARAMETER_MAGIC;
    record.version = PARAMETER_VERSION;
    record.size = sizeof(TrackParameters);
    record.parameters = *parameters;
    record.crc = recordCrc(&record);

    /* Commit the other page last, keeping the previous record through a power loss. */
    FLASH_Unlock();
    FLASH_ClearFlag(FLASH_FLAG_EOP | FLASH_FLAG_PGERR | FLASH_FLAG_WRPRTERR);
    status = FLASH_ErasePage(address);
    for (offset = 0; status == FLASH_COMPLETE && offset < offsetof(ParameterRecord, valid); offset += 2)
        status = FLASH_ProgramHalfWord(address + offset,
                                     *(const uint16_t *)((const uint8_t *)&record + offset));
    if (status == FLASH_COMPLETE &&
        !memcmp((const void *)(uintptr_t)address, &record, offsetof(ParameterRecord, valid)))
        FLASH_ProgramHalfWord(address + offsetof(ParameterRecord, valid), PARAMETER_VALID);
    FLASH_Lock();
    if (latest() != next || !readPage(next, &saved) || memcmp(&saved, parameters, sizeof(saved))) return 0;
    current = saved;
    loaded = 1U;
    return 1;
}

