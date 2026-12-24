#include "TrackSettings.h"
#include "stm32f10x_flash.h"
#include <stddef.h>
#include <string.h>

/* 升级后忽略之前的速度、断线距离和手动停车设置，默认提速一圈。 */
typedef struct {
    uint16_t generation, magic, version, size;
    TrackParameters parameters;
    uint32_t crc;
    uint16_t valid;
} ParameterRecord;

#define PARAMETER_MAGIC   0x534CU
#define PARAMETER_VERSION 8U
#define PARAMETER_VALID   0xA55AU
static const uint32_t pageAddresses[] = {0x0800F800UL, 0x0800FC00UL};
static const TrackParameters profiles[SPEED_COUNT] = {
    {STEADY_CRUISE_MM_S, STEADY_BEND_MM_S, STEADY_RING_MM_S, 100, 120, 4, STRAIGHT_GAP_MM, 1},
    LINE_DEFAULTS,
    /* 65 mm 轮快速档：只再提高直道目标，过弯、环岛与控制参数沿用均衡档。 */
    {600, 225, 165, 100, 120, 4, STRAIGHT_GAP_MM, 1}
};

static TrackParameters current;
static uint8_t loaded;

unsigned TrackSettings_Profile(const TrackParameters *parameters)
{
    unsigned level;
    for (level = 0; level < SPEED_COUNT; ++level)
        if (parameters->cruise == profiles[level].cruise) return level;
    return SPEED_COUNT;
}

int TrackSettings_Apply(TrackParameters *parameters, unsigned level)
{
    uint16_t laps;
    if (!parameters || level >= SPEED_COUNT) return 0;
    laps = parameters->laps;
    *parameters = profiles[level];
    parameters->laps = laps;
    return 1;
}

static int validParameters(const TrackParameters *parameters)
{
    TrackParameters expected = *parameters;
    if (parameters->laps > 2U ||
        !TrackSettings_Apply(&expected, TrackSettings_Profile(parameters))) return 0;
    return memcmp(&expected, parameters, sizeof(expected)) == 0;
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
    current = profiles[SPEED_BOOST];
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
