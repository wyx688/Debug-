#include "TrackSensors.h"

int32_t TrackSensors_Rate36(int32_t step, uint32_t elapsed)
{
    int32_t rate;
    if (!elapsed || elapsed > 100U || step <= 0) return 0;
    rate = step * 36L / (int32_t)elapsed;
    return rate > 480L ? 480L : rate;
}

uint8_t TrackSensors_Hold(TrackSensorMemory *memory, uint32_t now, uint8_t bits, uint8_t allow)
{
    if (!allow || (bits & 27U)) memory->neutral = 0U;
    else if (bits == 4U) {
        memory->neutral = 1U;
        memory->lastCenterAt = now;
    } else if (memory->neutral && now - memory->lastCenterAt <= 48U) return 4U;
    return bits;
}

int TrackSensors_Position(uint8_t bits)
{
    int sum = 0, count = 0, position;
    bits &= 27U;
    for (position = -100; position <= 100; position += 50) {
        if (bits & 1U) { sum += position; ++count; }
        bits >>= 1;
    }
    return count ? sum / count : 0;
}

int TrackSensors_Stripe(uint8_t bits, int side)
{
    int i, sum = 0, count = 0;
    for (i = 0; i < 5; ++i) {
        int pos = side > 0 ? 2 - i : i - 2;
        if (bits & (1U << (pos + 2))) { sum += pos * 50; ++count; }
        else if (count) break;
    }
    return count ? sum / count : 0;
}
