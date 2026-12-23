#ifndef TRACK_SENSORS_H
#define TRACK_SENSORS_H
#include <stdint.h>
typedef struct {
    uint32_t lastCenterAt;
    uint8_t neutral;
} TrackSensorMemory;
/* The center bit remains raw for forks/gaps. Only a short, recent neutral
   dropout may be held as center, and never in a mapped feature. */
uint8_t TrackSensors_Hold(TrackSensorMemory *memory, uint32_t now, uint8_t bits, uint8_t allow);
int TrackSensors_Position(uint8_t bits);
/* Select the leftmost/rightmost contiguous cluster at a fork. */
int TrackSensors_Stripe(uint8_t bits, int side);
/* Convert a measured wheel-count sum to the route detector's 36 ms unit. */
int32_t TrackSensors_Rate36(int32_t step, uint32_t elapsed);

#endif
