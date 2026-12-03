#ifndef TRACK_IMU_H
#define TRACK_IMU_H

#include <stdint.h>

typedef enum {
    TRACK_IMU_OFF,
    TRACK_IMU_CALIBRATING,
    TRACK_IMU_READY,
    TRACK_IMU_BUS,
    TRACK_IMU_NACK,
    TRACK_IMU_BAD_ID,
    TRACK_IMU_CONFIG,
    TRACK_IMU_IO
} TrackImuStatus;

typedef struct {
    uint32_t at;
    int32_t angleMilliDegrees;
    uint8_t valid, continuity;
} TrackImuSample;

void TrackImu_Init(void);
void TrackImu_Poll(uint32_t now, uint8_t allowCalibration);
TrackImuSample TrackImu_GetSample(void);
TrackImuStatus TrackImu_Status(uint32_t now);
uint8_t TrackImu_ChipId(void);
uint8_t TrackImu_UsesSharedBus(void);

#endif
