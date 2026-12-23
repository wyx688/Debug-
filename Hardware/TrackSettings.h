#ifndef TRACK_SETTINGS_H
#define TRACK_SETTINGS_H
#include <stdint.h>

#define TRACK_SPEED_MIN          180U
#define TRACK_SPEED_MAX         1000U
#define TRACK_RANDOM_SPEED_MAX   500U
#define TRACK_SPEED_STEP          20U
#define TRACK_SPEED_DEFAULT      260U
#define TRACK_SPEED_TEST_MAX    1000U

typedef struct {
    uint16_t baseSpeed;
    uint16_t targetLaps;
    uint16_t cornerSpeed;
    uint16_t steerLimit;
    uint16_t kp100;
    uint16_t ki100;
    uint16_t kd100;
    uint16_t speedTest;
    uint16_t lostLineMs;
    uint16_t boostConfirmMs;
    uint16_t turnStrength;
} TrackParameters;

typedef enum {
    TRACK_PARAM_BASE_SPEED,
    TRACK_PARAM_TARGET_LAPS,
    TRACK_PARAM_CORNER_SPEED,
    TRACK_PARAM_STEER_LIMIT,
    TRACK_PARAM_KP,
    TRACK_PARAM_KI,
    TRACK_PARAM_KD,
    TRACK_PARAM_SPEED_TEST,
    TRACK_PARAM_LOST_LINE_MS,
    TRACK_PARAM_BOOST_CONFIRM_MS,
    TRACK_PARAM_TURN_STRENGTH,
    TRACK_PARAM_COUNT
} TrackSettingId;

typedef struct {
    uint16_t offset, minimum, maximum, step;
} TrackSettingSpec;

void TrackSettings_Init(void);
const TrackParameters *TrackSettings_Get(void);
const TrackSettingSpec *TrackSettings_Spec(TrackSettingId id);
uint16_t TrackSettings_Read(const TrackParameters *parameters, TrackSettingId id);
int TrackSettings_Set(TrackParameters *parameters, TrackSettingId id, uint16_t value);
int TrackSettings_SaveAll(const TrackParameters *parameters);

/* Keep the original speed API for existing speed-test callers. */
uint16_t TrackSettings_Speed(void);
int TrackSettings_Save(uint16_t speed);
#endif
