#ifndef LAP_TRACK_H
#define LAP_TRACK_H
#include <stdint.h>
#include "Track.h"
#include "Encoder.h"

typedef enum { LAP_READY, LAP_RUNNING, LAP_DONE, LAP_STOP, LAP_LOST, LAP_ENCODER, LAP_BLACK } LapStatus;
typedef enum { FOLLOW, GAP, CORNER, FORK } TrackMotion;
TrackMotion Track_Motion(void);
void Track_Ready(void);
void Track_BeginRun(uint32_t now, uint8_t bits, uint8_t targetLaps, uint8_t mainCourse);
void Track_LineMark(uint32_t now, uint8_t bits);
void Track_ObserveLine(uint32_t now, Track_State_t state, const Encoder_Sample_t *enc);
void Track_Halt(uint32_t now);
LapStatus Track_Status(void);
uint8_t Track_Laps(void);
uint32_t Track_Time(uint32_t now);
#endif
