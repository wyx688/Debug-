#ifndef LAP_TRACK_H
#define LAP_TRACK_H
#include <stdint.h>
#include "Track.h"
#include "Encoder.h"

typedef enum { LAP_READY, LAP_RUNNING, LAP_DONE, LAP_STOP, LAP_LOST, LAP_ENCODER, LAP_BLACK, LAP_SPIN } LapStatus;
typedef enum { FOLLOW, GAP, CORNER, FORK } TrackMotion;
TrackMotion Track_Motion(void);
/* Expected branch on the dimensioned LINE course, +1 left, -1 right, 0 unknown. */
int Track_MapIslandSide(void);
/* +1 from the semicircle, -1 from the islands, 0 outside the gap approach. */
int Track_AtMappedGap(void);
int Track_OnAngularSection(void);
int Track_FixedCourseStraight(void);
int Track_SpeedTestLongStraight(void);
void Track_MappedGapPassed(int direction);
int Track_RectangleTurn(void);
int Track_RectangleExitApproach(void);
int Track_AtLaunchElbow(void);
int Track_SkipIslandEntry(void);
void Track_Ready(void);
void Track_Start(uint32_t now, uint8_t initialBlack, uint8_t targetLaps, uint16_t speed);
void Track_BeginRun(uint32_t now, uint8_t bits, uint8_t targetLaps);
void Track_LineMark(uint32_t now, uint8_t bits);
void Track_ObserveLine(uint32_t now, Track_State_t state, const Encoder_Sample_t *enc);
void Track_Halt(uint32_t now);
/* Bits 4..0: far left through far right. */
void Track_Step(uint32_t now, uint8_t black, int16_t left, int16_t right);
LapStatus Track_Status(void);
uint8_t Track_Laps(void);
uint32_t Track_Time(uint32_t now);
#endif
