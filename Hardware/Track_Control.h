#ifndef TRACK_CONTROL_H
#define TRACK_CONTROL_H
#include <stdint.h>

typedef enum { LAP_READY, LAP_RUNNING, LAP_DONE, LAP_STOP, LAP_LOST, LAP_ENCODER } LapStatus;
typedef enum { FOLLOW, GAP, CORNER, FORK, ARC } TrackMotion;
TrackMotion Track_Motion(void);
void Track_Ready(void);
void Track_Start(uint32_t now, uint8_t initialBlack, uint8_t targetLaps, uint16_t speed);
int Track_StartMap(uint32_t now, uint8_t bits, uint16_t speed, int arcTest);
void Track_Halt(uint32_t now);
/* Bits 4..0: far left through far right. */
void Track_Step(uint32_t now, uint8_t black, int16_t left, int16_t right);
LapStatus Track_Status(void);
uint8_t Track_Laps(void);
uint32_t Track_Time(uint32_t now);
#endif
