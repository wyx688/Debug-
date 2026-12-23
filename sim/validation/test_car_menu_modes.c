#define TURN_ROUTE_LIBRARY
#define Track_ReadSensors Sim_ZeroSensors
#include "turn_test_new_routes.c"
#undef Track_ReadSensors
#include <stdarg.h>
#include "../../Hardware/Bluetooth.h"
#include "../../Hardware/Serial.h"
#include "../../Hardware/OLED.h"
Track_SensorFrame_t Track_ReadSensors(void);

/* Only the CMSIS critical-section primitives are replaced for the Windows host. */
#define __get_PRIMASK() 0U
#define __disable_irq() ((void)0)
#define __set_PRIMASK(value) ((void)(value))
#include "../../Hardware/CarMenu.c"

static TrackRunProfile expectedProfile;
static unsigned keysRead, brakes;
static uint8_t calibrated;
static char pageTitle[16];

Track_SensorFrame_t Track_ReadSensors(void)
{
    Track_SensorFrame_t f;
    uint8_t bits=TRACK_ACTIVE_LEVEL==Bit_SET ? 4U : 27U;
    f.Left=(bits>>4)&1U;f.MidLeft=(bits>>3)&1U;f.Center=(bits>>2)&1U;
    f.MidRight=(bits>>1)&1U;f.Right=bits&1U;
    return f;
}

uint8_t Key_GetNum(void)
{
    physics_step(0.006);g_millis+=6;
    angle+=(wheel_r-wheel_l)*57.2957795/145.0*0.006;
    hostSample.at=g_millis;hostSample.valid=calibrated;hostSample.continuity=1;
    hostSample.angleMilliDegrees=(int32_t)(angle*1000);
    hostSample.yawMilliDegreesPerSec=(int32_t)((wheel_r-wheel_l)*57295.7795/145.0);
    assert(TrackProfile_Current()==expectedProfile);
    ++keysRead;
    if(keysRead==1) return 2; /* Calibrate using the real menu branch. */
    if(keysRead==2) return 1; /* Start using the real menu branch. */
    if(keysRead==60) {
        assert(Track_Status()==LAP_RUNNING && run.target==9);
        assert(cmd_l>0 && cmd_r>0);
        if(expectedProfile==TRACK_PROFILE_STABLE) {
            assert(run.parameters.baseSpeed==280 && run.parameters.kp100==230);
            assert(!motion.active && cmd_l<250 && cmd_r<250);
        } else if(expectedProfile==TRACK_PROFILE_SPEED_TEST) {
            assert(run.parameters.baseSpeed==500 && run.parameters.kp100==600);
            assert(motion.active && motion.turnStrength==2.5f);
        } else {
            assert(run.parameters.baseSpeed==280 && run.parameters.kp100==230);
            assert(motion.active && motion.turnStrength==1.0f && run.speed==280);
        }
        return 3; /* Emergency stop; then leave the page. */
    }
    if(keysRead==61) {
        assert(Track_Status()==LAP_STOP && cmd_l==0 && cmd_r==0);
        return 4;
    }
    assert(keysRead<61);
    return 0;
}

void TrackImu_Init(void) { calibrated=1; }
void TrackImu_Poll(uint32_t now,uint8_t allow) { (void)now;(void)allow; }
TrackImuStatus TrackImu_Status(uint32_t now) { (void)now;return calibrated?TRACK_IMU_READY:TRACK_IMU_OFF; }
uint8_t TrackImu_ChipId(void) { return 0x68; }
uint8_t TrackImu_UsesSharedBus(void) { return 0; }
void Bluetooth_Task(void) { }
Bluetooth_Command_t Bluetooth_GetCommand(void) { return BT_CMD_NONE; }
uint8_t Bluetooth_GetDriveLevel(void) { return 1; }
void Bluetooth_ClearCommand(void) { }
void Serial_Select(Serial_Use_t use) { (void)use; }
void Motor_ShortBrake(void) { ++brakes;Motor_Stop(); }
void OLED_Clear(void) { }
void OLED_ClearArea(int16_t x,int16_t y,uint8_t w,uint8_t h) { (void)x;(void)y;(void)w;(void)h; }
void OLED_ShowChar(int16_t x,int16_t y,char c,uint8_t size) { (void)x;(void)y;(void)c;(void)size; }
void OLED_ShowString(int16_t x,int16_t y,char *s,uint8_t size)
{
    (void)size;
    if(x==0 && y==0) { assert(strlen(s)<sizeof(pageTitle));strcpy(pageTitle,s); }
}
void OLED_Printf(int16_t x,int16_t y,uint8_t size,char *format,...)
{ (void)x;(void)y;(void)size;(void)format; }
void OLED_Update(void) { }
void OLED_QueuePages(uint8_t first,uint8_t last) { (void)first;(void)last; }

static void enter(TrackRunProfile profile)
{
    keysRead=0;calibrated=0;pageTitle[0]=0;expectedProfile=profile;
    if(profile==TRACK_PROFILE_STABLE) CarMenu_RunLine();
    else if(profile==TRACK_PROFILE_SPEED_TEST) CarMenu_RunSpeedTest();
    else CarMenu_RunTrack("RANDOM",9);
    assert(keysRead==61 && cmd_l==0 && cmd_r==0);
    assert(!strcmp(pageTitle,profile==TRACK_PROFILE_STABLE ? "LINE" :
                              profile==TRACK_PROFILE_SPEED_TEST ? "M1.0" : "RANDOM"));
}

int main(void)
{
    TrackParameters p={500,9,400,400,600,100,800,1000,5000,120,250};
    hostFreshFlash();setup(0);assert(TrackSettings_SaveAll(&p));
    enter(TRACK_PROFILE_SPEED_TEST);
    enter(TRACK_PROFILE_STABLE);
    enter(TRACK_PROFILE_RANDOM);
    enter(TRACK_PROFILE_STABLE);
    assert(brakes==4 && !memcmp(&p,TrackSettings_Get(),sizeof(p)));
    puts("Actual CarMenu entry/calibrate/start/run/stop/back paths pass for SPEED -> LINE -> RANDOM -> LINE; LINE uses direct OLD4.2 PWM, tuning remains test-only, target laps remain 9");
    return 0;
}
