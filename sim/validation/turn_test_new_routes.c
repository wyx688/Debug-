#include "turn_flash_host.h"
#define NEW_MOTION_EXTERNAL_HOST
#define main original_sim_main
#include "../../sim/sim.c"
#undef main
#include "../../Hardware/LapTrack.c"
#include "../../Hardware/MotionControl.c"

static TrackImuSample hostSample;
Encoder_Sample_t Encoder_GetTotals(void)
{
    Encoder_Sample_t sample = {0};
    sample.LeftTotal = (int32_t)lround(cnt_l);
    sample.RightTotal = (int32_t)lround(cnt_r);
    return sample;
}
TrackImuSample TrackImu_GetSample(void) { return hostSample; }
void TrackImu_ObserveMotion(uint32_t now, float speed, float yaw, uint8_t straight)
{
    (void)now; (void)speed; (void)yaw; (void)straight;
}

static Car_ControlState_t hostState;
static double angle;
static void setup(int speedTest)
{
    TrackProfile_Select(TRACK_PROFILE_SPEED_TEST);
    TrackParameters parameters = *TrackSettings_Get();
    parameters.speedTest = 1000;
    assert(TrackSettings_SaveAll(&parameters));
    memset(&hostState,0,sizeof(hostState));
    memset(&hostSample,0,sizeof(hostSample));
    g_millis = 0;
    wheel_l = wheel_r = cmd_l = cmd_r = cnt_l = cnt_r = cnt_emit_l = cnt_emit_r = 0;
    angle = 0;
    Track_Control_UseSpeedProfile(speedTest ? parameters.speedTest : 0U);
    Track_Control_Reset(&hostState);
    Track_BeginRun(g_millis,31,1);
    run.distance = 1500;
    bar.mapSide = 1; bar.exits = 1; bar.firstExit = 0;
}
static void tick(uint8_t bits, int fixedCourse)
{
    physics_step(0.001);
    ++g_millis;
    angle += (wheel_r-wheel_l) * 57.2957795 / 145.0 * 0.001;
    if (g_millis % 12U == 0) {
        hostSample.at = g_millis;
        hostSample.valid = hostSample.continuity = 1;
        hostSample.angleMilliDegrees = (int32_t)(angle*1000);
        hostSample.yawMilliDegreesPerSec = (int32_t)((wheel_r-wheel_l)*57295.7795/145.0);
        Track_Control_SetImu(hostSample);
    }
    MotionControl_Poll(g_millis);
    if (fixedCourse && g_millis % 3U == 0) Track_Control_Observe(&hostState,g_millis,bits);
    if (g_millis % (fixedCourse ? 36U : 5U) == 0) {
        if (fixedCourse) Track_Control_RunMask(&hostState,g_millis,bits);
        else {
            Encoder_Sample_t encoder = Encoder_GetSampleAndClear();
            Track_Step(g_millis,bits,encoder.LeftDelta,encoder.RightDelta);
        }
    }
    assert(cmd_l >= -1000 && cmd_l <= 1000 && cmd_r >= -1000 && cmd_r <= 1000);
}

#ifndef TURN_ROUTE_LIBRARY
int main(void)
{
    unsigned i;
    MotionControlState feedback;
    setbuf(stdout,NULL);
    hostFreshFlash();
    setup(0);
    for (i=0;i<5000;++i) tick(4,1);
    feedback=MotionControl_GetState();
    printf("Fixed-course route speed target=%d actual=%d, yaw=%d, encoderReady=%u\n",
           feedback.targetSpeedMmPerSec,feedback.speedMmPerSec,feedback.yawDegreesPerSec,feedback.encoderReady);
    assert(feedback.encoderReady && feedback.imuReady);
    assert(abs(feedback.targetSpeedMmPerSec-feedback.speedMmPerSec)<10);
    Track_Control_Reset(&hostState);
    assert(MotionControl_GetState().encoderReady==0);
    for(i=0;i<1000;++i) tick(4,1);
    assert(MotionControl_GetState().encoderReady);
    puts("Route reset / encoder clear rebases the fast loop without a false speed spike");
    for(i=0;i<400;++i) tick(12,1);
    assert(MotionControl_GetState().targetYawDegreesPerSec>0);
    Track_Halt(g_millis);
    for(i=0;i<100;++i) MotionControl_Poll(++g_millis);
    assert(cmd_l==0 && cmd_r==0);
    puts("Weighted sensor deviation produces a yaw target; halt clears final actuator output");

    setup(1);
    for(i=0;i<5000;++i) tick(4,1);
    feedback=MotionControl_GetState();
    printf("Speed-test target=%d actual=%d PWM=%d/%d\n",feedback.targetSpeedMmPerSec,
           feedback.speedMmPerSec,feedback.leftPwm,feedback.rightPwm);
    assert(feedback.targetSpeedMmPerSec>=900);
    assert(feedback.leftPwm>=990 && feedback.rightPwm>=990);
    run.distance=3000; /* The mapped island approach removes straight boost. */
    /* X1.1 introduced a bounded speed ramp; allow 300 ms from full target. */
    for(i=0;i<300;++i) tick(4,1);
    assert(MotionControl_GetState().targetSpeedMmPerSec<400);
    puts("Highest speed-test setting reaches full PWM and brakes at the mapped island approach");

    setup(0);
    Track_Start(0,31,1,280);
    for(i=0;i<4000;++i) tick(4,0);
    feedback=MotionControl_GetState();
    assert(feedback.encoderReady && abs(feedback.speedMmPerSec-266)<10);
    for(i=0;i<400;++i) tick(6,0);
    assert(MotionControl_GetState().targetYawDegreesPerSec<0);
    Track_Halt(g_millis);
    for(i=0;i<100;++i) MotionControl_Poll(++g_millis);
    assert(cmd_l==0 && cmd_r==0);
    puts("Random tracking also reaches the speed loop, yaw loop and stop path");
    return 0;
}

#endif
