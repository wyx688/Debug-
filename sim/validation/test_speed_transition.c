#define TURN_ROUTE_LIBRARY
#include "turn_test_new_routes.c"

static void configure(uint16_t setting)
{
    TrackParameters p=*TrackSettings_Get();
    p.baseSpeed=320;p.speedTest=setting;p.cornerSpeed=235;p.steerLimit=275;
    p.turnStrength=130;p.kp100=240;p.ki100=0;p.kd100=220;p.boostConfirmMs=48;
    assert(TrackSettings_SaveAll(&p));
    setup(0);Track_Control_UseSpeedProfile(setting);
}
int main(void)
{
    unsigned i;int previous,target,largestStep=0;
    MotionControlState feedback;
    hostFreshFlash();setbuf(stdout,NULL);
    configure(500);
    for(i=0;i<4000;++i) {
        tick(4,1);
        assert(motion.commandLeft+motion.commandRight<=1000);
        assert(MotionControl_GetState().targetSpeedMmPerSec<=475);
    }
    printf("Setting500 on the mapped long straight: target=%d, actual=%d\n",
           MotionControl_GetState().targetSpeedMmPerSec,MotionControl_GetState().speedMmPerSec);
    configure(540);
    for(i=0;i<4000;++i)tick(4,1);
    feedback=MotionControl_GetState();
    assert(feedback.targetSpeedMmPerSec==513);
    printf("Recommended setting540: target=%d actual=%d PWM=%d/%d\n",
           feedback.targetSpeedMmPerSec,feedback.speedMmPerSec,feedback.leftPwm,feedback.rightPwm);
    previous=feedback.targetSpeedMmPerSec;
    for(i=0;i<600;++i) {
        /* Repeated center / inner readings reproduce the abrupt speed-eligibility toggles. */
        uint8_t bits=i%120<60?12:4;
        tick(bits,1);
        target=MotionControl_GetState().targetSpeedMmPerSec;
        if(abs(target-previous)>largestStep)largestStep=abs(target-previous);
        assert(abs(target-previous)<=22);
        assert(target<=513);
        previous=target;
    }
    printf("Alternating center/inner samples: largest fast-loop speed-target step=%d mm/s\n",largestStep);
    for(i=0;i<300;++i)tick(16,1);
    assert(MotionControl_GetState().targetSpeedMmPerSec<=224);
    Track_Halt(g_millis);assert(cmd_l==0 && cmd_r==0);
    puts("Corner deceleration and immediate halt passed");
    return 0;
}
