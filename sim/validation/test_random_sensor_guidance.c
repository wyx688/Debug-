#define TURN_ROUTE_LIBRARY
#include "turn_test_new_routes.c"

static int randomDifferential(uint8_t bits,int32_t angleMd,int32_t rateMdps)
{
    hostFreshFlash();setup(0);TrackProfile_Select(TRACK_PROFILE_RANDOM);
    Track_Start(1000,4,1,280);g_millis=1000;
    run.onStartBar=0;run.distance=1500;
    hostSample.valid=hostSample.continuity=1;hostSample.at=g_millis;
    hostSample.angleMilliDegrees=angleMd;hostSample.yawMilliDegreesPerSec=rateMdps;
    motion.leftSign=motion.rightSign=1;motion.haveEncoder=motion.haveImu=1;
    motion.lastImuAngle=angleMd;motion.continuity=1;
    motion.yawAngle=0;motion.yawTarget=20;motion.yawIntegral=80;
    motion.targetSpeed=motion.previousTargetSpeed=motion.speed=250;
    Track_Step(g_millis,bits,1,1);
    assert(run.motion==FOLLOW && motion.sensorGuidance);
    g_millis+=6;hostSample.at=g_millis;
    hostSample.angleMilliDegrees+=rateMdps*6/1000;
    MotionControl_Poll(g_millis);
    assert(motion.yawIntegral==0);
    assert(cmd_l>0 && cmd_r>0);
    return (int)cmd_r-(int)cmd_l;
}

int main(void)
{
    int reference;
    setbuf(stdout,NULL);
    assert(randomDifferential(4,0,0)==0);
    assert(randomDifferential(4,270000,60000)==0);
    assert(randomDifferential(4,-90000,-60000)==0);
    reference=randomDifferential(12,0,0);
    assert(reference>0 && reference==randomDifferential(12,270000,60000));
    assert(reference==randomDifferential(12,-90000,-60000));
    reference=randomDifferential(6,0,0);
    assert(reference<0 && reference==randomDifferential(6,270000,60000));
    assert(reference==randomDifferential(6,-90000,-60000));
    Track_Halt(g_millis);MotionControl_Poll(g_millis+12);
    assert(cmd_l==0 && cmd_r==0);
    puts("RANDOM: center produces equal drive; real left/right probe corrections survive angle/rate history; halt remains zero");
    return 0;
}
