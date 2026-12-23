/* A heading history may qualify a route; only real tape requests a turn. */
#define TURN_ROUTE_LIBRARY
#include "turn_test_new_routes.c"

static void resetMain(void)
{
    hostFreshFlash(); setup(0);
#ifdef SENSOR_TURN_STABLE
    TrackProfile_Select(TRACK_PROFILE_STABLE);
#else
    TrackProfile_Select(TRACK_PROFILE_SPEED_TEST);
#endif
    Track_Control_Reset(&hostState); Track_BeginRun(0,4,1);
    run.distance=1500; run.onStartBar=0;
    memset(&bar,0,sizeof(bar));
    g_millis=1000;
    route.leftSign=route.rightSign=1;
    route.lastPulse=g_millis;
    hostSample.valid=hostSample.continuity=1;hostSample.at=g_millis;
    Track_Control_SetImu(hostSample);
#ifndef SENSOR_TURN_STABLE
    /* These cases start after encoder-direction acquisition. */
    motion.leftSign=motion.rightSign=1;motion.haveEncoder=1;
    motion.at=g_millis;
#endif
}

static int motorDifference(uint8_t bits,int angleMd,int rateMdps,int oldTrim)
{
    resetMain();
    hostSample.angleMilliDegrees=angleMd;
    hostSample.yawMilliDegreesPerSec=rateMdps;
    Track_Control_SetImu(hostSample);
    follow.trim=(int16_t)oldTrim;
    follow.yawRate=(int16_t)(-rateMdps/3180);
#ifndef SENSOR_TURN_STABLE
    /* An old corner may leave an angle error and integral behind. */
    motion.yawAngle=120.0f;motion.yawTarget=140.0f;
    motion.yawIntegral=70.0f;
    motion.targetSpeed=motion.previousTargetSpeed=motion.speed=230.0f;
    motion.haveImu=1;motion.continuity=hostSample.continuity;
    motion.lastImuAngle=angleMd;
#endif
    Track_FollowLine(&hostState,g_millis,bits);
    assert(Track_Control_OnMainLine());
    g_millis+=6;
    hostSample.at=g_millis;
    hostSample.angleMilliDegrees+=rateMdps*6/1000;
#ifndef SENSOR_TURN_STABLE
    MotionControl_Poll(g_millis);
#ifndef SENSOR_TURN_BASELINE
    assert(motion.sensorGuidance);
    assert(motion.yawIntegral==0);
#endif
#endif
    assert(cmd_l>0 && cmd_r>0);
    return (int)cmd_r-(int)cmd_l;
}

static void sensorCommands(void)
{
    int base,left,right,rate;
    for(rate=-60000;rate<=60000;rate+=60000) {
        /* Different initial reference headings, with plausible 60 deg/s motion. */
        assert(motorDifference(4,90000,rate,80)==0);
        assert(motorDifference(4,-270000,rate,-80)==0);
    }
    base=motorDifference(8,0,0,0);
    left=motorDifference(8,90000,60000,0);
    right=motorDifference(8,-270000,-60000,0);
    assert(base>0 && base==left && base==right);
    base=motorDifference(2,0,0,0);
    left=motorDifference(2,90000,60000,0);
    right=motorDifference(2,-270000,-60000,0);
    assert(base<0 && base==left && base==right);
    puts("Main-line center clears old steering; identical left/right probe errors produce identical motor differentials despite heading/rate history");
}

#ifndef SENSOR_TURN_STABLE
static int randomDifference(uint8_t bits,int rateMdps)
{
    resetMain();TrackProfile_Select(TRACK_PROFILE_RANDOM);
    Track_Start(g_millis,4,1,280);
    motion.leftSign=motion.rightSign=1;motion.haveEncoder=1;
    motion.haveImu=1;motion.continuity=1;
    motion.lastImuAngle=hostSample.angleMilliDegrees=90000;
    hostSample.yawMilliDegreesPerSec=rateMdps;
    motion.yawAngle=90;motion.yawTarget=110;motion.yawIntegral=70;
    motion.targetSpeed=motion.previousTargetSpeed=motion.speed=230;
    Track_Step(g_millis,bits,0,0);
#ifndef SENSOR_TURN_BASELINE
    assert(motion.sensorGuidance);
#endif
    assert(run.motion==FOLLOW);
    g_millis+=6;hostSample.at=g_millis;
    hostSample.angleMilliDegrees+=rateMdps*6/1000;
    MotionControl_Poll(g_millis);
    return (int)cmd_r-(int)cmd_l;
}

static void randomCommands(void)
{
    assert(randomDifference(4,60000)==0);
    assert(randomDifference(4,-60000)==0);
    assert(randomDifference(12,0)>0);
    assert(randomDifference(12,0)==randomDifference(12,60000));
    assert(randomDifference(6,0)<0);
    assert(randomDifference(6,0)==randomDifference(6,-60000));
    Track_Halt(g_millis);g_millis+=12;MotionControl_Poll(g_millis);
    assert(cmd_l==0 && cmd_r==0);
    puts("Random normal follow keeps sensor guidance for center and both side corrections; heading history cannot add differential and halt stays stopped");
}
#endif

static void configureWindow(int rectangle)
{
    resetMain();run.onStartBar=1;
    if(rectangle) {
        run.distance=6000;bar.mapSide=-1;
        bar.pivot[0]=5900;bar.pivot[1]=4800;bar.pivot[2]=4600;
        bar.angle[0]=-1.57f;
        assert(Track_RectangleTurn()==-1);
    } else {
        run.distance=180;
        assert(Track_AtLaunchElbow());
    }
}

static void observe(uint8_t bits,unsigned duration)
{
    unsigned t;
    for(t=0;t<duration;t+=3) {
        g_millis+=3;hostSample.at=g_millis;
        Track_Control_SetImu(hostSample);
        Track_Control_Observe(&hostState,g_millis,bits);
        if(g_millis%12U==0) Track_Control_RunMask(&hostState,g_millis,bits);
    }
}

static void mappedDropout(void)
{
    int rectangle;unsigned duration;
    for(rectangle=0;rectangle<=1;++rectangle) {
        for(duration=12;duration<=48;duration*=2) {
            configureWindow(rectangle);
            observe(4,60);observe(0,duration);
            assert(gap.phase==GAP_IDLE && !gap.hint);
            assert(!gap.launchTurn && !gap.rectangleCreep);
        }
        configureWindow(rectangle);
        observe(4,60);
        observe(0,96);
        assert(!gap.launchTurn && !gap.rectangleCreep);
        assert(gap.phase!=GAP_SEEK && gap.phase!=GAP_TURN_TO_LINE);
        assert(!gap.hint && !route.candidate && !route.confirmed);
    }
    /* Real right shoulder + right outside stripe still requests a corner. */
    configureWindow(1);
    observe(7,30);observe(1,12);observe(0,3);
    assert(gap.phase==GAP_SEEK && gap.hint==-1);
    puts("Launch/rectangle map windows cannot start a turn from center-only dropout; a real sustained shoulder and outside stripe still turn");
}

static void exitNeedsTape(void)
{
    resetMain();
    route.side=1;route.phase=FIND_EXIT;route.armed=1;
    route.ringYaw=6L*RING_CORNER_ANGLE;
    route.ringTravel=16000;route.legAverage=3240;
    route.started=route.lastPulse=g_millis;
#ifndef SENSOR_TURN_STABLE
    route.phase=ON_HEXAGON;
    ringTurn.active=ringTurn.complete=ringTurn.haveSample=1;
    ringTurn.side=1;ringTurn.milliDegrees=360000;
#endif
    observe(4,120);
    assert(route.phase==FIND_EXIT);
    assert(!route.candidate && !route.confirmed);
    Track_Halt(g_millis);
    assert(cmd_l==0 && cmd_r==0);
    g_millis+=12;MotionControl_Poll(g_millis);
    assert(cmd_l==0 && cmd_r==0);
    puts("A completed revolution only opens exit search; center tape cannot select a branch, and halt stays stopped");
}

int main(void)
{
    setbuf(stdout,NULL);
    sensorCommands();mappedDropout();exitNeedsTape();
#ifndef SENSOR_TURN_STABLE
    randomCommands();
#endif
#ifdef SENSOR_TURN_STABLE
    puts("Sensor-triggered steering regressions passed for LINE");
#else
    puts("Sensor-triggered steering regressions passed for SPEED TEST");
#endif
    return 0;
}
