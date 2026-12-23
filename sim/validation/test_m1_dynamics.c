/* M1.0: real 3 ms observation / 12 ms encoder cadence, mirrored tracks. */
#ifndef M1_SPEED_MODEL
#define STABLE_LINE_ONLY
#define TRACK_SRC "../Hardware/StableTrack_OLD4_2.inc"
#endif
#define TURN_ROUTE_LIBRARY
#include "turn_test_new_routes.c"

static void realTick(int flicker)
{
    uint8_t bits;
    physics_step(0.001); ++g_millis;
    angle += (wheel_r-wheel_l)*57.2957795/145.0*0.001;
    if(g_millis%12U==0) {
        hostSample.at=g_millis; hostSample.valid=hostSample.continuity=1;
        hostSample.angleMilliDegrees=(int32_t)(angle*1000);
        hostSample.yawMilliDegreesPerSec=(int32_t)((wheel_r-wheel_l)*57295.7795/145.0);
        Track_Control_SetImu(hostSample);
    }
    bits=sample_bits();
    MotionControl_Poll(g_millis);
    if(flicker && bits==4U && g_millis%30U>=6U) bits=0;
    if(g_millis%3U==0) Track_Control_Observe(&hostState,g_millis,bits);
    if(g_millis%12U==0) {
        Track_Control_RunMask(&hostState,g_millis,bits);
        Track_ObserveLine(g_millis,hostState.TrackState,&hostState.Encoder);
    }
    if(Track_Status()!=LAP_RUNNING)
        printf("STOP t=%u phase=%d gap=%d bits=%u corners=%u ringYaw=%ld x=%.1f y=%.1f heading=%.1f\n",
               g_millis,route.phase,gap.phase,bits,route.corners,(long)route.ringYaw,car_x,car_y,car_th*180/M_PI);
    assert(Track_Status()==LAP_RUNNING);
}

static void resetModel(void)
{
    hostFreshFlash(); setup(0);
#ifdef M1_SPEED_MODEL
    TrackProfile_Select(TRACK_PROFILE_SPEED_TEST);
#else
    TrackProfile_Select(TRACK_PROFILE_STABLE);
#endif
    Track_Control_Reset(&hostState); Track_BeginRun(0,4,1);
    run.distance=1500; bar.mapSide=0; bar.exits=0;
    car_x=-200; car_y=car_th=0; nseg=0;
}

static void cornerModel(int side, double gain)
{
    unsigned approach=0, finish=0, turnStart=0, turnFinish=0;
    double maxOutside=0;
    resetModel(); g_gain_l=gain; g_gain_r=1.0;
    track_straight(-500,1000); seg(1000,0,1000,side*2000);
    while(g_millis<12000U) {
        realTick(0);
        assert(cmd_l>=0 && cmd_r>=0);
        if(!approach && car_x>=850) approach=g_millis;
        if(!turnStart && fabs(car_th*180/M_PI)>=10) turnStart=g_millis;
        if(!turnFinish && fabs(car_th*180/M_PI)>=80) turnFinish=g_millis;
        if(car_y*side>=150 && fabs(car_x-1000)>maxOutside) maxOutside=fabs(car_x-1000);
        if(car_y*side>=350 && fabs(car_th*180/M_PI-side*90)<10) {finish=g_millis;break;}
    }
    printf("CORNER side=%d leftGain=%.2f responseMs=%.0f sectionMs=%u rotation10to80Ms=%u maxOutsideMm=%.2f headingErrorDeg=%.2f\n",
           side,gain,g_response_s*1000,finish-approach,turnFinish-turnStart,maxOutside,fabs(car_th*180/M_PI-side*90));
    assert(approach && finish && maxOutside<80 && fabs(car_x-1000)<55);
    Track_Halt(g_millis); assert(cmd_l==0 && cmd_r==0);
}

static void ringModel(int side,int length,int flicker)
{
    unsigned entry=0, exit=0, reverseMs=0;
    int j;
#ifdef M1_TRACE
    int oldPhase=-1, oldCorners=-1;
#endif
    resetModel(); g_gain_l=g_gain_r=1.0;
    track_straight(-500,10000); track_hex(2000,length);
    if(side<0) for(j=0;j<nseg;++j) {segs[j].y1=-segs[j].y1;segs[j].y2=-segs[j].y2;}
    while(g_millis<60000U) {
        realTick(flicker);
#ifdef M1_TRACE
        if(route.phase!=oldPhase || route.corners!=oldCorners) {
            printf("TRACE %u phase=%d corners=%u ringYaw=%ld leg=%ld bits=%u pos=%.1f/%.1f yaw=%.1f\n",
                   g_millis,route.phase,route.corners,(long)route.ringYaw,(long)route.leg,sample_bits(),car_x,car_y,car_th*180/M_PI);
            oldPhase=route.phase; oldCorners=route.corners;
        }
#endif
        if(!entry && route.phase==SELECT_ENTRY) entry=g_millis;
        if(cmd_l<0 || cmd_r<0) ++reverseMs;
        if(!exit && route.phase==ON_OUTER_LINE) exit=g_millis;
        if(exit && g_millis-exit>=800U) break;
    }
    printf("RING side=%d edgeMm=%d flicker=%d entered=%u exited=%u circuitMs=%u reverseMs=%u lateralMm=%.2f headingDeg=%.2f\n",
           side,length,flicker,entry,exit,exit?exit-entry:0,reverseMs,car_y,remainder(car_th*180/M_PI,360));
#ifndef M1_BASELINE
    assert(entry && exit && fabs(car_y)<25 && fabs(remainder(car_th*180/M_PI,360))<15);
#endif
    Track_Halt(g_millis); assert(cmd_l==0 && cmd_r==0);
}

int main(void)
{
    int side; setbuf(stdout,NULL);
#ifndef M1_SPEED_MODEL
    for(side=-1;side<=1;side+=2) {
        cornerModel(side,1.0);cornerModel(side,0.90);
        g_response_s=0.10;cornerModel(side,1.0);g_response_s=0.06;
    }
#endif
    for(side=-1;side<=1;side+=2) {ringModel(side,440,0);ringModel(side,500,1);}
    return 0;
}
