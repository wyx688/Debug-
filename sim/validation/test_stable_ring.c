#define STABLE_LINE_ONLY
#define TRACK_SRC "../Hardware/StableTrack_OLD4_2.inc"
#define TURN_ROUTE_LIBRARY
#include "turn_test_new_routes.c"

static void model(int side,int length,int flicker)
{
    unsigned i;int j,entered=0,exited=0;uint32_t exitedAt=0;
    TrackParameters p;
    hostFreshFlash();p=*TrackProfile_StableParameters();assert(TrackSettings_SaveAll(&p));setup(0);
    TrackProfile_Select(TRACK_PROFILE_STABLE);
    Track_Control_Reset(&hostState);Track_BeginRun(0,4,1);
    run.distance=1500;bar.mapSide=0;bar.exits=0;
    car_x=-200;car_y=car_th=0;nseg=0;
    track_straight(-400,10000);track_hex(2000,length);
    if(side<0)for(j=0;j<nseg;++j){segs[j].y1=-segs[j].y1;segs[j].y2=-segs[j].y2;}
    for(i=0;i<55000;++i) {
        uint8_t bits=sample_bits();
        if(flicker && bits==4 && i%30>=6) bits=0;
        tick(bits,1);
        if(g_millis%36U==0) {
            Track_ObserveLine(g_millis,hostState.TrackState,&hostState.Encoder);
            if(Track_Status()!=LAP_RUNNING)
                printf("FAIL side=%d length=%d t=%u phase=%d x=%.1f y=%.1f heading=%.1f ring=%ld corners=%u bits=%u\n",
                       side,length,g_millis,route.phase,car_x,car_y,car_th*180/M_PI,(long)route.ringYaw,route.corners,bits);
            assert(Track_Status()==LAP_RUNNING);
        }
        if(route.phase==SELECT_ENTRY)entered=1;
        if(route.phase==ON_OUTER_LINE&&!exited){exited=1;exitedAt=g_millis;}
        if(exited&&g_millis-exitedAt>=800)break;
    }
    printf("Stable polygon side=%d edge=%d centerFlicker=%d entered=%d exited=%d y=%.1f heading=%.1f t=%u\n",
           side,length,flicker,entered,exited,car_y,car_th*180/M_PI,g_millis);
    assert(entered&&exited&&fabs(car_y)<20);
    assert(fabs(remainder(car_th*180/M_PI,360.0))<15);
    Track_Halt(g_millis);assert(cmd_l==0&&cmd_r==0);
}

static void entryAndExit(void)
{
    int side;unsigned j;
    for(side=-1;side<=1;side+=2) {
        hostFreshFlash();setup(0);TrackProfile_Select(TRACK_PROFILE_STABLE);
        Track_Control_Reset(&hostState);Track_BeginRun(0,4,1);
        run.distance=3000;bar.mapSide=side;bar.exits=1;bar.firstExit=0;
        g_millis=1000;route.armed=1;route.lastStep=100;route.entryRunup=1800;
        route.leftSign=route.rightSign=1;
        for(j=0;j<60;j+=3){g_millis+=3;Ring_Observe(g_millis,side>0?5:20);}
        assert(!route.confirmed);
        route.lastStep=0;
        for(j=0;j<60;j+=3){g_millis+=3;Ring_Observe(g_millis,side>0?20:5);}
        assert(!route.confirmed);
        route.lastStep=100;
        for(j=0;j<30;j+=3){g_millis+=3;Ring_Observe(g_millis,side>0?20:5);}
        assert(route.confirmed==side);
        /* A late route with no selected exit cannot timeout into rejoin. */
        route.phase=FIND_EXIT;route.lastPulse=g_millis;
        Ring_Timeout(&hostState,side>0?5:20,g_millis,50);
        assert(route.phase!=REJOIN_EXIT&&route.phase!=ON_OUTER_LINE);
        route.phase=REJOIN_EXIT;route.side=side;route.lastStep=100;route.travel=800;
        route.lastPulse=g_millis;route.exitLineAt=g_millis;route.exitLineTravel=route.travel;
        follow.yawRate=0;
        for(j=0;j<60;j+=3){g_millis+=3;Ring_RejoinExit(&hostState,side>0?8:2,0);if(route.phase==ON_OUTER_LINE)break;}
        assert(route.phase==ON_OUTER_LINE);
    }
    puts("Stable ring: wrong-side/stationary forks rejected, actual same-side entry confirmed, late timeout cannot choose exit, inner-only stripe completes rejoin");
}

int main(void)
{
    setbuf(stdout,NULL);entryAndExit();
    model(1,440,0);model(-1,440,0);model(1,500,1);model(-1,500,1);
    return 0;
}
