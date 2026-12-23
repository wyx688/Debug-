#define TURN_ROUTE_LIBRARY
#include "turn_test_new_routes.c"

static void runPolygon(int side, double length, int speedTest, int headingError, int blankMs)
{
    unsigned i; int j, entered=0, exited=0; uint32_t exitedAt=0;
    int perturbed=0;uint32_t blankAt=0;
    TrackParameters snapshot;
    hostFreshFlash();setup(0);
    snapshot=*TrackSettings_Get();snapshot.speedTest=540;
    assert(TrackSettings_SaveAll(&snapshot));
    Track_Control_Reset(&hostState);
    Track_Control_UseSpeedProfile(speedTest ? 540 : 0);
    bar.mapSide=0;bar.exits=0;
    car_x=-200;car_y=car_th=0;nseg=0;
    track_straight(-400,10000);track_hex(2000,length);
    if(side<0) for(j=0;j<nseg;++j) {
        segs[j].y1=-segs[j].y1;segs[j].y2=-segs[j].y2;
    }
    for(i=0;i<30000;++i) {
        int previousPhase=route.phase;
        uint8_t bits=sample_bits();
        if(route.phase==REJOIN_EXIT && !blankAt) blankAt=g_millis+24;
        if(blankAt && g_millis>=blankAt && g_millis<blankAt+(unsigned)blankMs) bits=0;
        tick(bits,1);
        if(g_millis%36U==0) {
            Track_ObserveLine(g_millis,hostState.TrackState,&hostState.Encoder);
            if(Track_Status()!=LAP_RUNNING)
                printf("LAP STOP status=%d side=%d edge=%.0f phase=%d gap=%d t=%u bits=%u headingError=%d x=%.1f y=%.1f heading=%.1f travel=%ld yaw=%ld gapYaw=%ld target=%ld\n",
                       Track_Status(),side,length,route.phase,gap.phase,g_millis,bits,headingError,
                       car_x,car_y,car_th*180/M_PI,(long)route.travel,(long)route.yaw,
                       (long)gap.yaw,(long)route.exitHeadingYaw);
            assert(Track_Status()==LAP_RUNNING);
        }
        if(route.phase==SELECT_EXIT && !perturbed) {
            route.exitHeadingYaw+=headingError;
            perturbed=1;
        }
        if(route.phase==JUNCTION_LOST)
            printf("FAIL t=%u phase=%d bits=%u x=%.1f y=%.1f angle=%.1f gap=%d travel=%ld ring=%ld yaw=%ld target=%ld\n",
                   g_millis,previousPhase,sample_bits(),car_x,car_y,car_th*180/M_PI,gap.phase,
                   (long)route.travel,(long)ringTurn.milliDegrees,(long)route.yaw,(long)route.exitHeadingYaw);
        assert(route.phase!=JUNCTION_LOST);
        if(route.phase==SELECT_ENTRY) {
            entered=1;
            assert(ringTurn.active && ringTurn.side==-side); /* Screen +Y is the car's right. */
        }
        if(route.phase==FIND_EXIT || route.phase==SELECT_EXIT) {
            assert(entered && ringTurn.complete);
        }
        if(route.phase==ON_OUTER_LINE && !exited) {
            assert(entered && ringTurn.complete && !ringTurn.active);
            exited=1;exitedAt=g_millis;
        }
        if(exited && g_millis-exitedAt>=800) break;
    }
    printf("Polygon side=%d edge=%.0f mode=%s headingError=%d blank=%dms: entered=%d exited=%d y=%.1f heading=%.1f time=%u\n",
           side,length,speedTest ? "540" : "base",headingError,blankMs,entered,exited,car_y,car_th*180/M_PI,g_millis);
    assert(entered && exited);
    assert(car_x>2200 && fabs(car_y)<20);
    assert(fabs(remainder(car_th*180/M_PI,360.0))<15);
    assert(!ringTurn.active && Track_Control_OnMainLine());
}

int main(void)
{
    setbuf(stdout,NULL);
    runPolygon(1,440,0,0,0);
    runPolygon(-1,440,0,0,0);
    runPolygon(1,500,1,0,0);
    runPolygon(-1,500,1,0,0);
    runPolygon(1,440,0,175,42);
    runPolygon(-1,440,0,-175,42);
    runPolygon(1,500,1,-175,42);
    runPolygon(-1,500,1,175,42);
    runPolygon(1,440,0,0,240);
    runPolygon(-1,440,0,0,240);
    puts("Physical sensor geometry + wheel/gyro model: both directions, both polygon sizes return to the trunk after yaw-qualified exits");
    return 0;
}
