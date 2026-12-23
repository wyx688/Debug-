#define STABLE_LINE_ONLY
#define TRACK_SRC "../Hardware/StableTrack_OLD4_2.inc"
#define TURN_ROUTE_LIBRARY
#include "turn_test_new_routes.c"

static void stableTick(void)
{
    physics_step(0.001);
    ++g_millis;
    angle += (wheel_r-wheel_l)*57.2957795/145.0*0.001;
    if(g_millis%12U==0) {
        hostSample.at=g_millis;
        hostSample.valid=hostSample.continuity=1;
        hostSample.angleMilliDegrees=(int32_t)(angle*1000);
        hostSample.yawMilliDegreesPerSec=(int32_t)((wheel_r-wheel_l)*57295.7795/145.0);
        Track_Control_SetImu(hostSample);
    }
    if(g_millis%3U==0) Track_Control_Observe(&hostState,g_millis,sample_bits());
    if(g_millis%12U==0) {
        Track_Control_RunMask(&hostState,g_millis,sample_bits());
        Track_ObserveLine(g_millis,hostState.TrackState,&hostState.Encoder);
    }
}

static void corner(int side)
{
    unsigned i;
    double closest=10000.0, maxOutside=0.0;
    hostFreshFlash();setup(0);
    TrackProfile_Select(TRACK_PROFILE_STABLE);
    Track_Control_Reset(&hostState);Track_BeginRun(0,4,1);
    run.distance=1500;bar.mapSide=0;
    nseg=0;car_x=-200;car_y=car_th=0;
    track_straight(-500,1000);seg(1000,0,1000,side*1500);
    for(i=0;i<9500;++i) {
        {
            uint8_t bits=sample_bits();
            stableTick();
            if(cmd_l<0 || cmd_r<0) {
                printf("Reverse at %u bits=%u phase=%d gap=%d targets=%d/%d commands=%.0f/%.0f x=%.1f y=%.1f heading=%.1f\n",
                       g_millis,bits,route.phase,gap.phase,hostState.SpeedLoop.LeftTarget,
                       hostState.SpeedLoop.RightTarget,cmd_l,cmd_r,car_x,car_y,car_th*180/M_PI);
                assert(cmd_l>=0 && cmd_r>=0);
            }
        }
        assert(cmd_l>=0 && cmd_r>=0);
        if(car_y*side>180) {
            double error=fabs(car_x-1000);
            if(error<closest)closest=error;
            if(error>maxOutside)maxOutside=error;
        }
        if(g_millis%36U==0) {
            if(Track_Status()!=LAP_RUNNING)
                printf("LAP STOP side=%d t=%u bits=%u route=%d gap=%d x=%.1f y=%.1f heading=%.1f yaw=%ld travel=%ld\n",
                       side,g_millis,sample_bits(),route.phase,gap.phase,car_x,car_y,
                       car_th*180/M_PI,(long)gap.yaw,(long)gap.travel);
            assert(Track_Status()==LAP_RUNNING);
        }
    }
    printf("Corner side=%d x=%.1f y=%.1f heading=%.1f closest=%.1f maxOutside=%.1f\n",
           side,car_x,car_y,car_th*180/M_PI,closest,maxOutside);
    assert(car_y*side>400);
    assert(fabs(car_x-1000)<55);
    assert(fabs(car_th*180/M_PI-side*90)<20);
    assert(closest<30 && maxOutside<80);
}

int main(void)
{
    int side;
    setbuf(stdout,NULL);
    hostFreshFlash();setup(0);TrackProfile_Select(TRACK_PROFILE_STABLE);
    Track_Control_Reset(&hostState);Track_BeginRun(0,4,1);
    for(side=-1;side<=1;side+=2) {
        memset(&gap,0,sizeof(gap));
        gap.phase=GAP_CROSS;gap.trackSide=(int8_t)side;gap.whiteAt=100;
        Gap_DriveForward(&hostState,112,0);
        assert(hostState.SpeedLoop.LeftTarget>0 && hostState.SpeedLoop.RightTarget>0);
        assert((hostState.SpeedLoop.LeftTarget-hostState.SpeedLoop.RightTarget)*side>0);
    }
    puts("A white gap applies a forward correction toward the last visible stripe side immediately in both directions");
    corner(1);corner(-1);
    puts("Both 90-degree line-following turns hold close to the outgoing line without reversing either drive wheel");
    return 0;
}
