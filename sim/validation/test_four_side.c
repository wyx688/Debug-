#define TURN_ROUTE_LIBRARY
#include "turn_test_new_routes.c"

static int16_t trace[2200][2];
static void neutralRun(TrackRunProfile profile, int flicker)
{
    unsigned i;
    hostFreshFlash();setup(0);
    TrackProfile_Select(profile);
    Track_Control_Reset(&hostState);Track_BeginRun(0,4,1);
    run.distance=1500;bar.mapSide=0;
    for(i=0;i<2200;++i) {
        uint8_t bits=flicker && i%30>=6 ? 0 : 4;
        tick(bits,1);
        assert(Track_Control_RouteStatus()!=TRACK_ROUTE_FAILED);
        assert(Track_Control_OnMainLine());
        assert(hostState.SpeedLoop.LeftTarget+hostState.SpeedLoop.RightTarget>0 || i<36);
        if(!flicker) { trace[i][0]=(int16_t)cmd_l;trace[i][1]=(int16_t)cmd_r; }
        else { assert(trace[i][0]==(int16_t)cmd_l && trace[i][1]==(int16_t)cmd_r); }
    }
}

static void sideRun(TrackRunProfile profile, int flicker)
{
    unsigned i;
    hostFreshFlash();setup(0);TrackProfile_Select(profile);
    Track_Control_Reset(&hostState);Track_BeginRun(0,4,1);
    run.distance=1500;bar.mapSide=0;
    for(i=0;i<700;++i) tick(4,1);
    for(i=0;i<900;++i) {
        uint8_t side=i<300?8:i<600?2:4;
        tick(flicker && side!=4 && i%12>=6 ? side|4U : side,1);
        assert(hostState.SpeedLoop.LeftTarget>0 && hostState.SpeedLoop.RightTarget>0);
        if(flicker) assert(Track_Control_RouteStatus()!=TRACK_ROUTE_FAILED);
    }
}

int main(void)
{
    TrackSensorMemory m={0};unsigned i;TrackRunProfile profile;
    setbuf(stdout,NULL);
    assert(TrackSensors_Position(8)==TrackSensors_Position(12));
    assert(TrackSensors_Position(2)==TrackSensors_Position(6));
    assert(TrackSensors_Position(16)==TrackSensors_Position(20));
    assert(TrackSensors_Position(1)==TrackSensors_Position(5));
    assert(TrackSensors_Position(0)==0 && TrackSensors_Position(4)==0);
    assert(TrackSensors_Hold(&m,10,0,1)==0); /* No fabricated startup line. */
    assert(TrackSensors_Hold(&m,100,4,1)==4);
    for(i=101;i<=148;++i) assert(TrackSensors_Hold(&m,i,0,1)==4);
    assert(TrackSensors_Hold(&m,149,0,1)==0);
    TrackSensors_Hold(&m,200,4,1);
    assert(TrackSensors_Hold(&m,201,0,0)==0); /* Mapped features bypass neutral hold. */
    TrackSensors_Hold(&m,250,8,1);
    assert(TrackSensors_Hold(&m,251,0,1)==0); /* Side then white is a corner/loss. */
    memset(&m,0,sizeof(m));TrackSensors_Hold(&m,0xfffffff0U,4,1);
    assert(TrackSensors_Hold(&m,0x10U,0,1)==4);
    assert(TrackSensors_Hold(&m,0x22U,0,1)==0);
    puts("Four-side position is invariant to center black/white; 48ms hold uses only real neutral evidence, duplicate polls and timestamp wrap do not extend it");
    for(profile=TRACK_PROFILE_STABLE;profile<=TRACK_PROFILE_SPEED_TEST;++profile) {
        sideRun(profile,0);sideRun(profile,1);
        neutralRun(profile,0);neutralRun(profile,1);
        printf("Profile %d: center flicker while all side probes are white produces exactly the same actuator trace as steady center black\n",profile);
        for(i=0;i<600;++i) tick(0,1);
        assert(!Track_Control_OnMainLine() || Track_Control_RouteStatus()==TRACK_ROUTE_FAILED);
        for(i=0;i<5500 && Track_Control_RouteStatus()!=TRACK_ROUTE_FAILED &&
            Track_Control_RouteStatus()!=TRACK_ROUTE_SPIN_LIMIT &&
            Track_Control_RouteStatus()!=TRACK_ROUTE_NO_PULSE;++i) tick(0,1);
        printf("Loss budget profile=%d status=%d phase=%d gap=%d started=%u now=%u travel=%ld scan=%u\n",profile,Track_Control_RouteStatus(),route.phase,gap.phase,gap.started,g_millis,(long)gap.travel,gap.scanPending);
        assert(Track_Control_RouteStatus()==TRACK_ROUTE_FAILED ||
               Track_Control_RouteStatus()==TRACK_ROUTE_SPIN_LIMIT ||
               Track_Control_RouteStatus()==TRACK_ROUTE_NO_PULSE);
        Track_ObserveLine(g_millis,hostState.TrackState,&hostState.Encoder);
        assert(Track_Status()!=LAP_RUNNING && cmd_l==0 && cmd_r==0);
    }
    puts("Continuous all-white still enters recovery and stops at the real loss budget in both modes");
    return 0;
}
