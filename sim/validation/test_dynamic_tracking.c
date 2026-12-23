#define EXIT_TRANSITION_LIBRARY
#include "test_exit_transition.c"

static void controlAt(uint8_t bits, unsigned elapsed)
{
    sampleAt(g_millis+elapsed,hostSample.angleMilliDegrees,1,1);
    hostState.Encoder.LeftDelta=hostState.Encoder.RightDelta=12;
    route.lastPulse=g_millis;
    route.travel+=24;
    Track_Control_Observe(&hostState,g_millis,bits);
    if(route.phase==REJOIN_EXIT) Track_RunJunction(&hostState,g_millis,bits);
    Track_ObserveLine(g_millis,hostState.TrackState,&hostState.Encoder);
}

int main(void)
{
    int side;unsigned j;int positive=0,negative=0;
    hostFreshFlash();setbuf(stdout,NULL);
    for(side=-1;side<=1;side+=2) {
        uint8_t inner=side>0 ? 8 : 2;
        startCapture(side,200);
        route.travel=1000;
        pollExit(inner,54,1);
        assert(route.phase==ON_OUTER_LINE && !ringTurn.active);
        assert(!(inner&4U));
        /* Exercise the ordinary follow path for longer than the old exit timeout,
           always without a center reading. Real encoder progress reaches LapTrack. */
        for(j=0;j<3000;j+=36) {
            controlAt(inner,36);
            assert(Track_Status()==LAP_RUNNING && route.phase!=JUNCTION_LOST);
            assert(hostState.SpeedLoop.LeftTarget+hostState.SpeedLoop.RightTarget>0);
            assert((hostState.SpeedLoop.RightTarget-hostState.SpeedLoop.LeftTarget)*side>0);
        }
        printf("Side %d: center always white, stable inner stripe hands off and keeps actual lap running for 3 seconds\n",side);
    }

    startCapture(1,0);
    for(j=0;j<3000;j+=36) {
        controlAt(16,36);
        assert(route.phase==REJOIN_EXIT && Track_Status()==LAP_RUNNING);
        if(j>=72) assert(hostState.SpeedLoop.RightTarget>hostState.SpeedLoop.LeftTarget);
    }
    puts("Outer-only live guidance refreshes recovery budget instead of failing the old total capture timer");

    startCapture(1,0);
    for(j=0;j<2400;j+=36) {
        controlAt(10,36); /* Both inner probes, center white: choose the outer exit cluster. */
        assert(route.phase==REJOIN_EXIT && Track_Status()==LAP_RUNNING);
        assert(route.exitPosition==-50);
    }
    puts("Separated side hits also remain live guidance; the selected outer exit cluster determines direction");

    startCapture(1,0);
    pollExit(16,60,1);
    pollExit(0,240,1);
    assert(route.phase==REJOIN_EXIT && hostState.SpeedLoop.LeftTarget+hostState.SpeedLoop.RightTarget>0);
    pollExit(8,54,1);
    assert(route.phase==ON_OUTER_LINE);
    puts("240ms all-white dropout searches and recovers on the inner stripe without ever needing center black");

    startCapture(1,0);
    pollExit(16,60,1);
    for(j=0;j<1050;j+=3) {
        sampleAt(g_millis+3,hostSample.angleMilliDegrees,1,1);
        route.travel+=1; /* Slow search remains within 180mm blind-travel budget. */
        route.lastPulse=g_millis;
        Track_Control_Observe(&hostState,g_millis,0);
        assert(route.phase==REJOIN_EXIT);
        positive|=route.exitTrim>10;
        negative|=route.exitTrim<-10;
    }
    assert(positive && negative);
    pollExit(2,54,1);
    assert(route.phase==ON_OUTER_LINE);
    puts("Persistent short-range white causes both yaw search directions, then a right inner hit immediately changes guidance");

    freshEntry(1,0);
    for(j=0;j<60;j+=3) {
        sampleAt(g_millis+3,hostSample.angleMilliDegrees,1,1);
        Track_Control_Observe(&hostState,g_millis,8);
    }
    assert(gap.trackSide==-1);
    for(j=0;j<180;j+=3) {
        sampleAt(g_millis+3,hostSample.angleMilliDegrees,1,1);
        Track_Control_Observe(&hostState,g_millis,0);
        assert(gap.phase==GAP_CROSS && route.phase!=JUNCTION_LOST);
        assert(hostState.SpeedLoop.LeftTarget+hostState.SpeedLoop.RightTarget>0);
    }
    assert(hostState.SpeedLoop.RightTarget>hostState.SpeedLoop.LeftTarget);
    for(j=0;j<60;j+=3) {
        sampleAt(g_millis+3,hostSample.angleMilliDegrees,1,1);
        Track_Control_Observe(&hostState,g_millis,8);
    }
    assert(gap.phase==GAP_IDLE && route.phase!=JUNCTION_LOST);
    puts("Ordinary main-line dropout first searches toward the last side, then returns to live inner guidance without a center hit");

    gap.phase=GAP_CAPTURE;gap.travel=250;
    gap.started=g_millis;gap.firstTick=0;
    hostState.Encoder.LeftDelta=hostState.Encoder.RightDelta=0;
    Track_CheckGap(&hostState,g_millis,2);
    assert(gap.phase==GAP_IDLE);
    puts("Generic corner capture also accepts a visible inner stripe after sufficient forward travel");

    startCapture(1,0);pollExit(16,60,1);
    route.travel+=GAP_MAX_SUM+1;pollExit(0,3,1);
    Track_ObserveLine(g_millis,hostState.TrackState,&hostState.Encoder);
    assert(Track_Status()==LAP_LOST && cmd_l==0 && cmd_r==0);
    startCapture(1,0);pollExit(16,60,1);
    g_millis+=controlSettings.lostLineMs+1;
    Track_Control_Observe(&hostState,g_millis,0);
    assert(route.phase==JUNCTION_LOST);
    puts("Real total loss still obeys configured timeout and maximum blind travel");
    Track_Control_Reset(&hostState);
    assert(!ringTurn.active && !route.exitLineAt);
    Track_Halt(g_millis);assert(cmd_l==0 && cmd_r==0);
    return 0;
}
