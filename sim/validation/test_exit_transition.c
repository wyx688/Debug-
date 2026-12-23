#define RING_GATE_LIBRARY
#include "test_ring_yaw_gate.c"

static void startCapture(int side, int headingError)
{
    beginIsland(side);
    turnBy(side*360000);
    Ring_Observe(g_millis,4);
    see(side>0 ? 5 : 20,30);
    route.lastPulse=g_millis;
    Track_RunJunction(&hostState,g_millis,side>0 ? 5 : 20);
    assert(route.phase==SELECT_EXIT);
    route.travel=800;
    route.yaw=route.exitHeadingYaw+headingError;
    Track_RunJunction(&hostState,g_millis,8);
    assert(route.phase==REJOIN_EXIT);
    route.lastStep=72;
}

static void pollExit(uint8_t bits, unsigned ms, int valid)
{
    unsigned j;
    for(j=0;j<ms;j+=3) {
        sampleAt(g_millis+3,hostSample.angleMilliDegrees,(uint8_t)valid,1);
        route.travel+=6; /* About 290 mm/s of actual forward progress. */
        route.lastPulse=g_millis;
        Track_Control_Observe(&hostState,g_millis,bits);
        if(route.phase!=REJOIN_EXIT) break;
    }
}

#ifndef EXIT_TRANSITION_LIBRARY
int main(void)
{
    int side,previous;unsigned j;
    TrackParameters snapshot;
    hostFreshFlash();snapshot=*TrackSettings_Get();
    for(side=-1;side<=1;side+=2) {
        startCapture(side,200);
        pollExit(24,120,1);
        assert(route.phase==REJOIN_EXIT && gap.phase==GAP_IDLE);
        assert(route.exitTrim>0); /* The left stripe wins over a rightward old heading correction. */
        assert(hostState.SpeedLoop.LeftTarget>0 && hostState.SpeedLoop.RightTarget>0);
        assert(hostState.SpeedLoop.LeftTarget+hostState.SpeedLoop.RightTarget==480);
        for(j=0;j<120;j+=3) {
            previous=route.exitTrim;
            pollExit(j%12<6 ? 24 : 3,3,1);
            assert(abs(route.exitTrim-previous)<=12);
            assert(route.phase==REJOIN_EXIT);
        }
        pollExit(0,90,1);
        assert(route.phase==REJOIN_EXIT && gap.phase==GAP_IDLE);
        assert(hostState.SpeedLoop.LeftTarget+hostState.SpeedLoop.RightTarget>0);
        pollExit(4,54,1);
        assert(route.phase==ON_OUTER_LINE && !ringTurn.active);
        assert(Track_Control_OnMainLine());
    }
    puts("Both exits: outer-adjacent stripe keeps forward drive, sensor overrides 23-degree heading error, correction slew <=12/3ms, 90ms blank bridges, stable center completes handoff");

    startCapture(1,200);
    pollExit(24,120,0);
    assert(route.phase==REJOIN_EXIT && !imuSample.valid);
    pollExit(4,54,0);
    assert(route.phase==ON_OUTER_LINE);
    puts("After a yaw-qualified exit, gyro loss uses sensor/encoder feedback without a false stop");

    startCapture(1,0);
    pollExit(0,controlSettings.lostLineMs+3,1);
    assert(route.phase==JUNCTION_LOST);
    Track_ObserveLine(g_millis,hostState.TrackState,&hostState.Encoder);
    assert(Track_Status()==LAP_LOST && cmd_l==0 && cmd_r==0);
    startCapture(1,0);
    route.travel+=GAP_MAX_SUM+1;
    pollExit(0,3,1);
    assert(route.phase==JUNCTION_LOST);
    startCapture(1,0);
    route.started=g_millis-controlSettings.lostLineMs-1;
    Track_RunJunction(&hostState,g_millis,8);
    assert(route.phase==JUNCTION_LOST);
    startCapture(1,0);
    route.lastPulse=g_millis-701;
    Track_RunJunction(&hostState,g_millis,8);
    assert(route.phase==JUNCTION_LOST && route.noPulse);
    puts("Persistent loss, excessive blind travel, loss timeout and encoder loss still stop the real lap controller");

    beginIsland(1);turnBy(360000);Ring_Observe(g_millis,4);
    see(5,9);see(4,21);
    assert(route.confirmed==-1);
    beginIsland(1);turnBy(359999);see(5,9);see(4,21);
    assert(route.phase==ON_HEXAGON && !route.confirmed);
    beginIsland(1);turnBy(360000);Ring_Observe(g_millis,4);
    see(5,3);see(4,30);
    assert(!route.confirmed);
    puts("A three-poll fork followed by center can finish post-360 exit confirmation; pre-360 evidence and one-poll flicker cannot");

    Track_Halt(g_millis);
    assert(cmd_l==0 && cmd_r==0);
    snapshot.speedTest=1000; /* Shared route test setup changes only this field. */
    assert(!memcmp(&snapshot,TrackSettings_Get(),sizeof(snapshot)));
    puts("Immediate halt and all user tuning parameters remain intact");
    return 0;
}
#endif
