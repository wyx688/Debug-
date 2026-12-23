#define TURN_ROUTE_LIBRARY
#include "turn_test_new_routes.c"

static void sampleAt(uint32_t time, int32_t angleMd, uint8_t valid, uint8_t continuity)
{
    g_millis=time;
    hostSample.at=time;
    hostSample.angleMilliDegrees=angleMd;
    hostSample.valid=valid;
    hostSample.continuity=continuity;
    Track_Control_SetImu(hostSample);
}

static void freshEntry(int side, int mapped)
{
    setup(0);
    g_millis=1000;
    run.distance=3000;
    bar.mapSide=mapped ? side : 0;
    bar.exits=1;
    bar.firstExit=0;
    route.leftSign=route.rightSign=1;
    route.armed=1;
    route.entryRunup=1800;
    route.lastStep=100;
    route.observed=g_millis;
    sampleAt(g_millis,170000,1,1);
}

static void see(uint8_t bits, unsigned duration)
{
    unsigned i;
    for(i=0;i<duration;i+=3) {
        sampleAt(g_millis+3,hostSample.angleMilliDegrees,1,hostSample.continuity);
        Ring_Observe(g_millis,bits);
    }
}

static void beginIsland(int side)
{
    freshEntry(side,1);
    see(side>0 ? 20 : 5,30);
    assert(route.confirmed==side);
    assert(Track_RunJunction(&hostState,g_millis,side>0 ? 20 : 5));
    assert(route.phase==SELECT_ENTRY && ringTurn.active && ringTurn.side==side);
    assert(ringTurn.milliDegrees==0);
    /* Place the already-entered state on the polygon to isolate yaw/exit decisions. */
    route.phase=ON_HEXAGON;
    route.armed=0;
    route.leg=0;
    route.ringTravel=1200;
    route.started=route.lastPulse=g_millis;
    route.lastStep=100;
    memset(&hostState.Encoder,0,sizeof(hostState.Encoder));
}

static void turnBy(int32_t signedMd)
{
    while(signedMd) {
        int32_t step=signedMd>10000 ? 10000 : signedMd < -10000 ? -10000 : signedMd;
        sampleAt(g_millis+12,hostSample.angleMilliDegrees+step,1,hostSample.continuity);
        signedMd-=step;
    }
}

static void testEntries(void)
{
    int side;
    for(side=-1;side<=1;side+=2) {
        uint8_t split=side>0 ? 20 : 5;
        freshEntry(side,1);
        see(split,3); see(4,60);
        assert(!route.confirmed && !ringTurn.active);
        freshEntry(side,1);
        see(side>0 ? 5 : 20,60);
        assert(!route.confirmed);
        freshEntry(side,1);
        see(side>0 ? 28 : 7,60);
        assert(!route.confirmed);
        freshEntry(side,0);
        see(side>0 ? 30 : 15,90); see(4,9);
        assert(!route.confirmed);
        freshEntry(side,1);
        see(31,30); see(split,30);
        assert(!route.confirmed);
        freshEntry(side,1);
        route.lastStep=0;
        see(split,90);
        assert(!route.confirmed);
        freshEntry(side,1);
        see(split,30);
        assert(route.confirmed==side);
        imuSample.valid=0;
        Track_RunJunction(&hostState,g_millis,split);
        assert(route.phase==FIND_ENTRY && !ringTurn.active);
        freshEntry(side,1);
        see(side>0 ? 28 : 7,36); see(4,3);
        assert(route.confirmed==side && route.startOffset==240);
        freshEntry(side,1);
        see(side>0 ? 30 : 15,63);
        assert(route.confirmed==side);
        beginIsland(side);
    }
    puts("Entry: left/right sustained forks and mapped widening accepted; flicker, wrong side, elbows, crossbars, stationary and stale-IMU cases rejected");
}

static void testYawAndExit(int side)
{
    uint8_t exitBits=side>0 ? 5 : 20;
    beginIsland(side);
    turnBy(side*30000);
    turnBy(-side*10000);
    assert(ringTurn.milliDegrees==20000);
    turnBy(side*339999);
    assert(ringTurn.milliDegrees==359999 && !ringTurn.complete);
    see(exitBits,30);
    assert(route.phase==ON_HEXAGON && !route.confirmed && !route.exitSplitSeen);
    route.corners=6; route.ringYaw=4000; route.leg=2000;
    route.lastPulse=g_millis;
    Track_RunJunction(&hostState,g_millis,4);
    assert(route.phase==ON_HEXAGON && !Ring_CanExit(g_millis));
    turnBy(side);
    assert(ringTurn.milliDegrees==360000 && ringTurn.complete);
    route.lastStep=100;
    Ring_Observe(g_millis,4);
    assert(route.phase==FIND_EXIT && !route.confirmed);
    see(4,30);
    assert(route.phase==FIND_EXIT && !route.confirmed);
    see(side>0 ? 7 : 28,30);
    assert(!route.confirmed); /* Contiguous corner stripe alone is not an exit. */
    see(side>0 ? 20 : 5,30);
    assert(!route.confirmed); /* Island-side branch is the wrong exit side. */
    see(4,30);
    see(exitBits,3); see(4,120);
    assert(!route.confirmed);
    see(exitBits,30);
    assert(route.confirmed==-side);
    route.lastPulse=g_millis;
    Track_RunJunction(&hostState,g_millis,exitBits);
    assert(route.phase==SELECT_EXIT);
    /* A stable sensor capture now hands over independently of absolute yaw. */
    route.travel=1000;
    route.yaw=route.exitHeadingYaw;
    Track_RunJunction(&hostState,g_millis,4);
    assert(route.phase==REJOIN_EXIT);
    route.lastStep=100;
    {
        unsigned j;
        for(j=0;j<54;j+=3) {
            sampleAt(g_millis+3,hostSample.angleMilliDegrees,1,1);
            Track_Control_Observe(&hostState,g_millis,4);
        }
    }
    assert(route.phase==ON_OUTER_LINE && !ringTurn.active);
    route.side=side;
    Ring_BeginTurn(g_millis);
    assert(!route.exitSplitSeen && !route.exitSplitAt);
    assert(ringTurn.milliDegrees==0 && !ringTurn.complete);
    printf("Direction %d: 359.999 rejects exit; 360.000 arms search; sustained separated outer branch selects exit; rejoin and second-island reset passed\n",side);
}

static void testImuContinuity(void)
{
    int32_t total;
    beginIsland(1);
    turnBy(10000);
    total=ringTurn.milliDegrees;
    sampleAt(g_millis,hostSample.angleMilliDegrees,1,1);
    assert(ringTurn.milliDegrees==total);
    sampleAt(g_millis+12,0,0,1);
    sampleAt(g_millis+12,1000000,1,1);
    assert(ringTurn.milliDegrees==total);
    sampleAt(g_millis+12,0,1,2);
    assert(ringTurn.milliDegrees==total);
    sampleAt(g_millis+50,10000,1,2);
    assert(ringTurn.milliDegrees==total);
    sampleAt(g_millis+12,1000000,1,2);
    assert(ringTurn.milliDegrees==total);
    sampleAt(g_millis+12,1010000,1,2);
    assert(ringTurn.milliDegrees==total+10000);
    beginIsland(1);
    turnBy(360000);
    Ring_Observe(g_millis,4);
    assert(Ring_CanExit(g_millis));
    g_millis+=37;
    assert(!Ring_CanExit(g_millis));
    Ring_Observe(g_millis,5);
    assert(!route.confirmed);
    sampleAt(g_millis,hostSample.angleMilliDegrees,1,1);
    see(5,30);
    route.lastPulse=g_millis;
    Track_RunJunction(&hostState,g_millis,5);
    assert(route.phase==SELECT_EXIT);
    g_millis+=37;
    Track_RunJunction(&hostState,g_millis,5);
    assert(route.phase==SELECT_EXIT && ringTurn.complete);
    puts("Yaw: duplicate/invalid/discontinuous/stale/jump data cannot add angle; stale gyro cannot authorize exit, an already-selected exit retains sensor/encoder fallback");
}

static void testBypasses(void)
{
    beginIsland(1);
    route.phase=FIND_EXIT;
    see(5,30);
    assert(!route.confirmed);
    route.lastPulse=g_millis;
    Ring_Timeout(&hostState,5,g_millis,50);
    assert(route.phase==JUNCTION_LOST && cmd_l==0 && cmd_r==0);
    beginIsland(1);
    route.phase=SELECT_EXIT;
    Ring_RejoinExit(&hostState,4,50);
    assert(route.phase==JUNCTION_LOST);
    beginIsland(1);
    /* A stale map location must not reinterpret an island corner as a mapped gap. */
    bar.mapSide=-1; bar.exits=2; bar.scale=1; bar.lastExit=0;
    run.distance=250;
    route.corners=5;
    assert(Track_AtMappedGap()<0);
    Track_Control_Observe(&hostState,g_millis,0);
    assert(route.phase==ON_HEXAGON && ringTurn.active && !gap.mapped);
    Track_Control_Reset(&hostState);
    assert(!ringTurn.active && !ringTurn.complete && !route.exitSplitSeen);
    puts("Timeout, forced rejoin, map blank, corner count and full reset cannot bypass yaw gate");
}

#ifndef RING_GATE_LIBRARY
int main(void)
{
    setbuf(stdout,NULL);
    hostFreshFlash();
    testEntries();
    testYawAndExit(1);
    testYawAndExit(-1);
    testImuContinuity();
    testBypasses();
    puts("All hexagon entry / 360-degree yaw-gated exit tests passed");
    return 0;
}
#endif
