#define EXIT_TRANSITION_LIBRARY
#include "test_exit_transition.c"
#include "ChassisConfig.h"

int main(void)
{
    static const uint8_t splits[]={5,9,10,11,13,17,18,19,20,21,22,23,25,26,27,29};
    unsigned i,j; int side;
    setbuf(stdout,NULL);hostFreshFlash();
    assert(CHASSIS_DRIVEN_WHEELS==2 && CHASSIS_PASSIVE_CASTERS==2);
    assert(TrackSensors_Rate36(24,6)==144);
    assert(TrackSensors_Rate36(48,12)==144);
    assert(TrackSensors_Rate36(144,36)==144);
    assert(!TrackSensors_Rate36(0,12) && !TrackSensors_Rate36(-48,12));
    assert(!TrackSensors_Rate36(48,0) && !TrackSensors_Rate36(48,101));
    assert(TrackSensors_Rate36(2000,12)==480);
    for(side=-1;side<=1;side+=2) {
        for(i=0;i<sizeof(splits);++i) {
            uint8_t bits=splits[i];
            int branch=(bits==20 || bits==18 || bits==22 || bits==23)?1:
                       (bits==5 || bits==9 || bits==13 || bits==29)?-1:0;
            beginIsland(side);turnBy(side*359999);see(bits,45);
            assert(!route.confirmed && route.phase==ON_HEXAGON);
            beginIsland(side);turnBy(side*360000);Ring_Observe(g_millis,4);
            see(bits,30);
            assert(branch==side ? !route.confirmed : route.confirmed==-side);
            beginIsland(side);turnBy(side*360000);Ring_Observe(g_millis,4);
            route.lastStep=0;see(bits,60);assert(!route.confirmed);
            beginIsland(side);turnBy(side*360000);Ring_Observe(g_millis,4);
            see(bits,3);see(4,45);assert(!route.confirmed);
        }
        beginIsland(side);turnBy(side*360000);Ring_Observe(g_millis,4);
        see(side>0?26:11,9);see(4,21);assert(route.confirmed==-side);
    }
    puts("16 separated fork shapes x both directions: no pre-360/wrong-side/stationary/one-poll exit; displaced forks and post-360 center continuation pass");
    startCapture(1,0);route.travel=RING_CLEAR_SUM;route.lastStep=100;
    Track_Control_Observe(&hostState,g_millis,4);
    for(j=3;j<=48;j+=3) {
        g_millis+=3;
        assert(Track_SensorMask(g_millis,0)==4);
        /* Duplicate observations do not restart the true last-center clock. */
        assert(Track_SensorMask(g_millis,0)==4);
    }
    g_millis+=3;assert(Track_SensorMask(g_millis,0)==0);
    sensorMemory.neutral=0;assert(Track_SensorMask(g_millis,0)==0);
    Track_SensorMask(g_millis,8);assert(Track_SensorMask(g_millis+3,0)==0);
    route.phase=SELECT_EXIT;Track_SensorMask(g_millis,4);
    assert(Track_SensorMask(g_millis+3,0)==0);
    puts("Exit center hold is bounded to 48 ms of real center evidence; side loss and branch selection cannot fabricate a center stripe");
    Track_Halt(g_millis);assert(cmd_l==0 && cmd_r==0);
    return 0;
}
