#define TURN_ROUTE_LIBRARY
#include "turn_test_new_routes.c"

static void configure(void)
{
    TrackParameters p;
    hostFreshFlash();
    setup(0);
    p=*TrackSettings_Get();
    p.baseSpeed=400;p.speedTest=500;p.cornerSpeed=300;p.steerLimit=235;
    p.kp100=230;p.ki100=0;p.kd100=200;
    assert(TrackSettings_SaveAll(&p));
    TrackProfile_Select(TRACK_PROFILE_SPEED_TEST);
    Track_Control_Reset(&hostState);
    Track_Control_UseSpeedProfile(0);
}

int main(void)
{
    unsigned t;
    int straightSum, shortFlashSum, cornerSum;
    setbuf(stdout,NULL);
    configure();
    Track_FollowLine(&hostState,1000,4);
    straightSum=hostState.SpeedLoop.LeftTarget+hostState.SpeedLoop.RightTarget;
    for(t=1003;t<=1006;t+=3) Track_FollowLine(&hostState,t,2);
    shortFlashSum=hostState.SpeedLoop.LeftTarget+hostState.SpeedLoop.RightTarget;
    assert(shortFlashSum<=2*(300*3/4));
    for(t=1009;t<=1012;t+=3) Track_FollowLine(&hostState,t,2);
    cornerSum=hostState.SpeedLoop.LeftTarget+hostState.SpeedLoop.RightTarget;
    assert(cornerSum<=2*(300*3/4));
    assert(hostState.SpeedLoop.LeftTarget>hostState.SpeedLoop.RightTarget);
    assert(cornerSum<straightSum);
    for(t=1015;t<=1042;t+=3) Track_FollowLine(&hostState,t,4);
    assert(hostState.SpeedLoop.LeftTarget+hostState.SpeedLoop.RightTarget==straightSum);
    printf("Straight=%d, brief inner flash=%d, sustained 00010 fold approach=%d, recovered center=%d/%d\n",
           straightSum,shortFlashSum,cornerSum,hostState.SpeedLoop.LeftTarget,
           hostState.SpeedLoop.RightTarget);
    Track_Halt(g_millis);assert(cmd_l==0&&cmd_r==0);
    puts("Speed-test inner-only steering and the X1.7 corner-speed cap remain unchanged");
    return 0;
}
