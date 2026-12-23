#define TURN_ROUTE_LIBRARY
#include "turn_test_new_routes.c"


typedef struct {
    int16_t left, right, targetLeft, targetRight;
    int16_t encoderLeft, encoderRight;
    uint8_t state, route, onMain;
} Frame;
static Frame referenceTrace[36][2400];

static TrackParameters extremeSettings(void)
{
    TrackParameters p={500,9,400,400,600,100,800,1000,5000,120,250};
    return p;
}

static uint8_t pattern(unsigned t, unsigned scene)
{
    if(t<700) return 4;
    if(scene<32) return t<1150 ? (uint8_t)scene : t<1270 ? 0 : 4;
    if(t<850) return scene==32 ? 20 : scene==33 ? 5 : scene==34 ? 31 : 28;
    if(t<1000) return scene==35 ? 24 : 4;
    if(t<1100) return scene==35 ? 0 : 4;
    if(t<1400) return scene==35 ? 8 : 4;
    return 4;
}

static void compareTrace(unsigned scene, int reference)
{
    unsigned t;Car_ControlState_t st={0};
    TrackProfile_Select(TRACK_PROFILE_STABLE);
    g_millis=0;
    wheel_l=wheel_r=cmd_l=cmd_r=cnt_l=cnt_r=cnt_emit_l=cnt_emit_r=0;
    angle=0;memset(&hostSample,0,sizeof(hostSample));
    Track_Ready();
    if(reference) {
        Track_Control_SetImu(hostSample);
        Track_Control_UseSpeedProfile(0);
        Track_Control_Reset(&st);
    } else {
        Track_Control_SetImu(hostSample);
        Track_Control_UseSpeedProfile(1000); /* Must never enable stable-mode boost. */
        Track_Control_Reset(&st);
    }
    Track_BeginRun(0,4,3);
    run.distance=1500;bar.mapSide=0;
    assert(!motion.active && run.target==3);
    for(t=0;t<2400;++t) {
        Frame frame={0};
        uint8_t bits=pattern(t,scene);
        physics_step(0.001);++g_millis;
        angle+=(wheel_r-wheel_l)*57.2957795/145.0*0.001;
        if(g_millis%12U==0) {
            hostSample.at=g_millis;hostSample.valid=hostSample.continuity=1;
            hostSample.angleMilliDegrees=(int32_t)(angle*1000);
            hostSample.yawMilliDegreesPerSec=(int32_t)((wheel_r-wheel_l)*57295.7795/145.0);
            if(reference) Track_Control_SetImu(hostSample); else Track_Control_SetImu(hostSample);
        }
        if(g_millis%3U==0) {
            if(reference) Track_Control_Observe(&st,g_millis,bits);
            else Track_Control_Observe(&st,g_millis,bits);
        }
        if(g_millis%36U==0) {
            int left,right;Track_RouteStatus_t status;
            if(reference) Track_Control_RunMask(&st,g_millis,bits);
            else Track_Control_RunMask(&st,g_millis,bits);
            if(reference) Track_Control_ForwardDeltas(&st.Encoder,&left,&right);
            else Track_Control_ForwardDeltas(&st.Encoder,&left,&right);
            status=reference ? Track_Control_RouteStatus() : Track_Control_RouteStatus();
            updatePosition(left,right);lineProgress(status,left,right);
        }
        frame.left=(int16_t)cmd_l;frame.right=(int16_t)cmd_r;
        frame.targetLeft=st.SpeedLoop.LeftTarget;frame.targetRight=st.SpeedLoop.RightTarget;
        frame.encoderLeft=st.Encoder.LeftDelta;frame.encoderRight=st.Encoder.RightDelta;
        frame.state=st.TrackState;
        frame.route=reference ? Track_Control_RouteStatus() : Track_Control_RouteStatus();
        frame.onMain=reference ? Track_Control_OnMainLine() : Track_Control_OnMainLine();
        if(reference) referenceTrace[scene][t]=frame;
        else {
            if(memcmp(&frame,&referenceTrace[scene][t],sizeof(frame)))
                printf("Mismatch scene=%u t=%u PWM=%d/%d reference=%d/%d state=%u/%u route=%u/%u\n",
                       scene,t,frame.left,frame.right,referenceTrace[scene][t].left,referenceTrace[scene][t].right,
                       frame.state,referenceTrace[scene][t].state,frame.route,referenceTrace[scene][t].route);
            assert(!memcmp(&frame,&referenceTrace[scene][t],sizeof(frame)));
            /* Even polling the new fast loop must not overwrite direct classic PWM. */
            MotionControl_Poll(g_millis);
            assert(cmd_l==frame.left && cmd_r==frame.right && !motion.active);
        }
    }
}

static void modesAndParameters(void)
{
    unsigned i;TrackParameters p=extremeSettings();
    assert(TrackSettings_SaveAll(&p));TrackSettings_Init();
    setup(1);
    assert(TrackProfile_Current()==TRACK_PROFILE_SPEED_TEST);
    assert(controlSettings.baseSpeed==500 && controlSettings.cornerSpeed==400);
    assert(controlSettings.kp100==600 && motion.turnStrength==2.5f);
    for(i=0;i<1000;++i)tick(4,1);
    assert(motion.active && MotionControl_GetState().targetSpeedMmPerSec>400);
    Track_Halt(g_millis);assert(cmd_l==0 && cmd_r==0);

    TrackProfile_Select(TRACK_PROFILE_STABLE);
    Track_Control_Reset(&hostState);
    Track_BeginRun(g_millis,4,(uint8_t)TrackSettings_Get()->targetLaps);
    assert(run.target==9 && !motion.active);
    assert(run.parameters.baseSpeed==280 && run.parameters.kp100==230);
    assert(run.parameters.cornerSpeed==235 && run.parameters.steerLimit==235);
    assert(run.parameters.ki100==0 && run.parameters.kd100==200 && run.parameters.lostLineMs==2200);
    assert(!memcmp(TrackProfile_Parameters(),TrackProfile_StableParameters(),sizeof(p)));
    for(i=0;i<200;++i)tick(4,1);
    assert(cmd_l>0 && cmd_r>0 && cmd_l<250 && cmd_r<250 && !motion.active);
    Track_Halt(g_millis);assert(cmd_l==0 && cmd_r==0);

    TrackProfile_Select(TRACK_PROFILE_RANDOM);
    Track_Start(g_millis,4,9,TrackProfile_Parameters()->baseSpeed);
    assert(run.target==9 && run.speed==280 && run.parameters.kp100==230);
    assert(motion.active && motion.turnStrength==1.0f);
    Track_Halt(g_millis);assert(cmd_l==0 && cmd_r==0);

    TrackProfile_Select(TRACK_PROFILE_SPEED_TEST);
    Track_Control_UseSpeedProfile(p.speedTest);
    Track_Control_Reset(&hostState);Track_BeginRun(g_millis,4,9);
    assert(controlSettings.baseSpeed==p.baseSpeed && controlSettings.kp100==p.kp100);
    assert(run.parameters.turnStrength==250 && motion.turnStrength==2.5f);
    assert(!memcmp(&p,TrackSettings_Get(),sizeof(p)));
    Track_Halt(g_millis);assert(cmd_l==0 && cmd_r==0);
    puts("Saved extremes affect only SPEED TEST; fixed laps and random retain OLD4.2 defaults, target laps stay shared, all mode transitions halt");
}

int main(void)
{
    unsigned scene;TrackParameters p;
    setbuf(stdout,NULL);hostFreshFlash();
    for(scene=0;scene<36;++scene) { compareTrace(scene,1); }
    puts("36 fixed-lap sensor scenarios captured with four-side guidance");
    p=extremeSettings();assert(TrackSettings_SaveAll(&p));
    for(scene=0;scene<36;++scene) { compareTrace(scene,0); }
    puts("Fixed-lap runs independently of maximum speed-test tuning");
    modesAndParameters();
    return 0;
}
