#include "turn_flash_host.h"

static void makeVersion1(void)
{
    ParameterRecordV1 *old=(ParameterRecordV1 *)(uintptr_t)pageAddresses[0];
    uint16_t values[10]={320,3,275,300,260,5,250,440,3000,60};
    memset(old,0xff,sizeof(*old));
    old->generation=65535;
    old->magic=PARAMETER_MAGIC;
    old->version=1;
    old->size=sizeof(values);
    memcpy(old->parameters,values,sizeof(values));
    old->crc=recordCrcBytes(old,offsetof(ParameterRecordV1,crc));
    old->valid=PARAMETER_VALID;
}
int main(void)
{
    unsigned failAt;
    TrackParameters baseline,changed;
    hostFreshFlash();
    makeVersion1();
    TrackSettings_Init();
    baseline=*TrackSettings_Get();
    assert(baseline.baseSpeed==320 && baseline.targetLaps==3 && baseline.speedTest==440);
    assert(baseline.cornerSpeed==275 && baseline.steerLimit==300 && baseline.kd100==250);
    assert(baseline.turnStrength==90);
    assert(TrackSettings_SaveAll(&baseline));
    assert(((ParameterRecord *)(uintptr_t)pageAddresses[latest()])->version==2);
    assert(((ParameterRecord *)(uintptr_t)pageAddresses[latest()])->generation==0);
    TrackSettings_Init();
    assert(!memcmp(&baseline,TrackSettings_Get(),sizeof(baseline)));
    puts("Version-1 NEW parameters migrate without loss; missing turn strength defaults to 90%, generation wraps correctly");

    for(failAt=0;failAt<=offsetof(ParameterRecord,valid)/2;++failAt) {
        hostFreshFlash(); makeVersion1(); TrackSettings_Init();
        changed=*TrackSettings_Get(); changed.turnStrength=200;
        hostWritesBeforeFailure=(int)failAt;
        assert(!TrackSettings_SaveAll(&changed));
        TrackSettings_Init();
        assert(!memcmp(&baseline,TrackSettings_Get(),sizeof(baseline)));
        hostWritesBeforeFailure=-1;
        assert(TrackSettings_SaveAll(&changed));
        TrackSettings_Init(); assert(TrackSettings_Get()->turnStrength==200);
    }
    puts("Every migration power-loss position preserves old settings and allows a successful retry");
    return 0;
}
