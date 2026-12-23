#include "turn_flash_host.h"
#include <stdarg.h>
#include "../../Hardware/menu.c"

static uint8_t keyQueue[256];
static unsigned keyCount, keyPosition, remoteCalls;
static char displayedValue[32];
static unsigned renderedFrames;
static unsigned testOnlyHints;
uint8_t Key_GetNum(void)
{
    assert(keyPosition < keyCount);
    return keyQueue[keyPosition++];
}
static void queue(const uint8_t *keys, unsigned count)
{
    memcpy(keyQueue, keys, count);
    keyCount = count;
    keyPosition = 0;
}
static void rectangle(int16_t x, int16_t y, uint8_t width, uint8_t height)
{
    assert(x >= 0 && y >= 0 && x + width <= 128 && y + height <= 64);
}
void OLED_Clear(void) { }
void OLED_ClearArea(int16_t x, int16_t y, uint8_t width, uint8_t height) { rectangle(x, y, width, height); }
void OLED_ReverseArea(int16_t x, int16_t y, uint8_t width, uint8_t height) { rectangle(x, y, width, height); }
void OLED_Update(void) { ++renderedFrames; }
void OLED_UpdateArea(int16_t x, int16_t y, uint8_t width, uint8_t height) { rectangle(x, y, width, height); }
void OLED_ShowChar(int16_t x, int16_t y, char value, uint8_t size)
{
    (void)value;
    rectangle(x, y, size, 16);
}
void OLED_ShowString(int16_t x, int16_t y, char *value, uint8_t size)
{
    if(x==0 && y==32 && !strcmp(value,"1- 2+ TEST ONLY")) ++testOnlyHints;
    rectangle(x, y, (uint8_t)(strlen(value) * size), 16);
}
void OLED_Printf(int16_t x, int16_t y, uint8_t size, char *format, ...)
{
    char value[64];
    va_list args;
    va_start(args, format);
    vsnprintf(value, sizeof(value), format, args);
    va_end(args);
    OLED_ShowString(x, y, value, size);
    if (x == 80 && y == 0) strcpy(displayedValue, value);
}
void CarMenu_Remote(void) { ++remoteCalls; }

int main(void)
{
    const uint8_t saveKeys[] = {2, 3, 4};
    const uint8_t cancelKeys[] = {2, 4};
    const uint8_t backKey[] = {4};
    const uint8_t otherKeys[] = {2, 2, 2, 2, 3, 4, 4};
    const uint8_t remoteKeys[] = {2, 2, 2, 2, 2, 3, 4};
    const uint8_t wrapKeys[] = {1, 3, 4};
    TrackParameters saved;
    unsigned id, i;
    hostFreshFlash();
    for (id = 0; id < TRACK_PARAM_COUNT; ++id) {
        unsigned hintsBefore=testOnlyHints;
        uint16_t oldValue = TrackSettings_Read(TrackSettings_Get(), (TrackSettingId)id);
        uint16_t step = TrackSettings_Spec((TrackSettingId)id)->step;
        queue(saveKeys, sizeof(saveKeys));
        editParameter("VALUE", (TrackSettingId)id, "UNIT");
        assert(TrackSettings_Read(TrackSettings_Get(), (TrackSettingId)id) == oldValue + step);
        TrackSettings_Init();
        queue(backKey, sizeof(backKey));
        editParameter("VALUE", (TrackSettingId)id, "UNIT");
        assert(keyPosition == keyCount);
        assert(strlen(displayedValue) > 0);
        assert(id==TRACK_PARAM_TARGET_LAPS ? testOnlyHints==hintsBefore : testOnlyHints>hintsBefore);
    }
    puts("Button edit/save/reboot/display exercised for all eleven parameters");

    saved = *TrackSettings_Get();
    queue(cancelKeys, sizeof(cancelKeys));
    editParameter("VALUE", TRACK_PARAM_BASE_SPEED, "PWM");
    assert(!memcmp(&saved, TrackSettings_Get(), sizeof(saved)));
    hostWritesBeforeFailure = 0;
    queue(saveKeys, sizeof(saveKeys));
    editParameter("VALUE", TRACK_PARAM_BASE_SPEED, "PWM");
    TrackSettings_Init();
    assert(!memcmp(&saved, TrackSettings_Get(), sizeof(saved)));
    hostWritesBeforeFailure = -1;
    puts("Back discards unsaved edits; failed save preserves running and reboot values");

    for (i = 0; i < 100; ++i) keyQueue[i] = 2;
    keyQueue[100] = 3;
    keyQueue[101] = 4;
    keyCount = 102; keyPosition = 0;
    editParameter("VALUE", TRACK_PARAM_BASE_SPEED, "PWM");
    assert(TrackSettings_Get()->baseSpeed == 500);
    for (i = 0; i < 100; ++i) keyQueue[i] = 1;
    keyQueue[100] = 3; keyQueue[101] = 4;
    keyPosition = 0;
    editParameter("VALUE", TRACK_PARAM_BASE_SPEED, "PWM");
    assert(TrackSettings_Get()->baseSpeed == 120);
    puts("Repeated button events stop at parameter bounds");

    queue(otherKeys, sizeof(otherKeys));
    menu2_func();
    assert(keyPosition == keyCount);
    queue(remoteKeys, sizeof(remoteKeys));
    menu2_func();
    assert(remoteCalls == 1);
    queue(wrapKeys, sizeof(wrapKeys));
    menu2_func();
    assert(remoteCalls == 2);
    printf("Six-item extension menu scrolls/wraps and reaches remote; %u OLED frames stayed in bounds\n", renderedFrames);
    saved=*TrackSettings_Get();
    queue(backKey,sizeof(backKey));
    recommendedSettings();
    TrackSettings_Init();
    assert(!memcmp(&saved,TrackSettings_Get(),sizeof(saved)));
    queue((const uint8_t[]){3,4},2);
    recommendedSettings();
    TrackSettings_Init();
    saved=*TrackSettings_Get();
    assert(saved.baseSpeed==320 && saved.speedTest==540 && saved.cornerSpeed==240);
    assert(saved.steerLimit==265 && saved.turnStrength==90);
    assert(saved.kp100==250 && saved.ki100==0 && saved.kd100==200 && saved.boostConfirmMs==48);
    assert(TrackSettings_Get()->targetLaps==2 && TrackSettings_Get()->lostLineMs==2300);
    puts("Recommended menu saves the user's snapshot; cancel preserves custom values, lap count and lost-line timeout survive");
    return 0;
}
