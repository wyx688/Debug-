#include "TrackSettings.h"
#include "stm32f10x_flash.h"
#include <stddef.h>
#include <string.h>

#define MAGIC       0x534CU
#define VERSION     9U
#define VALID       0xA55AU

/* 两个独立的 1 KB 页。自定义值与当前档位分开保存，所有档位共用圈数。 */
typedef struct {
    uint16_t level;
    TrackParameters user;
} Bank;
typedef struct {
    uint16_t generation, magic, version, size;
    Bank bank;
    uint32_t crc;
    uint16_t valid;
} Record;
typedef struct {
    uint16_t generation, magic, version, size;
    uint16_t old[8];
    uint32_t crc;
    uint16_t valid;
} LegacyRecord;

static const uint32_t pages[2] = {0x0800F800UL, 0x0800FC00UL};
static const TrackParameters presets[] = {
    STABLE_DEFAULTS, LINE_DEFAULTS, FAST_DEFAULTS
};
static const Bank factory = {SPEED_BOOST, CUSTOM_DEFAULTS};
static TrackParameters current;
static Bank saved;
static int active = -1;
static uint8_t loaded;

int TrackSettings_ValidCustom(const TrackParameters *p)
{
    return p->custom == 1U && p->laps <= 2U &&
        p->cruise >= CRUISE_MIN && p->cruise <= CRUISE_MAX &&
        p->bend >= BEND_MIN && p->bend <= BEND_MAX &&
        p->pwm >= DUTY_MIN && p->pwm <= DUTY_MAX &&
        p->turn >= TURN_MIN && p->turn <= TURN_MAX &&
        p->gain >= KP_MIN && p->gain <= KP_MAX && p->ki <= KI_MAX &&
        p->kd >= KD_MIN && p->kd <= KD_MAX &&
        p->ring == 165U && p->damping == 120U && p->delay == 4U && p->gap == STRAIGHT_GAP_MM;
}

unsigned TrackSettings_Profile(const TrackParameters *p)
{
    unsigned i;
    if (p->custom) return SPEED_CUSTOM;
    for (i = 0; i < SPEED_CUSTOM; ++i)
        if (p->cruise == presets[i].cruise) return i;
    return SPEED_COUNT;
}

static uint32_t checksum(const volatile void *data, unsigned length)
{
    const volatile uint8_t *p = (const volatile uint8_t *)data;
    uint32_t crc = 0xFFFFFFFFUL;
    unsigned j;
    while (length--) {
        crc ^= *p++;
        for (j = 0; j < 8; ++j)
            crc = (crc >> 1) ^ ((crc & 1U) ? 0xEDB88320UL : 0U);
    }
    return ~crc;
}
static const Record *page(int i) { return (const Record *)(uintptr_t)pages[i]; }

static int readPage(int i, Bank *dst)
{
    const Record *p = page(i);
    if (p->magic != MAGIC) return 0;
    if (p->version == VERSION && p->size == sizeof(Bank) && p->valid == VALID &&
        checksum(p, offsetof(Record, crc)) == p->crc && p->bank.level < SPEED_COUNT &&
        TrackSettings_ValidCustom(&p->bank.user)) {
        *dst = p->bank;
        return 1;
    }
    /* 保留上一版保存的固定档位和圈数。仅在用户下一次确认保存时迁移。 */
    if (p->version == 8U) {
        const LegacyRecord *q = (const LegacyRecord *)p;
        unsigned k;
        if (q->size != sizeof(q->old) || q->valid != VALID || q->old[7] > 2U ||
            checksum(q, offsetof(LegacyRecord, crc)) != q->crc) return 0;
        /* v8 的前三档记录的是当时的真实数值，比较旧表后再映射到新档位。 */
        static const uint16_t old[][7] = {
            {380,155,140,100,120,4,STRAIGHT_GAP_MM},
            {560,225,165,100,120,4,STRAIGHT_GAP_MM},
            {600,225,165,100,120,4,STRAIGHT_GAP_MM}
        };
        for (k=0; k<SPEED_CUSTOM; ++k)
            if (!memcmp(q->old, old[k], sizeof(old[k]))) {
                *dst = factory;
                dst->level = (uint16_t)k;
                dst->user.laps = q->old[7];
                return 1;
            }
    }
    return 0;
}
static void selectBank(const Bank *p, int i)
{
    active = i;
    saved = *p;
    current = p->level == SPEED_CUSTOM ? p->user : presets[p->level];
    current.laps = p->user.laps;
    loaded = 1U;
}

void TrackSettings_Init(void)
{
    Bank a,b;
    int first=readPage(0,&a), second=readPage(1,&b);
    uint16_t diff = (uint16_t)(page(1)->generation - page(0)->generation);
    if (second && (!first || (diff && diff < 0x8000U))) selectBank(&b,1);
    else if (first) selectBank(&a,0);
    else selectBank(&factory,-1);
}

const TrackParameters *TrackSettings_Auto(void)
{
    if (!loaded) TrackSettings_Init();
    return &current;
}
const TrackParameters *TrackSettings_Get(void)
{
    /* 遥控程序沿用原来的稳行 380，其他档仍由手控自身的 420 上限约束。 */
    static const TrackParameters slow = {380,155,140,100,120,4,STRAIGHT_GAP_MM,1,0,0,100,100,82};
    const TrackParameters *activeTune = TrackSettings_Auto();
    return saved.level == SPEED_STEADY ? &slow : activeTune;
}
const TrackParameters *TrackSettings_Custom(void)
{
    if (!loaded) TrackSettings_Init();
    return &saved.user;
}
int TrackSettings_Apply(TrackParameters *p,unsigned level)
{
    uint16_t laps;
    if (!p || level>=SPEED_COUNT) return 0;
    laps=p->laps;
    *p = level == SPEED_CUSTOM ? *TrackSettings_Custom() : presets[level];
    p->laps=laps;
    return 1;
}

/* 只在停车菜单内调用。写另一页，校验内容，最后才写入有效标志。 */
static int commit(const Bank *next)
{
    Record record;
    Bank verify;
    unsigned i;
    uint32_t addr;
    int dest;
    FLASH_Status status;
    if (!TrackSettings_ValidCustom(&next->user) || next->level>=SPEED_COUNT) return 0;
    if (active>=0 && page(active)->version==VERSION && !memcmp(&saved,next,sizeof(Bank))) return 1;
    dest = active == 0 ? 1 : 0;
    addr=pages[dest];
    memset(&record,0xFF,sizeof(record));
    record.generation = active<0 ? 0U : (uint16_t)(page(active)->generation+1U);
    record.magic=MAGIC;
    record.version=VERSION;
    record.size=sizeof(Bank);
    record.bank=*next;
    record.crc=checksum(&record,offsetof(Record,crc));
    FLASH_Unlock();
    FLASH_ClearFlag(FLASH_FLAG_EOP | FLASH_FLAG_PGERR | FLASH_FLAG_WRPRTERR);
    status=FLASH_ErasePage(addr);
    for (i=0; status==FLASH_COMPLETE && i<offsetof(Record,valid); i+=2) {
        uint16_t word;
        memcpy(&word,(const uint8_t *)&record+i,sizeof(word));
        status=FLASH_ProgramHalfWord(addr+i,word);
    }
    if (status==FLASH_COMPLETE && !memcmp(page(dest),&record,offsetof(Record,valid)))
        status=FLASH_ProgramHalfWord(addr+offsetof(Record,valid),VALID);
    FLASH_Lock();
    if (status!=FLASH_COMPLETE || !readPage(dest,&verify) ||
        page(dest)->generation!=record.generation || memcmp(&verify,next,sizeof(Bank))) return 0;
    selectBank(&verify,dest);
    return 1;
}

int TrackSettings_SaveAll(const TrackParameters *p)
{
    Bank next;
    if (!p || p->laps>2U) return 0;
    if (!loaded) TrackSettings_Init();
    next=saved;
    next.level=(uint16_t)TrackSettings_Profile(p);
    if (next.level==SPEED_CUSTOM) next.user=*p;
    else {
        TrackParameters expected=*p;
        if (!TrackSettings_Apply(&expected,next.level) || memcmp(p,&expected,sizeof(expected))) return 0;
    }
    next.user.laps=p->laps;
    return commit(&next);
}
int TrackSettings_Reset(void)
{
    if (!loaded) TrackSettings_Init();
    return commit(&factory);
}
