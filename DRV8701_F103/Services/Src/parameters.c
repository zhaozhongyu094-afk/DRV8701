#include "parameters.h"
#include "app_config.h"
#include "vehicle_control.h"
#include "motor_control.h"
#include "wheel_calibration.h"
#include <string.h>

#define PAGE_A 0x0800F800UL
#define PAGE_B 0x0800FC00UL
#define RECORD_MAGIC 0x32565244UL /* DRV2, explicit little endian */
#define RECORD_VERSION 2U
#define RECORD_LENGTH 44U
#define COMMIT_TAG 0x5744U
static AppParameters_t s_active;
static uint32_t s_revision, s_sequence, s_current_page;
static uint8_t s_dirty, s_migrated;

static uint16_t Read16(const uint8_t *p) { return (uint16_t)(p[0] | ((uint16_t)p[1]<<8)); }
static uint32_t Read32(const uint8_t *p) { return (uint32_t)Read16(p) | ((uint32_t)Read16(p+2)<<16); }
static void Write16(uint8_t *p,uint16_t v) { p[0]=(uint8_t)v; p[1]=(uint8_t)(v>>8); }
static void Write32(uint8_t *p,uint32_t v) { Write16(p,(uint16_t)v); Write16(p+2,(uint16_t)(v>>16)); }
static uint8_t Newer(uint32_t a,uint32_t b) { uint32_t d=a-b; return d!=0U && d<0x80000000UL; }
static uint32_t Crc32(const uint8_t *data,unsigned count)
{
    uint32_t crc=0xFFFFFFFFUL;
    unsigned i;
    while (count--) {
        crc^=*data++;
        for(i=0;i<8;i++) crc=(crc>>1)^((crc&1U)?0xEDB88320UL:0U);
    }
    return ~crc;
}
void Parameters_Defaults(AppParameters_t *p)
{
    unsigned i;
    if(!p) return;
    memset(p,0,sizeof(*p));
    p->remote_limit=APP_VEHICLE_DEFAULT_LIMIT;
    p->wheel[0].motor_id=APP_VEHICLE_LEFT_MOTOR;
    p->wheel[1].motor_id=APP_VEHICLE_RIGHT_MOTOR;
    p->wheel[0].drive_polarity=APP_VEHICLE_LEFT_POLARITY;
    p->wheel[1].drive_polarity=APP_VEHICLE_RIGHT_POLARITY;
    for(i=0;i<2;i++) {
        p->wheel[i].encoder_id=(uint8_t)i;
        p->wheel[i].encoder_sign=1;
        /* Compiled defaults do not claim an observed encoder association. */
        p->wheel[i].cpr=0;
        p->wheel[i].encoder_verified=0;
    }
}
uint8_t Parameters_Validate(const AppParameters_t *p)
{
    unsigned i;
    if(!p || p->remote_limit>APP_MOTOR_MAX_DUTY_PERMILLE || p->wheel_verified>1U) return 0;
    if(p->wheel[0].motor_id==p->wheel[1].motor_id ||
       p->wheel[0].encoder_id==p->wheel[1].encoder_id) return 0;
    for(i=0;i<2;i++) {
        const WheelParameters_t *w=&p->wheel[i];
        if(w->motor_id>1U || w->encoder_id>1U ||
           (w->drive_polarity!=1 && w->drive_polarity!=-1) ||
           (w->encoder_sign!=1 && w->encoder_sign!=-1) || w->encoder_verified>1U ||
           (w->encoder_verified && !w->cpr)) return 0;
    }
    return 1;
}
static uint8_t DecodeRecord(uint32_t page,AppParameters_t *p,uint32_t *seq,uint32_t *revision)
{
    uint8_t r[RECORD_LENGTH];
    unsigned i;
    memcpy(r,(const void *)page,sizeof(r));
    if(Read32(r)!=RECORD_MAGIC || Read16(r+4)!=RECORD_VERSION ||
       Read16(r+6)!=RECORD_LENGTH || Read16(r+40)!=COMMIT_TAG ||
       Read32(r+36)!=Crc32(r,36) || r[19]!=0) return 0;
    memset(p,0,sizeof(*p));
    p->remote_limit=Read16(r+16); p->wheel_verified=r[18];
    for(i=0;i<2;i++) {
        const uint8_t *w=r+20+8*i;
        p->wheel[i].motor_id=w[0]; p->wheel[i].drive_polarity=(int8_t)w[1];
        p->wheel[i].encoder_id=w[2]; p->wheel[i].encoder_sign=(int8_t)w[3];
        p->wheel[i].cpr=Read16(w+4); p->wheel[i].encoder_verified=w[6];
        if(w[7]!=0) return 0;
    }
    *seq=Read32(r+8); *revision=Read32(r+12);
    return *revision!=0 && Parameters_Validate(p);
}
static uint16_t LegacyCrc(uint16_t seq,uint16_t setting)
{
    uint32_t bits=((uint32_t)seq<<16)|setting;
    uint16_t crc=0xFFFFU;
    unsigned i;
    for(i=0;i<32;i++) {
        uint32_t feedback=(bits>>31)^(crc>>15);
        crc=(uint16_t)(crc<<1); if(feedback) crc^=0x1021U; bits<<=1;
    }
    return crc;
}
static uint8_t LegacyRecord(uint32_t page,uint16_t *seq,uint8_t *mask)
{
    uint8_t r[8]; uint16_t setting;
    memcpy(r,(const void *)page,8);
    *seq=Read16(r); setting=Read16(r+2);
    if(Read16(r+6)!=COMMIT_TAG || setting<0xD170U || setting>0xD174U ||
       Read16(r+4)!=LegacyCrc(*seq,setting)) return 0;
    *mask=setting==0xD174U?Parameters_DefaultWheelMask():(uint8_t)(setting-0xD170U);
    return 1;
}
void Parameters_Init(void)
{
    AppParameters_t a,b;
    uint32_t sa=0,sb=0,ra=0,rb=0;
    uint16_t la=0,lb=0;
    uint8_t ma=0,mb=0,va,vb;
    s_current_page=0; s_sequence=0; s_revision=1; s_dirty=1; s_migrated=0;
    Parameters_Defaults(&s_active);
    va=DecodeRecord(PAGE_A,&a,&sa,&ra); vb=DecodeRecord(PAGE_B,&b,&sb,&rb);
    if(va || vb) {
        if(vb && (!va || Newer(sb,sa))) {
            s_active=b; s_sequence=sb; s_revision=rb; s_current_page=PAGE_B;
        } else {
            s_active=a; s_sequence=sa; s_revision=ra; s_current_page=PAGE_A;
        }
        s_dirty=0;
        return;
    }
    va=LegacyRecord(PAGE_A,&la,&ma); vb=LegacyRecord(PAGE_B,&lb,&mb);
    if(va || vb) {
        uint8_t mask;
        if(vb && (!va || ((uint16_t)(lb-la)!=0U && (uint16_t)(lb-la)<0x8000U))) {
            mask=mb; s_current_page=PAGE_B; s_sequence=lb;
        } else { mask=ma; s_current_page=PAGE_A; s_sequence=la; }
        s_active.wheel[0].drive_polarity=(mask&WHEEL_LEFT_REVERSED)?-1:1;
        s_active.wheel[1].drive_polarity=(mask&WHEEL_RIGHT_REVERSED)?-1:1;
        /* Legacy polarity is retained, but no wheel/encoder verification invented. */
        s_migrated=1;
    }
}
const AppParameters_t *Parameters_Get(void) { return &s_active; }
void Parameters_GetCopy(AppParameters_t *out)
{
    uint32_t irq;
    if(!out) return;
    irq=__get_PRIMASK(); __disable_irq(); *out=s_active; __set_PRIMASK(irq);
}
uint32_t Parameters_Revision(void) { return s_revision; }
uint8_t Parameters_Dirty(void) { return s_dirty; }
uint8_t Parameters_WasMigrated(void) { return s_migrated; }
static void BumpRevision(void) { if(++s_revision==0) ++s_revision; s_dirty=1; }
HAL_StatusTypeDef Parameters_Set(const AppParameters_t *p)
{
    uint32_t irq;
    if(!Parameters_Validate(p) || !VehicleControl_CanEditConfiguration() ||
       (p->wheel_verified && !WheelCalibration_CandidateAuthorized(p))) return HAL_ERROR;
    irq=__get_PRIMASK(); __disable_irq();
    if(!VehicleControl_CanEditConfiguration()) { __set_PRIMASK(irq); return HAL_ERROR; }
    s_active=*p; BumpRevision(); MotorControl_ResetSpeedWindow();
    __set_PRIMASK(irq);
    return HAL_OK;
}
HAL_StatusTypeDef Parameters_SetRemoteLimit(uint16_t permille)
{
    uint32_t irq;
    if(permille>APP_MOTOR_MAX_DUTY_PERMILLE) return HAL_ERROR;
    irq=__get_PRIMASK(); __disable_irq();
    /* The control service stops both wheels before raising or zeroing a cap.
     * Lowering a nonzero cap is applied immediately to live outputs. */
    if((permille>s_active.remote_limit || !permille) && !VehicleControl_CanEditConfiguration()) {
        __set_PRIMASK(irq); return HAL_ERROR;
    }
    if(s_active.remote_limit!=permille) { s_active.remote_limit=permille; BumpRevision(); MotorControl_ClampImmediate(permille); }
    __set_PRIMASK(irq); return HAL_OK;
}
HAL_StatusTypeDef Parameters_Save(void)
{
    uint8_t r[RECORD_LENGTH];
    AppParameters_t p,check;
    FLASH_EraseInitTypeDef erase={0};
    uint32_t page,error=0,seq,check_seq=0,check_rev=0;
    unsigned i;
    HAL_StatusTypeDef result;
    if(!VehicleControl_CanSave()) return HAL_ERROR;
    if(!s_dirty) return HAL_OK;
    Parameters_GetCopy(&p);
    if(!Parameters_Validate(&p)) return HAL_ERROR;
    page=s_current_page==PAGE_A?PAGE_B:PAGE_A;
    seq=s_sequence+1U;
    memset(r,0,sizeof(r));
    Write32(r,RECORD_MAGIC); Write16(r+4,RECORD_VERSION); Write16(r+6,RECORD_LENGTH);
    Write32(r+8,seq); Write32(r+12,s_revision); Write16(r+16,p.remote_limit); r[18]=p.wheel_verified;
    for(i=0;i<2;i++) {
        uint8_t *w=r+20+8*i;
        w[0]=p.wheel[i].motor_id; w[1]=(uint8_t)p.wheel[i].drive_polarity;
        w[2]=p.wheel[i].encoder_id; w[3]=(uint8_t)p.wheel[i].encoder_sign;
        Write16(w+4,p.wheel[i].cpr); w[6]=p.wheel[i].encoder_verified;
    }
    Write32(r+36,Crc32(r,36)); Write16(r+40,COMMIT_TAG); Write16(r+42,0xFFFFU);
    MotorControl_StopAllImmediate();
    if(HAL_FLASH_Unlock()!=HAL_OK) return HAL_ERROR;
    erase.TypeErase=FLASH_TYPEERASE_PAGES; erase.PageAddress=page; erase.NbPages=1;
    result=HAL_FLASHEx_Erase(&erase,&error);
    for(i=0;i<40 && result==HAL_OK;i+=2)
        result=HAL_FLASH_Program(FLASH_TYPEPROGRAM_HALFWORD,page+i,Read16(r+i));
    /* Verify data and CRC before commit; the preceding page is never erased. */
    if(result==HAL_OK && memcmp((const void *)page,r,40)!=0) result=HAL_ERROR;
    if(result==HAL_OK) {
        result=HAL_FLASH_Program(FLASH_TYPEPROGRAM_HALFWORD,page+40,COMMIT_TAG);
        /* HAL waits after writing the halfword. A late error can leave a
         * complete record that boot will use. Check all programmed bytes
         * before accepting it, then use the normal boot decoder below. */
        if(result!=HAL_OK && memcmp((const void *)page,r,42)==0) result=HAL_OK;
    }
    (void)HAL_FLASH_Lock();
    if(result!=HAL_OK || !DecodeRecord(page,&check,&check_seq,&check_rev) ||
       check_seq!=seq || check_rev!=s_revision) return HAL_ERROR;
    s_sequence=seq; s_current_page=page; s_dirty=0; s_migrated=0;
    return HAL_OK;
}
uint8_t Parameters_DefaultWheelMask(void)
{
    return (APP_VEHICLE_LEFT_POLARITY<0?WHEEL_LEFT_REVERSED:0U)|
           (APP_VEHICLE_RIGHT_POLARITY<0?WHEEL_RIGHT_REVERSED:0U);
}
uint8_t Parameters_WheelMask(void)
{
    return (s_active.wheel[0].drive_polarity<0?WHEEL_LEFT_REVERSED:0U)|
           (s_active.wheel[1].drive_polarity<0?WHEEL_RIGHT_REVERSED:0U);
}
