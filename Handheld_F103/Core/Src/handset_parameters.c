#include "handset_parameters.h"
#include "main.h"
#include "car_telemetry.h"
#include <string.h>
#define HP_PAGE0 0x0800F800UL
#define HP_PAGE1 0x0800FC00UL
#define HP_SIZE 48U
#define HP_COMMIT 0xA55AU
#define HP_COMMIT_OFFSET (HP_SIZE-2U)
static StickConfig s_active;
static uint32_t s_address,s_sequence;
static uint8_t s_dirty;
static void Encode(uint8_t *b,const StickConfig *p,uint32_t seq)
{
    uint8_t i;memset(b,0,HP_SIZE);Cp_Put32(b,0x32505348UL);Cp_Put16(b+4,2);Cp_Put16(b+6,HP_SIZE);Cp_Put32(b+8,seq);
    for(i=0;i<2;i++) {Cp_Put16(b+12+i*8,p->min[i]);Cp_Put16(b+14+i*8,p->center[i]);Cp_Put16(b+16+i*8,p->max[i]);Cp_Put16(b+18+i*8,p->deadband[i]);}
    b[28]=p->throttle_axis;b[29]=p->steer_axis;b[30]=(uint8_t)p->throttle_sign;b[31]=(uint8_t)p->steer_sign;b[32]=p->response;b[33]=p->cal_valid;
    b[34]=p->steer_gain_percent;
    Cp_Put32(b+40,Cp_Crc32(b,40));Cp_Put16(b+HP_COMMIT_OFFSET,HP_COMMIT);
}
static uint8_t Decode(const uint8_t *b,StickConfig *p,uint32_t *seq)
{
    uint8_t i;
    /* The reserved halfword after the CRC is zero in every HSP2 record. */
    if(Cp_Get32(b)!=0x32505348UL || Cp_Get16(b+4)!=2 || Cp_Get16(b+6)!=HP_SIZE ||
       Cp_Get16(b+44)!=0 || Cp_Get16(b+HP_COMMIT_OFFSET)!=HP_COMMIT ||
       Cp_Get32(b+40)!=Cp_Crc32(b,40)) return 0;
    memset(p,0,sizeof(*p));
    for(i=0;i<2;i++) {p->min[i]=Cp_Get16(b+12+i*8);p->center[i]=Cp_Get16(b+14+i*8);p->max[i]=Cp_Get16(b+16+i*8);p->deadband[i]=Cp_Get16(b+18+i*8);}
    p->throttle_axis=b[28];p->steer_axis=b[29];p->throttle_sign=(int8_t)b[30];p->steer_sign=(int8_t)b[31];p->response=b[32];p->cal_valid=b[33];
    /* Older HSP2 records wrote zero into this CRC-protected reserved byte. */
    p->steer_gain_percent=b[34]?b[34]:HANDSET_DEFAULT_STEER_GAIN;
    *seq=Cp_Get32(b+8);return HandsetParameters_Validate(p);
}
void HandsetParameters_Init(void)
{
    StickConfig a,b;uint32_t qa=0,qb=0;uint8_t va,vb;
    va=Decode((const uint8_t *)HP_PAGE0,&a,&qa);vb=Decode((const uint8_t *)HP_PAGE1,&b,&qb);
    s_address=s_sequence=0;s_dirty=0;
    if(vb && (!va || Cp_SeqNewer(qb,qa))) {s_active=b;s_address=HP_PAGE1;s_sequence=qb;}
    else if(va) {s_active=a;s_address=HP_PAGE0;s_sequence=qa;}
    else {HandsetParameters_Defaults(&s_active);s_dirty=1;}
}
const StickConfig *HandsetParameters_Get(void) {return &s_active;}
uint8_t HandsetParameters_Dirty(void) {return s_dirty;}
uint8_t HandsetParameters_Apply(const StickConfig *p)
{if(!HandsetParameters_Validate(p)) return 0;s_active=*p;s_dirty=1;return 1;}
uint8_t HandsetParameters_Save(void)
{
    uint8_t b[HP_SIZE];uint32_t target,err,seq;uint16_t i;StickConfig check;FLASH_EraseInitTypeDef erase;
    if(!HandsetParameters_Validate(&s_active)) return 0;
    if(!s_dirty) return 1;
    target=s_address==HP_PAGE0?HP_PAGE1:HP_PAGE0;Encode(b,&s_active,s_sequence+1U);
    memset(&erase,0,sizeof(erase));erase.TypeErase=FLASH_TYPEERASE_PAGES;erase.PageAddress=target;erase.NbPages=1;
    if(HAL_FLASH_Unlock()!=HAL_OK) return 0;
    if(HAL_FLASHEx_Erase(&erase,&err)!=HAL_OK ||
       Cp_Get16((const uint8_t *)target+HP_COMMIT_OFFSET)!=0xFFFFU) {
        HAL_FLASH_Lock();return 0;
    }
    for(i=0;i<HP_COMMIT_OFFSET;i+=2) {
        if(HAL_FLASH_Program(FLASH_TYPEPROGRAM_HALFWORD,target+i,Cp_Get16(b+i))!=HAL_OK) {
            HAL_FLASH_Lock();return 0;
        }
    }
    /* Never publish a record with a short or silently corrupted body. */
    if(memcmp((const void *)target,b,HP_COMMIT_OFFSET)) {HAL_FLASH_Lock();return 0;}
    /* A late HAL timeout can follow a completed commit. Use the entire record
     * and the boot decoder to decide which settings actually persisted. */
    (void)HAL_FLASH_Program(FLASH_TYPEPROGRAM_HALFWORD,target+HP_COMMIT_OFFSET,HP_COMMIT);
    HAL_FLASH_Lock();
    if(!Decode((const uint8_t *)target,&check,&seq) || memcmp((const void *)target,b,HP_SIZE)) return 0;
    s_address=target;s_sequence=seq;s_dirty=0;return 1;
}
