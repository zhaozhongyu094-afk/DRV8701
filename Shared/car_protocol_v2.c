#include "car_protocol_v2.h"
#include <string.h>
uint16_t Cp_Get16(const uint8_t *p) { return (uint16_t)(p[0] | ((uint16_t)p[1]<<8)); }
uint32_t Cp_Get32(const uint8_t *p) { return (uint32_t)p[0] | ((uint32_t)p[1]<<8) | ((uint32_t)p[2]<<16) | ((uint32_t)p[3]<<24); }
void Cp_Put16(uint8_t *p,uint16_t v) { p[0]=(uint8_t)v; p[1]=(uint8_t)(v>>8); }
void Cp_Put32(uint8_t *p,uint32_t v) { p[0]=(uint8_t)v; p[1]=(uint8_t)(v>>8); p[2]=(uint8_t)(v>>16); p[3]=(uint8_t)(v>>24); }
uint8_t Cp_SeqNewer(uint32_t a,uint32_t b) { uint32_t d=a-b; return d!=0U && d<0x80000000UL; }
static uint8_t Zero(const uint8_t *p,uint8_t n) { while(n--) if(*p++) return 0U; return 1U; }
static uint8_t SignedRange(uint16_t value,int16_t max) { int16_t v=(int16_t)value; return v>=-max && v<=max; }
void Cp_Init(CpFrame *f,uint8_t type,uint32_t boot,uint32_t peer,uint32_t seq,uint32_t aux)
{ memset(f,0,sizeof(*f)); f->type=type; f->sender_boot=boot; f->receiver_boot=peer; f->seq=seq; f->aux=aux; }
void Cp_Encode(uint8_t *w,const CpFrame *f)
{ w[0]=CP_MAGIC; w[1]=CP_VERSION; w[2]=f->type; w[3]=f->flags; Cp_Put32(w+4,f->sender_boot); Cp_Put32(w+8,f->receiver_boot); Cp_Put32(w+12,f->seq); Cp_Put32(w+16,f->aux); memcpy(w+20,f->payload,12); }
uint8_t Cp_Decode(CpFrame *f,const uint8_t *w,uint8_t len)
{
    uint8_t used=0U, flags=0U; const uint8_t *p;
    if(!f || !w || len!=CP_SIZE || w[0]!=CP_MAGIC || w[1]!=CP_VERSION) return 0U;
    f->type=w[2]; f->flags=w[3]; f->sender_boot=Cp_Get32(w+4); f->receiver_boot=Cp_Get32(w+8);
    f->seq=Cp_Get32(w+12); f->aux=Cp_Get32(w+16); memcpy(f->payload,w+20,12); p=f->payload;
    /* Control is independently receivable, including on a one-way link.
     * Parameter writes are addressed to the observed car; replies to the handset. */
    if(!f->sender_boot || (f->type!=CP_STATE && f->aux)) return 0;
    if(f->type==CP_DRIVE || f->type==CP_PAUSE || f->type==CP_STOP) {
        if(f->receiver_boot) return 0;
    } else if(!f->receiver_boot) return 0;
    switch(f->type) {
    case CP_PAUSE: break;
    case CP_DRIVE:
        used=6; flags=CP_FLAG_ADC_VALID;
        if(f->flags!=flags || !SignedRange(Cp_Get16(p),1000) ||
           !SignedRange(Cp_Get16(p+2),1000) || Cp_Get16(p+4)>CP_ADC_AGE_MS) return 0;
        break;
    case CP_STOP: used=1; if(p[0]!=1U) return 0; break;
    case CP_LIMIT_SET: used=6; if(Cp_Get16(p)>CP_ABSOLUTE_LIMIT) return 0; break;
    case CP_LIMIT_SAVE: used=4; break;
    case CP_STATE:
        used=12;
        if(p[0]==2U || p[0]>CP_LOCKED || p[3]>3U || (Cp_Get16(p+1)&~0x01FFU) ||
           Cp_Get16(p+4)>CP_ABSOLUTE_LIMIT || (Cp_Get16(p+10)&~15U)) return 0;
        break;
    case CP_WHEELS:
        used=12; flags=3;
        if(!SignedRange(Cp_Get16(p),CP_ABSOLUTE_LIMIT) ||
           !SignedRange(Cp_Get16(p+2),CP_ABSOLUTE_LIMIT)) return 0;
        break;
    case CP_POWER: used=11; flags=1; if(Cp_Get32(p)>1000000UL || p[10]>=3U) return 0; break;
    case CP_RESULT:
        used=12;
        if(p[0]<CP_STOP || p[0]>CP_LIMIT_SAVE || p[1]>CP_UNSUPPORTED ||
           Cp_Get16(p+10)>CP_ABSOLUTE_LIMIT) return 0;
        break;
    default:return 0;
    }
    return !(f->flags & (uint8_t)~flags) && Zero(p+used,(uint8_t)(12U-used));
}
uint32_t Cp_Crc32(const void *data,uint16_t len)
{
    const uint8_t *p=(const uint8_t *)data; uint32_t crc=0xFFFFFFFFUL; uint8_t bit;
    while(len--) { crc^=*p++; for(bit=0;bit<8;bit++) crc=(crc>>1)^((crc&1U)?0xEDB88320UL:0U); }
    return ~crc;
}
