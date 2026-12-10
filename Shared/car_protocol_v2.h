#ifndef CAR_PROTOCOL_V2_H
#define CAR_PROTOCOL_V2_H
#include <stdint.h>
#define CP_SIZE 32U
#define CP_MAGIC 0xD7U
#define CP_VERSION 2U
#define CP_ADDRESS {0xD7,0x52,0x43,0x32,0xA1}
#define CP_REPLY_ADDRESS {0xD7,0x52,0x43,0x32,0xB2}
#define CP_CAPABILITIES 0x0000000FUL
#define CP_STATE_AGE_MS 250U
#define CP_WHEELS_AGE_MS 350U
#define CP_POWER_AGE_MS 1000U
#define CP_ADC_AGE_MS 75U
#define CP_ABSOLUTE_LIMIT 500U
#define CP_FLAG_ADC_VALID 1U
#define CP_STATUS_WHEEL_VERIFIED 1U
#define CP_STATUS_OUTPUT_ZERO 2U
#define CP_STATUS_UNSAVED 4U
#define CP_STATUS_POWER_VALID 8U
/* Stable on-wire values. Never serialize a native C enum or structure. */
enum { CP_HELLO=0x01, CP_POLL=0x02, CP_DRIVE=0x10, CP_ARM=0x11,
       CP_DISARM=0x12, CP_STOP=0x13, CP_LIMIT_SET=0x14, CP_LIMIT_SAVE=0x15,
       CP_HELLO_RSP=0x80, CP_STATE=0x81, CP_WHEELS=0x82, CP_POWER=0x83,
       CP_RESULT=0x84, CP_DIAG=0x85 };
enum { CP_BOOT, CP_STANDBY, CP_ARM_WAIT, CP_REMOTE, CP_MAINT, CP_CAL, CP_LOCKED };
enum { CP_OK, CP_PENDING, CP_DENIED_MODE, CP_DENIED_FAULT, CP_DENIED_CENTER,
       CP_DENIED_CONFIG, CP_RANGE, CP_REV_CONFLICT, CP_SAVE_ERROR, CP_UNSUPPORTED };
typedef struct {
    uint8_t type, flags;
    uint32_t sender_boot, receiver_boot, seq, session;
    uint8_t payload[12];
} CpFrame;
uint16_t Cp_Get16(const uint8_t *p);
uint32_t Cp_Get32(const uint8_t *p);
void Cp_Put16(uint8_t *p, uint16_t v);
void Cp_Put32(uint8_t *p, uint32_t v);
uint8_t Cp_SeqNewer(uint32_t a, uint32_t b);
uint8_t Cp_Decode(CpFrame *f, const uint8_t *wire, uint8_t length);
void Cp_Encode(uint8_t *wire, const CpFrame *f);
void Cp_Init(CpFrame *f, uint8_t type, uint32_t boot, uint32_t peer, uint32_t seq, uint32_t session);
uint32_t Cp_Crc32(const void *data, uint16_t length);
#endif
