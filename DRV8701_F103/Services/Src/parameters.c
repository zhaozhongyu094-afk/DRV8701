#include "parameters.h"
#include "app_config.h"

static AppParameters_t s_parameters;

/* Two 1 KiB pages, reserved in the linker scripts. Commit each record last,
 * leaving the previous page readable if erase/program loses power. */
#define WHEEL_PAGE_A  0x0800F800UL
#define WHEEL_PAGE_B  0x0800FC00UL
#define WHEEL_COMMIT  0x5744U
#define WHEEL_V1      0xD170U
#define WHEEL_DEFAULT 4U
typedef struct {
    uint16_t seq, setting, crc, commit;
} WheelRecord;

static uint32_t s_wheel_page;
static uint16_t s_sequence;
static uint8_t s_setting;

static uint16_t WheelCrc(uint16_t seq, uint16_t setting)
{
    uint32_t bits = ((uint32_t)seq << 16) | setting;
    uint16_t crc = 0xFFFFU;
    unsigned i;
    for (i = 0; i < 32; ++i) {
        uint32_t feedback = (bits >> 31) ^ (crc >> 15);
        crc = (uint16_t)(crc << 1);
        if (feedback) crc ^= 0x1021U;
        bits <<= 1;
    }
    return crc;
}

static uint8_t WheelRecordValid(const volatile WheelRecord *r)
{
    return r->commit == WHEEL_COMMIT && r->setting >= WHEEL_V1 &&
           r->setting <= WHEEL_V1 + WHEEL_DEFAULT && r->crc == WheelCrc(r->seq, r->setting);
}

static void LoadWheelSetting(void)
{
    const volatile WheelRecord *a = (const volatile WheelRecord *)WHEEL_PAGE_A;
    const volatile WheelRecord *b = (const volatile WheelRecord *)WHEEL_PAGE_B;
    const volatile WheelRecord *r = 0;
    if (WheelRecordValid(a)) r = a;
    if (WheelRecordValid(b) && (r == 0 || (uint16_t)(b->seq - a->seq) == 1U)) r = b;
    s_wheel_page = (uint32_t)r;
    s_sequence = r ? r->seq : 0;
    s_setting = r ? (uint8_t)(r->setting - WHEEL_V1) : WHEEL_DEFAULT;
}

uint8_t Parameters_DefaultWheelMask(void)
{
    return (APP_VEHICLE_LEFT_POLARITY < 0 ? WHEEL_LEFT_REVERSED : 0U) |
           (APP_VEHICLE_RIGHT_POLARITY < 0 ? WHEEL_RIGHT_REVERSED : 0U);
}

uint8_t Parameters_WheelMask(void)
{
    return s_setting == WHEEL_DEFAULT ? Parameters_DefaultWheelMask() : s_setting;
}

HAL_StatusTypeDef Parameters_SaveWheelMask(uint8_t mask)
{
    uint32_t page = s_wheel_page == WHEEL_PAGE_A ? WHEEL_PAGE_B : WHEEL_PAGE_A;
    const volatile WheelRecord *r = (const volatile WheelRecord *)page;
    uint32_t error;
    FLASH_EraseInitTypeDef erase = {0};
    uint16_t seq = (uint16_t)(s_sequence + 1U);
    uint8_t setting = mask == Parameters_DefaultWheelMask() ? WHEEL_DEFAULT : mask;
    uint16_t tag = WHEEL_V1 + setting;
    HAL_StatusTypeDef result;
    if (mask > 3U) return HAL_ERROR;
    if (setting == s_setting) return HAL_OK;
    if (HAL_FLASH_Unlock() != HAL_OK) return HAL_ERROR;
    erase.TypeErase = FLASH_TYPEERASE_PAGES;
    erase.PageAddress = page;
    erase.NbPages = 1;
    result = HAL_FLASHEx_Erase(&erase, &error);
    if (result == HAL_OK) result = HAL_FLASH_Program(FLASH_TYPEPROGRAM_HALFWORD, page, seq);
    if (result == HAL_OK) result = HAL_FLASH_Program(FLASH_TYPEPROGRAM_HALFWORD, page+2, tag);
    if (result == HAL_OK) result = HAL_FLASH_Program(FLASH_TYPEPROGRAM_HALFWORD, page+4, WheelCrc(seq, tag));
    if (result == HAL_OK) result = HAL_FLASH_Program(FLASH_TYPEPROGRAM_HALFWORD, page+6, WHEEL_COMMIT);
    (void)HAL_FLASH_Lock();
    if (result != HAL_OK || !WheelRecordValid(r) || r->seq != seq || r->setting != tag) return HAL_ERROR;
    s_sequence = seq;
    s_setting = setting;
    s_wheel_page = page;
    return HAL_OK;
}

void Parameters_Init(void)
{
    LoadWheelSetting();
    s_parameters.default_duty[0] = APP_MOTOR_DEFAULT_DUTY_PERMILLE;
    s_parameters.default_duty[1] = APP_MOTOR_DEFAULT_DUTY_PERMILLE;
    s_parameters.max_duty[0] = APP_MOTOR_MAX_DUTY_PERMILLE;
    s_parameters.max_duty[1] = APP_MOTOR_MAX_DUTY_PERMILLE;
    s_parameters.encoder_cpr[0] = APP_MOTOR1_COUNTS_PER_REV;
    s_parameters.encoder_cpr[1] = APP_MOTOR2_COUNTS_PER_REV;
    s_parameters.current_limit_ma[0] = 0U;
    s_parameters.current_limit_ma[1] = 0U;
}

const AppParameters_t *Parameters_Get(void) { return &s_parameters; }

HAL_StatusTypeDef Parameters_Set(const AppParameters_t *parameters)
{
    if ((parameters == 0) || (parameters->max_duty[0] > 1000U) || (parameters->max_duty[1] > 1000U)) return HAL_ERROR;
    s_parameters = *parameters;
    return HAL_OK;
}

HAL_StatusTypeDef Parameters_Save(void)
{
    /* Reserved for a versioned, CRC-protected final flash-page record. */
    return HAL_ERROR;
}
