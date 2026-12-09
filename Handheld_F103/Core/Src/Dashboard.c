#include "Dashboard.h"
#include "OLED.h"
#include <stdio.h>
#include <string.h>
#include "dashboard_tiles.inc"

static void Text(int x, int y, const char *s)
{
    OLED_ShowString(x, y, (char *)s, OLED_6X8);
}

static void Right(int edge, int y, const char *s)
{
    Text(edge - (int)strlen(s) * 6, y, s);
}

static void Header(const char *page, const char *status)
{
    Text(2, 1, page);
    OLED_ReverseArea(0, 0, (uint8_t)(4U + strlen(page) * 6U), 10);
    Right(128, 1, status);
}

static uint8_t Fresh(const CarReadings *car, uint8_t field, uint32_t now)
{
    uint8_t i = field - CAR_TELEM_VOLTAGE;
    return (car->seen & (1U << i)) && now - car->received[i] < CAR_TELEM_STALE_MS;
}

static void Age(char *text, const CarReadings *car, uint8_t field, uint32_t now)
{
    uint8_t index = field - CAR_TELEM_VOLTAGE;
    if (Fresh(car, field, now))
        sprintf(text, "%luMS", (unsigned long)(now - car->received[index]));
    else strcpy(text, (car->seen & (1U << index)) ? "STALE" : "WAIT");
}

static void Fixed2(char *text, int32_t milli, char unit)
{
    uint32_t centi = ((uint32_t)(milli < 0 ? -milli : milli) + 5U) / 10U;
    sprintf(text, "%s%lu.%02lu%c", milli < 0 ? "-" : "",
            (unsigned long)(centi / 100U), (unsigned long)(centi % 100U), unit);
}

static void PowerValue(char *text, const CarReadings *car, uint8_t field, uint32_t now)
{
    uint16_t raw = car->word[field - CAR_TELEM_VOLTAGE];
    uint8_t voltage = field == CAR_TELEM_VOLTAGE;
    if (!Fresh(car, field, now) || raw == (voltage ? 0xffffU : 0x8000U)) {
        strcpy(text, voltage ? "--.--V" : "--.--A");
        return;
    }
    Fixed2(text, voltage ? (int32_t)raw : (int16_t)raw, voltage ? 'V' : 'A');
}

static const char *Fault(const CarReadings *car, uint32_t now)
{
    uint16_t flags = car->word[CAR_TELEM_FAULT - CAR_TELEM_VOLTAGE];
    if (!Fresh(car, CAR_TELEM_FAULT, now)) return "--";
    if (flags & 0x100U) return "ESTOP";
    switch (flags & 3U) {
    case 1: return "M1 FLT";
    case 2: return "M2 FLT";
    case 3: return "M1+M2";
    default: return "NO FLT";
    }
}

static void Wheel(int x, const char *name, int8_t percent, uint8_t valid)
{
    char text[8];
    int zero = x + 29;
    int i, tip;
    Text(x, 41, name);
    if (!valid) { Right(x + 58, 41, "--%"); return; }
    sprintf(text, "%s%d%%", percent > 0 ? "+" : "", (int)percent);
    Right(x + 58, 41, text);
    for (i = x + 2; i <= x + 56; i += 3) OLED_DrawPoint(i, 58);
    OLED_DrawLine(zero, 55, zero, 61);
    tip = zero + percent * 27 / 100;
    if (tip != zero) OLED_DrawRectangle(tip < zero ? tip : zero, 56,
                                        (uint8_t)(tip < zero ? zero-tip+1 : tip-zero+1), 4, OLED_FILLED);
}

void Dashboard_Draw(uint8_t page, int8_t throttle, int8_t steer,
                    uint8_t acknowledged, const CarReadings *car, uint32_t now)
{
    char volts[12], text[16];
    const char *fault = Fault(car, now);
    uint16_t wheels = car->word[CAR_TELEM_WHEELS - CAR_TELEM_VOLTAGE];
    uint8_t wheels_valid = Fresh(car, CAR_TELEM_WHEELS, now);
    OLED_Clear();
    PowerValue(volts, car, CAR_TELEM_VOLTAGE, now);
    Age(text, car, CAR_TELEM_VOLTAGE, now);
    if (page == 0) {
        Header("DRIVE 1/2", acknowledged ? "ACK OK" : "NO ACK");
        OLED_ShowImage(0, 16, 50, 32, throttle_tiles[throttle + 5]);
        OLED_ShowImage(58, 16, 68, 32, steer_tiles[steer + 5]);
        OLED_DrawLine(0, 54, 127, 54);
        Text(0, 56, "CAR");
        Text(24, 56, volts);
        if (Fresh(car, CAR_TELEM_FAULT, now) && car->word[CAR_TELEM_FAULT - CAR_TELEM_VOLTAGE])
            Right(128, 56, fault);
        else Right(128, 56, text);
    } else {
        Header("CAR 2/2", text);
        OLED_ShowString(1, 15, volts, OLED_8X16);
        PowerValue(text, car, CAR_TELEM_CURRENT, now);
        Right(128, 13, text);
        Right(128, 25, fault);
        OLED_DrawLine(0, 36, 127, 36);
        OLED_DrawLine(63, 40, 63, 62);
        Wheel(1, "L", (int8_t)wheels, wheels_valid);
        Wheel(66, "R", (int8_t)(wheels >> 8), wheels_valid);
    }
}
