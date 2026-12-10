#include "ssd1306.h"

#include <string.h>
#ifdef OLED_TEST
extern void UiTest_DrawText(unsigned x, unsigned y, const char *text, unsigned scale);
#endif

static I2C_HandleTypeDef *s_hi2c;
static uint8_t s_ready;
static uint8_t s_buffer[OLED_WIDTH * OLED_HEIGHT / 8U];
/* A frame is frozen while chunks are sent; drawing never tears a queued frame. */
static uint8_t s_tx_buffer[OLED_WIDTH * OLED_HEIGHT / 8U];
static uint8_t s_tx_page, s_tx_column, s_tx_phase, s_pending;
#define OLED_IO_TIMEOUT_MS 2U
#define OLED_CHUNK_BYTES 32U

static const char s_font_chars[] = "0123456789ABCDEFGHIJKLMNOPQRSTUVWXYZ:-+./% *>?=()";
static const uint8_t s_font[][5] =
{
    {0x3E,0x51,0x49,0x45,0x3E},{0x00,0x42,0x7F,0x40,0x00},
    {0x42,0x61,0x51,0x49,0x46},{0x21,0x41,0x45,0x4B,0x31},
    {0x18,0x14,0x12,0x7F,0x10},{0x27,0x45,0x45,0x45,0x39},
    {0x3C,0x4A,0x49,0x49,0x30},{0x01,0x71,0x09,0x05,0x03},
    {0x36,0x49,0x49,0x49,0x36},{0x06,0x49,0x49,0x29,0x1E},
    {0x7E,0x11,0x11,0x11,0x7E},{0x7F,0x49,0x49,0x49,0x36},
    {0x3E,0x41,0x41,0x41,0x22},{0x7F,0x41,0x41,0x22,0x1C},
    {0x7F,0x49,0x49,0x49,0x41},{0x7F,0x09,0x09,0x09,0x01},
    {0x3E,0x41,0x49,0x49,0x7A},{0x7F,0x08,0x08,0x08,0x7F},
    {0x00,0x41,0x7F,0x41,0x00},{0x20,0x40,0x41,0x3F,0x01},
    {0x7F,0x08,0x14,0x22,0x41},{0x7F,0x40,0x40,0x40,0x40},
    {0x7F,0x02,0x0C,0x02,0x7F},{0x7F,0x04,0x08,0x10,0x7F},
    {0x3E,0x41,0x41,0x41,0x3E},{0x7F,0x09,0x09,0x09,0x06},
    {0x3E,0x41,0x51,0x21,0x5E},{0x7F,0x09,0x19,0x29,0x46},
    {0x46,0x49,0x49,0x49,0x31},{0x01,0x01,0x7F,0x01,0x01},
    {0x3F,0x40,0x40,0x40,0x3F},{0x1F,0x20,0x40,0x20,0x1F},
    {0x3F,0x40,0x38,0x40,0x3F},{0x63,0x14,0x08,0x14,0x63},
    {0x07,0x08,0x70,0x08,0x07},{0x61,0x51,0x49,0x45,0x43},
    {0x00,0x36,0x36,0x00,0x00},{0x08,0x08,0x08,0x08,0x08},
    {0x08,0x08,0x3E,0x08,0x08},{0,96,96,0,0},{32,16,8,4,2},
    {99,19,8,100,99},{0x00,0x00,0x00,0x00,0x00},
    {0x14,0x08,0x3E,0x08,0x14},{0x00,0x41,0x22,0x14,0x08},
    {0x02,0x01,0x51,0x09,0x06},{0x14,0x14,0x14,0x14,0x14},
    {0x00,0x1C,0x22,0x41,0x00},{0x00,0x41,0x22,0x1C,0x00}
};

static HAL_StatusTypeDef Oled_Command(uint8_t command)
{
    uint8_t packet[2] = {0x00U, command};
    return HAL_I2C_Master_Transmit(s_hi2c, OLED_I2C_ADDRESS, packet, 2U, OLED_IO_TIMEOUT_MS);
}

static const uint8_t *Oled_Glyph(char c)
{
    uint32_t i;
    for (i = 0U; i < (sizeof(s_font_chars) - 1U); ++i)
    {
        if (s_font_chars[i] == c)
        {
            return s_font[i];
        }
    }
    return s_font[42U]; /* unsupported glyph is a space */
}

HAL_StatusTypeDef Oled_Init(I2C_HandleTypeDef *hi2c)
{
    static const uint8_t init_commands[] =
    {
        0xAE, 0x20, 0x02, 0xB0, 0xC8, 0x00, 0x10, 0x40,
        0x81, 0x7F, 0xA1, 0xA6, 0xA8, 0x3F, 0xA4, 0xD3,
        0x00, 0xD5, 0x80, 0xD9, 0xF1, 0xDA, 0x12, 0xDB,
        0x40, 0x8D, 0x14, 0xAF
    };
    uint32_t i;

    s_hi2c = hi2c;
    s_ready = s_pending = 0U;
    if (HAL_I2C_IsDeviceReady(s_hi2c, OLED_I2C_ADDRESS, 1U, OLED_IO_TIMEOUT_MS) != HAL_OK)
    {
        return HAL_ERROR;
    }
    for (i = 0U; i < sizeof(init_commands); ++i)
    {
        if (Oled_Command(init_commands[i]) != HAL_OK)
        {
            return HAL_ERROR;
        }
    }
    s_ready = 1U;
    Oled_Clear();
    return Oled_Update();
}

uint8_t Oled_IsReady(void)
{
    return s_ready;
}

void Oled_Clear(void)
{
    (void)memset(s_buffer, 0, sizeof(s_buffer));
}

void Oled_DrawString(uint8_t x, uint8_t y, const char *text)
{
    unsigned cursor = x;
#ifdef OLED_TEST
    UiTest_DrawText(x,y,text,1U);
#endif
    if (text == 0 || y > OLED_HEIGHT - 7U) return;
    while (*text && cursor <= OLED_WIDTH - 5U) {
        const uint8_t *glyph = Oled_Glyph(*text++);
        unsigned col, row;
        for (col = 0U; col < 5U; ++col)
            for (row = 0U; row < 7U; ++row)
                if (glyph[col] & (1U << row)) Oled_Pixel((int)(cursor+col), (int)(y+row));
        cursor += 6U;
    }
}

void Oled_DrawInt(uint8_t x, uint8_t y, int32_t value)
{
    char text[12];
    uint32_t index = sizeof(text) - 1U;
    uint8_t negative = 0U;
    uint32_t magnitude;

    text[index] = '\0';
    if (value < 0)
    {
        negative = 1U;
        magnitude = (uint32_t)(-(value + 1)) + 1U;
    }
    else
    {
        magnitude = (uint32_t)value;
    }
    do
    {
        text[--index] = (char)('0' + (magnitude % 10U));
        magnitude /= 10U;
    } while (magnitude != 0U);
    if (negative != 0U)
    {
        text[--index] = '-';
    }
    Oled_DrawString(x, y, &text[index]);
}

void Oled_Pixel(int x, int y)
{
    if ((unsigned)x < OLED_WIDTH && (unsigned)y < OLED_HEIGHT)
        s_buffer[(y / 8) * OLED_WIDTH + x] |= (uint8_t)(1U << (y % 8));
}

void Oled_InvertRow(uint8_t page, uint8_t width)
{
    unsigned i;
    if (page < OLED_HEIGHT / 8)
        for (i = 0; i < width && i < OLED_WIDTH; ++i) s_buffer[page * OLED_WIDTH + i] ^= 0xFFU;
}

void Oled_Line(int x, int y, int end_x, int end_y)
{
    int dx = end_x >= x ? end_x-x : x-end_x, sx = x < end_x ? 1 : -1;
    int dy = end_y >= y ? y-end_y : end_y-y, sy = y < end_y ? 1 : -1;
    int error = dx + dy;
    for (;;) {
        int twice = 2 * error;
        Oled_Pixel(x,y);
        if (x == end_x && y == end_y) break;
        if (twice >= dy) { error += dy; x += sx; }
        if (twice <= dx) { error += dx; y += sy; }
    }
}

void Oled_DrawLarge(uint8_t x, uint8_t y, const char *text)
{
#ifdef OLED_TEST
    UiTest_DrawText(x,y,text,2U);
#endif
    while (*text && x <= OLED_WIDTH-10U) {
        const uint8_t *glyph = Oled_Glyph(*text++);
        unsigned col, row;
        for (col = 0; col < 5; ++col)
            for (row = 0; row < 7; ++row)
                if (glyph[col] & (1U << row)) {
                    int px = x + 2*col, py = y + 2*row;
                    Oled_Pixel(px,py); Oled_Pixel(px+1,py);
                    Oled_Pixel(px,py+1); Oled_Pixel(px+1,py+1);
                }
        x += 12U;
    }
}

const uint8_t *Oled_Framebuffer(void) { return s_buffer; }
uint8_t Oled_TransferPending(void) { return s_pending; }

HAL_StatusTypeDef Oled_Update(void)
{
    if (!s_ready) return HAL_ERROR;
    if (s_pending) return HAL_BUSY;
    memcpy(s_tx_buffer, s_buffer, sizeof(s_buffer));
    s_tx_page = s_tx_column = s_tx_phase = 0U;
    s_pending = 1U;
    return HAL_OK;
}

HAL_StatusTypeDef Oled_Service(void)
{
    HAL_StatusTypeDef result;
    uint8_t packet[OLED_CHUNK_BYTES + 1U];
    if (!s_ready) return HAL_ERROR;
    if (!s_pending) return HAL_OK;
    /* Each foreground service performs exactly one bounded HAL transaction.
     * SSD1306 page addressing mode, with a 128-column page sent in four chunks. */
    if (s_tx_phase == 0U) result = Oled_Command((uint8_t)(0xB0U+s_tx_page));
    else if (s_tx_phase == 1U) result = Oled_Command(0x00U);
    else if (s_tx_phase == 2U) result = Oled_Command(0x10U);
    else {
        packet[0] = 0x40U;
        memcpy(&packet[1], &s_tx_buffer[(unsigned)s_tx_page*OLED_WIDTH+s_tx_column], OLED_CHUNK_BYTES);
        result = HAL_I2C_Master_Transmit(s_hi2c, OLED_I2C_ADDRESS, packet,
                                       sizeof(packet), OLED_IO_TIMEOUT_MS);
    }
    if (result != HAL_OK) {
        s_ready = s_pending = 0U;
        return result;
    }
    if (s_tx_phase < 3U) ++s_tx_phase;
    else {
        s_tx_column = (uint8_t)(s_tx_column + OLED_CHUNK_BYTES);
        if (s_tx_column == OLED_WIDTH) {
            s_tx_column = s_tx_phase = 0U;
            if (++s_tx_page == OLED_HEIGHT/8U) s_pending = 0U;
        }
    }
    return HAL_OK;
}
