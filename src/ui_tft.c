#include "ui_tft.h"
#include "board_pins.h"
#include "system_state.h"
#include "keypad_controls.h"
#include "hardware/spi.h"
#include "hardware/gpio.h"
#include "hardware/dma.h"
#include "hardware/sync.h"
#include "pico/stdlib.h"
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

// 5x7 ASCII font (0x20..0x7E), 5 column bytes per glyph, LSB = top row
static const uint8_t s_font5x7[95][5] = {
    {0x00,0x00,0x00,0x00,0x00}, // ' '
    {0x00,0x00,0x5F,0x00,0x00}, // '!'
    {0x00,0x07,0x00,0x07,0x00}, // '"'
    {0x14,0x7F,0x14,0x7F,0x14}, // '#'
    {0x24,0x2A,0x7F,0x2A,0x12}, // '$'
    {0x23,0x13,0x08,0x64,0x62}, // '%'
    {0x36,0x49,0x55,0x22,0x50}, // '&'
    {0x00,0x05,0x03,0x00,0x00}, // '''
    {0x00,0x1C,0x22,0x41,0x00}, // '('
    {0x00,0x41,0x22,0x1C,0x00}, // ')'
    {0x08,0x2A,0x1C,0x2A,0x08}, // '*'
    {0x08,0x08,0x3E,0x08,0x08}, // '+'
    {0x00,0x50,0x30,0x00,0x00}, // ','
    {0x08,0x08,0x08,0x08,0x08}, // '-'
    {0x00,0x60,0x60,0x00,0x00}, // '.'
    {0x20,0x10,0x08,0x04,0x02}, // '/'
    {0x3E,0x51,0x49,0x45,0x3E}, // '0'
    {0x00,0x42,0x7F,0x40,0x00}, // '1'
    {0x42,0x61,0x51,0x49,0x46}, // '2'
    {0x21,0x41,0x45,0x4B,0x31}, // '3'
    {0x18,0x14,0x12,0x7F,0x10}, // '4'
    {0x27,0x45,0x45,0x45,0x39}, // '5'
    {0x3C,0x4A,0x49,0x49,0x30}, // '6'
    {0x01,0x71,0x09,0x05,0x03}, // '7'
    {0x36,0x49,0x49,0x49,0x36}, // '8'
    {0x06,0x49,0x49,0x29,0x1E}, // '9'
    {0x00,0x36,0x36,0x00,0x00}, // ':'
    {0x00,0x56,0x36,0x00,0x00}, // ';'
    {0x00,0x08,0x14,0x22,0x41}, // '<'
    {0x14,0x14,0x14,0x14,0x14}, // '='
    {0x41,0x22,0x14,0x08,0x00}, // '>'
    {0x02,0x01,0x51,0x09,0x06}, // '?'
    {0x32,0x49,0x79,0x41,0x3E}, // '@'
    {0x7E,0x11,0x11,0x11,0x7E}, // 'A'
    {0x7F,0x49,0x49,0x49,0x36}, // 'B'
    {0x3E,0x41,0x41,0x41,0x22}, // 'C'
    {0x7F,0x41,0x41,0x22,0x1C}, // 'D'
    {0x7F,0x49,0x49,0x49,0x41}, // 'E'
    {0x7F,0x09,0x09,0x01,0x01}, // 'F'
    {0x3E,0x41,0x41,0x51,0x32}, // 'G'
    {0x7F,0x08,0x08,0x08,0x7F}, // 'H'
    {0x00,0x41,0x7F,0x41,0x00}, // 'I'
    {0x20,0x40,0x41,0x3F,0x01}, // 'J'
    {0x7F,0x08,0x14,0x22,0x41}, // 'K'
    {0x7F,0x40,0x40,0x40,0x40}, // 'L'
    {0x7F,0x02,0x04,0x02,0x7F}, // 'M'
    {0x7F,0x04,0x08,0x10,0x7F}, // 'N'
    {0x3E,0x41,0x41,0x41,0x3E}, // 'O'
    {0x7F,0x09,0x09,0x09,0x06}, // 'P'
    {0x3E,0x41,0x51,0x21,0x5E}, // 'Q'
    {0x7F,0x09,0x19,0x29,0x46}, // 'R'
    {0x46,0x49,0x49,0x49,0x31}, // 'S'
    {0x01,0x01,0x7F,0x01,0x01}, // 'T'
    {0x3F,0x40,0x40,0x40,0x3F}, // 'U'
    {0x1F,0x20,0x40,0x20,0x1F}, // 'V'
    {0x7F,0x20,0x18,0x20,0x7F}, // 'W'
    {0x63,0x14,0x08,0x14,0x63}, // 'X'
    {0x03,0x04,0x78,0x04,0x03}, // 'Y'
    {0x61,0x51,0x49,0x45,0x43}, // 'Z'
    {0x00,0x00,0x7F,0x41,0x41}, // '['
    {0x02,0x04,0x08,0x10,0x20}, // '\'
    {0x41,0x41,0x7F,0x00,0x00}, // ']'
    {0x04,0x02,0x01,0x02,0x04}, // '^'
    {0x40,0x40,0x40,0x40,0x40}, // '_'
    {0x00,0x01,0x02,0x04,0x00}, // '`'
    {0x20,0x54,0x54,0x54,0x78}, // 'a'
    {0x7F,0x48,0x44,0x44,0x38}, // 'b'
    {0x38,0x44,0x44,0x44,0x20}, // 'c'
    {0x38,0x44,0x44,0x48,0x7F}, // 'd'
    {0x38,0x54,0x54,0x54,0x18}, // 'e'
    {0x08,0x7E,0x09,0x01,0x02}, // 'f'
    {0x08,0x14,0x54,0x54,0x3C}, // 'g'
    {0x7F,0x08,0x04,0x04,0x78}, // 'h'
    {0x00,0x44,0x7D,0x40,0x00}, // 'i'
    {0x20,0x40,0x44,0x3D,0x00}, // 'j'
    {0x00,0x7F,0x10,0x28,0x44}, // 'k'
    {0x00,0x41,0x7F,0x40,0x00}, // 'l'
    {0x7C,0x04,0x18,0x04,0x78}, // 'm'
    {0x7C,0x08,0x04,0x04,0x78}, // 'n'
    {0x38,0x44,0x44,0x44,0x38}, // 'o'
    {0x7C,0x14,0x14,0x14,0x08}, // 'p'
    {0x08,0x14,0x14,0x18,0x7C}, // 'q'
    {0x7C,0x08,0x04,0x04,0x08}, // 'r'
    {0x48,0x54,0x54,0x54,0x20}, // 's'
    {0x04,0x3F,0x44,0x40,0x20}, // 't'
    {0x3C,0x40,0x40,0x20,0x7C}, // 'u'
    {0x1C,0x20,0x40,0x20,0x1C}, // 'v'
    {0x3C,0x40,0x30,0x40,0x3C}, // 'w'
    {0x44,0x28,0x10,0x28,0x44}, // 'x'
    {0x0C,0x50,0x50,0x50,0x3C}, // 'y'
    {0x44,0x64,0x54,0x4C,0x44}, // 'z'
    {0x00,0x08,0x36,0x41,0x00}, // '{'
    {0x00,0x00,0x7F,0x00,0x00}, // '|'
    {0x00,0x41,0x36,0x08,0x00}, // '}'
    {0x08,0x08,0x2A,0x1C,0x08}, // '~'
};

#define SCOPE_X         10u
#define SCOPE_Y         160u
#define SCOPE_W         300u
#define SCOPE_H         72u
#define SCOPE_STRIP_H   18u

static uint16_t s_dma_fill_color = 0;
static uint16_t s_scope_strip[SCOPE_W * SCOPE_STRIP_H];

// Cached UI state for dirty-rectangle updates
static bool     s_ui_initialized = false;
static bool     s_prev_tuner_mode = false;
static uint8_t  s_prev_effects = 0xFFu;
static bool     s_prev_bypass = false;
static bool     s_prev_clip = false;
static uint8_t  s_prev_preset = 0xFFu;
static uint8_t  s_prev_zoom = 0u;
static int16_t  s_prev_pot_pct[3] = {-10, -10, -10};
static char     s_prev_banner[24] = "";

// Tuner screen cached state
static char     s_prev_note[4] = "";
static int16_t  s_prev_cents = 999;
static int16_t  s_prev_freq_tenths = -1;
static int16_t  s_prev_needle_x = -1;

static inline void lcd_cs_low(void)  { gpio_put(LCD_PIN_CS, 0); }
static inline void lcd_cs_high(void) { gpio_put(LCD_PIN_CS, 1); }
static inline void lcd_dc_cmd(void)  { gpio_put(LCD_PIN_DC, 0); }
static inline void lcd_dc_data(void) { gpio_put(LCD_PIN_DC, 1); }

static void lcd_write_cmd(uint8_t cmd) {
    lcd_dc_cmd();
    lcd_cs_low();
    spi_write_blocking(LCD_SPI_INST, &cmd, 1);
    lcd_cs_high();
}

static void lcd_write_data(const uint8_t *data, size_t len) {
    if (len == 0) return;
    lcd_dc_data();
    lcd_cs_low();
    spi_write_blocking(LCD_SPI_INST, data, len);
    lcd_cs_high();
}

static void lcd_write_cmd_data(uint8_t cmd, const uint8_t *data, size_t len) {
    lcd_write_cmd(cmd);
    if (len > 0) {
        lcd_write_data(data, len);
    }
}

static void lcd_set_window(uint16_t x0, uint16_t y0, uint16_t x1, uint16_t y1) {
    uint8_t caset[4] = {
        (uint8_t)(x0 >> 8), (uint8_t)(x0 & 0xFFu),
        (uint8_t)(x1 >> 8), (uint8_t)(x1 & 0xFFu)
    };
    uint8_t paset[4] = {
        (uint8_t)(y0 >> 8), (uint8_t)(y0 & 0xFFu),
        (uint8_t)(y1 >> 8), (uint8_t)(y1 & 0xFFu)
    };
    lcd_write_cmd_data(0x2Au, caset, 4);
    lcd_write_cmd_data(0x2Bu, paset, 4);
    lcd_write_cmd(0x2Cu);
}

static void lcd_dma_transfer_16(const uint16_t *src, uint32_t count, bool incr_src) {
    if (count == 0) return;

    spi_set_format(LCD_SPI_INST, 16, SPI_CPOL_0, SPI_CPHA_0, SPI_MSB_FIRST);
    lcd_dc_data();
    lcd_cs_low();

    dma_channel_config cfg = dma_channel_get_default_config(DMA_CH_LCD_SPI_TX);
    channel_config_set_transfer_data_size(&cfg, DMA_SIZE_16);
    channel_config_set_read_increment(&cfg, incr_src);
    channel_config_set_write_increment(&cfg, false);
    channel_config_set_dreq(&cfg, spi_get_dreq(LCD_SPI_INST, true));

    dma_channel_configure(
        DMA_CH_LCD_SPI_TX,
        &cfg,
        &spi_get_hw(LCD_SPI_INST)->dr,
        src,
        count,
        true
    );
    dma_channel_wait_for_finish_blocking(DMA_CH_LCD_SPI_TX);

    while (spi_is_busy(LCD_SPI_INST)) {
        tight_loop_contents();
    }
    lcd_cs_high();
    spi_set_format(LCD_SPI_INST, 8, SPI_CPOL_0, SPI_CPHA_0, SPI_MSB_FIRST);
}

void ui_tft_init(void) {
    gpio_init(LCD_PIN_DC);
    gpio_set_dir(LCD_PIN_DC, GPIO_OUT);
    gpio_put(LCD_PIN_DC, 0);

    gpio_init(LCD_PIN_CS);
    gpio_set_dir(LCD_PIN_CS, GPIO_OUT);
    gpio_put(LCD_PIN_CS, 1);

    gpio_init(LCD_PIN_RST);
    gpio_set_dir(LCD_PIN_RST, GPIO_OUT);
    gpio_put(LCD_PIN_RST, 1);

    spi_init(LCD_SPI_INST, LCD_SPI_BAUD_INIT_HZ);
    spi_set_format(LCD_SPI_INST, 8, SPI_CPOL_0, SPI_CPHA_0, SPI_MSB_FIRST);
    gpio_set_function(LCD_PIN_SCK, GPIO_FUNC_SPI);
    gpio_set_function(LCD_PIN_MOSI, GPIO_FUNC_SPI);

    dma_channel_claim(DMA_CH_LCD_SPI_TX);

    gpio_put(LCD_PIN_RST, 0);
    sleep_ms(20);
    gpio_put(LCD_PIN_RST, 1);
    sleep_ms(120);

    lcd_write_cmd(0x01u);
    sleep_ms(50);

    static const uint8_t pwr_a[] = {0x39, 0x2C, 0x00, 0x34, 0x02};
    lcd_write_cmd_data(0xCBu, pwr_a, sizeof(pwr_a));
    static const uint8_t pwr_b[] = {0x00, 0xC1, 0x30};
    lcd_write_cmd_data(0xCFu, pwr_b, sizeof(pwr_b));
    static const uint8_t drv_a[] = {0x85, 0x00, 0x78};
    lcd_write_cmd_data(0xE8u, drv_a, sizeof(drv_a));
    static const uint8_t drv_b[] = {0x00, 0x00};
    lcd_write_cmd_data(0xEAu, drv_b, sizeof(drv_b));
    static const uint8_t pwr_seq[] = {0x64, 0x03, 0x12, 0x81};
    lcd_write_cmd_data(0xEDu, pwr_seq, sizeof(pwr_seq));
    static const uint8_t pump[] = {0x20};
    lcd_write_cmd_data(0xF7u, pump, sizeof(pump));

    static const uint8_t pwr1[] = {0x23};
    lcd_write_cmd_data(0xC0u, pwr1, sizeof(pwr1));
    static const uint8_t pwr2[] = {0x10};
    lcd_write_cmd_data(0xC1u, pwr2, sizeof(pwr2));
    static const uint8_t vcom1[] = {0x3E, 0x28};
    lcd_write_cmd_data(0xC5u, vcom1, sizeof(vcom1));
    static const uint8_t vcom2[] = {0x86};
    lcd_write_cmd_data(0xC7u, vcom2, sizeof(vcom2));

    static const uint8_t madctl[] = {0x28};
    lcd_write_cmd_data(0x36u, madctl, sizeof(madctl));
    static const uint8_t pixfmt[] = {0x55};
    lcd_write_cmd_data(0x3Au, pixfmt, sizeof(pixfmt));
    static const uint8_t frmctr[] = {0x00, 0x18};
    lcd_write_cmd_data(0xB1u, frmctr, sizeof(frmctr));
    static const uint8_t dfunc[] = {0x08, 0x82, 0x27};
    lcd_write_cmd_data(0xB6u, dfunc, sizeof(dfunc));
    static const uint8_t gamma_dis[] = {0x00};
    lcd_write_cmd_data(0xF2u, gamma_dis, sizeof(gamma_dis));
    static const uint8_t gamma_set[] = {0x01};
    lcd_write_cmd_data(0x26u, gamma_set, sizeof(gamma_set));

    lcd_write_cmd(0x11u);
    sleep_ms(120);
    lcd_write_cmd(0x29u);

    spi_set_baudrate(LCD_SPI_INST, LCD_SPI_BAUD_FAST_HZ);
    ui_tft_clear(COLOR_BLACK);
    s_ui_initialized = false;
}

void ui_tft_fill_rect(uint16_t x, uint16_t y, uint16_t w, uint16_t h, uint16_t color) {
    if (x >= LCD_WIDTH || y >= LCD_HEIGHT || w == 0 || h == 0) return;
    if ((uint32_t)x + w > LCD_WIDTH)  w = (uint16_t)(LCD_WIDTH - x);
    if ((uint32_t)y + h > LCD_HEIGHT) h = (uint16_t)(LCD_HEIGHT - y);

    lcd_set_window(x, y, (uint16_t)(x + w - 1u), (uint16_t)(y + h - 1u));
    s_dma_fill_color = color;
    lcd_dma_transfer_16(&s_dma_fill_color, (uint32_t)w * (uint32_t)h, false);
}

void ui_tft_clear(uint16_t color) {
    ui_tft_fill_rect(0, 0, LCD_WIDTH, LCD_HEIGHT, color);
}

void ui_tft_draw_hline(uint16_t x, uint16_t y, uint16_t w, uint16_t color) {
    ui_tft_fill_rect(x, y, w, 1, color);
}

void ui_tft_draw_vline(uint16_t x, uint16_t y, uint16_t h, uint16_t color) {
    ui_tft_fill_rect(x, y, 1, h, color);
}

void ui_tft_draw_rect(uint16_t x, uint16_t y, uint16_t w, uint16_t h, uint16_t color) {
    if (w == 0 || h == 0) return;
    ui_tft_draw_hline(x, y, w, color);
    ui_tft_draw_hline(x, (uint16_t)(y + h - 1u), w, color);
    ui_tft_draw_vline(x, y, h, color);
    ui_tft_draw_vline((uint16_t)(x + w - 1u), y, h, color);
}

void ui_tft_draw_pixel(uint16_t x, uint16_t y, uint16_t color) {
    if (x >= LCD_WIDTH || y >= LCD_HEIGHT) return;
    lcd_set_window(x, y, x, y);
    uint8_t buf[2] = {(uint8_t)(color >> 8), (uint8_t)(color & 0xFFu)};
    lcd_write_data(buf, 2);
}

void ui_tft_blit_rgb565(uint16_t x, uint16_t y, uint16_t w, uint16_t h, const uint16_t *pixels) {
    if (pixels == NULL || x >= LCD_WIDTH || y >= LCD_HEIGHT || w == 0 || h == 0) return;
    if ((uint32_t)x + w > LCD_WIDTH || (uint32_t)y + h > LCD_HEIGHT) return;

    lcd_set_window(x, y, (uint16_t)(x + w - 1u), (uint16_t)(y + h - 1u));
    lcd_dma_transfer_16(pixels, (uint32_t)w * (uint32_t)h, true);
}

void ui_tft_draw_char(uint16_t x, uint16_t y, char c, uint16_t fg, uint16_t bg, uint8_t scale) {
    if (scale == 0) scale = 1;
    if (c < 0x20 || c > 0x7E) c = '?';

    uint16_t gw = (uint16_t)(6u * scale);
    uint16_t gh = (uint16_t)(7u * scale);
    if (x + gw > LCD_WIDTH || y + gh > LCD_HEIGHT) return;

    uint16_t row_buf[64];
    if (gw > 64u) return;

    const uint8_t *glyph = s_font5x7[(uint8_t)(c - 0x20)];
    lcd_set_window(x, y, (uint16_t)(x + gw - 1u), (uint16_t)(y + gh - 1u));
    spi_set_format(LCD_SPI_INST, 16, SPI_CPOL_0, SPI_CPHA_0, SPI_MSB_FIRST);
    lcd_dc_data();
    lcd_cs_low();

    for (uint8_t row = 0; row < 7u; row++) {
        uint16_t col_idx = 0;
        for (uint8_t col = 0; col < 5u; col++) {
            uint16_t px = ((glyph[col] >> row) & 1u) ? fg : bg;
            for (uint8_t sx = 0; sx < scale; sx++) {
                row_buf[col_idx++] = px;
            }
        }
        for (uint8_t sx = 0; sx < scale; sx++) {
            row_buf[col_idx++] = bg;
        }
        for (uint8_t sy = 0; sy < scale; sy++) {
            spi_write16_blocking(LCD_SPI_INST, row_buf, gw);
        }
    }

    lcd_cs_high();
    spi_set_format(LCD_SPI_INST, 8, SPI_CPOL_0, SPI_CPHA_0, SPI_MSB_FIRST);
}

void ui_tft_draw_text(uint16_t x, uint16_t y, const char *str, uint16_t fg, uint16_t bg, uint8_t scale) {
    if (str == NULL) return;
    if (scale == 0) scale = 1;
    uint16_t step = (uint16_t)(6u * scale);
    while (*str) {
        if (x + step > LCD_WIDTH) break;
        ui_tft_draw_char(x, y, *str++, fg, bg, scale);
        x = (uint16_t)(x + step);
    }
}

// -----------------------------------------------------------------------------
// Pedalboard Mode Rendering (Dirty-Rectangle)
// -----------------------------------------------------------------------------

static void draw_pedalboard_header(uint8_t preset, bool bypass, bool clip, const char *banner) {
    ui_tft_fill_rect(0, 0, LCD_WIDTH, 27, COLOR_NAVY);
    ui_tft_draw_hline(0, 27, LCD_WIDTH, COLOR_CYAN);

    if (banner != NULL && banner[0] != '\0') {
        ui_tft_fill_rect(4, 3, 168, 21, COLOR_DARKGREEN);
        ui_tft_draw_text(10, 6, banner, COLOR_WHITE, COLOR_DARKGREEN, 2);
    } else {
        ui_tft_draw_text(8, 6, "AUDIO JAMMERS", COLOR_WHITE, COLOR_NAVY, 2);
    }

    char pbuf[8];
    snprintf(pbuf, sizeof(pbuf), "P%u", (unsigned)((preset & 0x03u) + 1u));
    ui_tft_fill_rect(176, 4, 28, 19, COLOR_BLUE);
    ui_tft_draw_rect(176, 4, 28, 19, COLOR_CYAN);
    ui_tft_draw_text(184, 10, pbuf, COLOR_WHITE, COLOR_BLUE, 1);

    uint16_t byp_bg = bypass ? COLOR_YELLOW : COLOR_DARKGRAY;
    uint16_t byp_fg = bypass ? COLOR_BLACK  : COLOR_MIDGRAY;
    ui_tft_fill_rect(210, 4, 52, 19, byp_bg);
    ui_tft_draw_text(218, 10, "BYPASS", byp_fg, byp_bg, 1);

    uint16_t clp_bg = clip ? COLOR_RED : COLOR_DARKGRAY;
    uint16_t clp_fg = clip ? COLOR_WHITE : COLOR_MIDGRAY;
    ui_tft_fill_rect(268, 4, 44, 19, clp_bg);
    ui_tft_draw_text(278, 10, "CLIP", clp_fg, clp_bg, 1);
}

static void draw_stompbox_tile(uint8_t idx, bool active) {
    static const uint16_t k_tile_x[4] = {6u, 84u, 162u, 240u};
    static const char *const k_names[4] = {"DRIVE", "TREM", "DELAY", "PITCH"};
    static const uint16_t k_colors[4] = {COLOR_ORANGE, COLOR_CYAN, COLOR_GREEN, COLOR_MAGENTA};

    uint16_t x = k_tile_x[idx];
    uint16_t y = 32u;
    uint16_t w = 74u;
    uint16_t h = 68u;

    uint16_t bg     = active ? k_colors[idx] : COLOR_DARKGRAY;
    uint16_t fg     = active ? COLOR_BLACK   : COLOR_WHITE;
    uint16_t border = active ? COLOR_WHITE   : COLOR_MIDGRAY;

    ui_tft_fill_rect(x, y, w, h, bg);
    ui_tft_draw_rect(x, y, w, h, border);
    ui_tft_draw_rect((uint16_t)(x + 1u), (uint16_t)(y + 1u), (uint16_t)(w - 2u), (uint16_t)(h - 2u), border);

    ui_tft_draw_text((uint16_t)(x + 7u), (uint16_t)(y + 12u), k_names[idx], fg, bg, 2);

    uint16_t badge_bg = active ? COLOR_BLACK : COLOR_MIDGRAY;
    uint16_t badge_fg = active ? k_colors[idx] : COLOR_BLACK;
    ui_tft_fill_rect((uint16_t)(x + 19u), (uint16_t)(y + 42u), 36u, 16u, badge_bg);
    ui_tft_draw_text((uint16_t)(x + (active ? 31u : 28u)), (uint16_t)(y + 46u),
                     active ? "ON" : "OFF", badge_fg, badge_bg, 1);
}

static void draw_pot_gauge(uint8_t idx, int16_t pct) {
    static const char *const k_labels[3] = {"DRIVE/DEP", "RATE/TIME", "MIX/FDBK "};
    static const uint16_t k_bar_colors[3] = {COLOR_ORANGE, COLOR_CYAN, COLOR_GREEN};

    uint16_t y = (uint16_t)(108u + idx * 16u);
    ui_tft_draw_text(10, (uint16_t)(y + 3u), k_labels[idx], COLOR_WHITE, COLOR_BLACK, 1);

    const uint16_t bar_x = 76u;
    const uint16_t bar_w = 196u;
    const uint16_t bar_h = 12u;

    uint16_t fill_w = (uint16_t)(((uint32_t)pct * (bar_w - 2u)) / 100u);
    ui_tft_draw_rect(bar_x, y, bar_w, bar_h, COLOR_MIDGRAY);
    if (fill_w > 0u) {
        ui_tft_fill_rect((uint16_t)(bar_x + 1u), (uint16_t)(y + 1u), fill_w, (uint16_t)(bar_h - 2u),
                         k_bar_colors[idx]);
    }
    if (fill_w < (bar_w - 2u)) {
        ui_tft_fill_rect((uint16_t)(bar_x + 1u + fill_w), (uint16_t)(y + 1u),
                         (uint16_t)((bar_w - 2u) - fill_w), (uint16_t)(bar_h - 2u), COLOR_DARKGRAY);
    }

    char pct_str[6];
    snprintf(pct_str, sizeof(pct_str), "%3d%%", (int)pct);
    ui_tft_draw_text(278, (uint16_t)(y + 3u), pct_str, COLOR_WHITE, COLOR_BLACK, 1);
}

static void draw_scope_frame(uint8_t zoom) {
    ui_tft_draw_rect((uint16_t)(SCOPE_X - 1u), (uint16_t)(SCOPE_Y - 1u),
                     (uint16_t)(SCOPE_W + 2u), (uint16_t)(SCOPE_H + 2u), COLOR_MIDGRAY);
    char zbuf[12];
    snprintf(zbuf, sizeof(zbuf), "ZOOM:%ux", (unsigned)(zoom & 0x07u));
    ui_tft_draw_text(14, (uint16_t)(SCOPE_Y + 3u), zbuf, COLOR_CYAN, COLOR_BLACK, 1);
}

static void draw_scope_waveform(void) {
    // Map SCOPE_BUFFER_SIZE (160) samples onto SCOPE_W (300) columns in 4 DMA strips
    int16_t y_pts[SCOPE_W];
    const int32_t half_h = (int32_t)(SCOPE_H / 2u) - 2;

    for (uint16_t px = 0; px < SCOPE_W; px++) {
        uint16_t idx = (uint16_t)((px * (SCOPE_BUFFER_SIZE - 1u)) / (SCOPE_W - 1u));
        int32_t s = g_sys.scope_samples[idx];
        int32_t y_rel = (int32_t)(SCOPE_H / 2u) - ((s * half_h) >> 15);
        if (y_rel < 1) y_rel = 1;
        if (y_rel >= (int32_t)(SCOPE_H - 1u)) y_rel = (int32_t)(SCOPE_H - 2u);
        y_pts[px] = (int16_t)y_rel;
    }

    const int16_t center_y = (int16_t)(SCOPE_H / 2u);
    for (uint16_t strip = 0; strip < (SCOPE_H / SCOPE_STRIP_H); strip++) {
        int16_t y_base = (int16_t)(strip * SCOPE_STRIP_H);
        int16_t y_end  = (int16_t)(y_base + SCOPE_STRIP_H);

        // Clear strip background and draw center 0V reference line
        for (uint16_t r = 0; r < SCOPE_STRIP_H; r++) {
            uint16_t abs_y = (uint16_t)(y_base + r);
            uint16_t bg = (abs_y == (uint16_t)center_y) ? COLOR_DARKGRAY : COLOR_BLACK;
            uint16_t *row_ptr = &s_scope_strip[r * SCOPE_W];
            for (uint16_t c = 0; c < SCOPE_W; c++) {
                row_ptr[c] = bg;
            }
        }

        // Draw connected vertical span for each column
        for (uint16_t px = 0; px < SCOPE_W; px++) {
            int16_t y0 = y_pts[px];
            int16_t y1 = (px > 0u) ? y_pts[px - 1u] : y0;
            if (y0 > y1) {
                int16_t tmp = y0; y0 = y1; y1 = tmp;
            }
            if (y1 < y_base || y0 >= y_end) continue;
            if (y0 < y_base) y0 = y_base;
            if (y1 >= y_end) y1 = (int16_t)(y_end - 1);

            for (int16_t yy = y0; yy <= y1; yy++) {
                s_scope_strip[(yy - y_base) * SCOPE_W + px] = COLOR_GREEN;
            }
        }

        ui_tft_blit_rgb565(SCOPE_X, (uint16_t)(SCOPE_Y + y_base), SCOPE_W, SCOPE_STRIP_H, s_scope_strip);
    }

    char zbuf[8];
    snprintf(zbuf, sizeof(zbuf), "%ux", (unsigned)g_sys.scope_zoom);
    ui_tft_draw_text(14, (uint16_t)(SCOPE_Y + 3u), zbuf, COLOR_CYAN, COLOR_BLACK, 1);
}

static void render_pedalboard(bool full_redraw) {
    if (full_redraw) {
        ui_tft_clear(COLOR_BLACK);
        s_prev_effects = (uint8_t)(~g_sys.active_effects);
        s_prev_preset = 0xFFu;
        s_prev_zoom = 0u;
        s_prev_pot_pct[0] = -10;
        s_prev_pot_pct[1] = -10;
        s_prev_pot_pct[2] = -10;
        s_prev_banner[0] = '\x01'; // Force header redraw
    }

    const char *banner = keypad_get_banner_text();
    const char *banner_safe = (banner != NULL) ? banner : "";
    bool clip = g_sys.clip_detected;
    bool bypass = g_sys.bypass_all;
    uint8_t preset = g_sys.active_preset_slot;

    if (preset != s_prev_preset || bypass != s_prev_bypass || clip != s_prev_clip ||
        strcmp(banner_safe, s_prev_banner) != 0) {
        draw_pedalboard_header(preset, bypass, clip, banner);
        s_prev_preset = preset;
        s_prev_bypass = bypass;
        s_prev_clip = clip;
        snprintf(s_prev_banner, sizeof(s_prev_banner), "%s", banner_safe);
    }

    uint8_t fx = g_sys.active_effects;
    if (fx != s_prev_effects) {
        for (uint8_t i = 0; i < 4u; i++) {
            uint8_t bit = (uint8_t)(1u << i);
            if ((fx & bit) != (s_prev_effects & bit) || full_redraw) {
                draw_stompbox_tile(i, (fx & bit) != 0u);
            }
        }
        s_prev_effects = fx;
    }

    const uint16_t pots[3] = {
        g_sys.pot_drive_depth_q15, g_sys.pot_mod_rate_q15, g_sys.pot_mix_fb_q15
    };
    for (uint8_t i = 0; i < 3u; i++) {
        int16_t pct = (int16_t)(((uint32_t)pots[i] * 100u + 16383u) / 32767u);
        if (pct > 100) pct = 100;
        if (abs(pct - s_prev_pot_pct[i]) > 2 ||
            (pct == 0 && s_prev_pot_pct[i] != 0) ||
            (pct == 100 && s_prev_pot_pct[i] != 100)) {
            draw_pot_gauge(i, pct);
            s_prev_pot_pct[i] = pct;
        }
    }

    uint8_t zoom = g_sys.scope_zoom;
    if (zoom != s_prev_zoom) {
        draw_scope_frame(zoom);
        s_prev_zoom = zoom;
    }

    if (g_sys.scope_ready) {
        __dmb();
        draw_scope_waveform();
        __dmb();
        g_sys.scope_ready = false;
    }
}

// -----------------------------------------------------------------------------
// Chromatic Tuner Mode Rendering (Dirty-Rectangle)
// -----------------------------------------------------------------------------

static void draw_tuner_meter_static(void) {
    // Meter bar: x = 20..300 (w=280), y = 178..210 (h=32)
    ui_tft_fill_rect(20, 178, 280, 32, COLOR_DARKGRAY);
    ui_tft_draw_rect(20, 178, 280, 32, COLOR_MIDGRAY);

    // Center +/-3 cents green zone (center = 160, +/-8 px)
    ui_tft_fill_rect(152, 179, 17, 30, COLOR_DARKGREEN);
    ui_tft_draw_vline(160, 174, 40, COLOR_WHITE);

    ui_tft_draw_text(16, 218, "-50", COLOR_MIDGRAY, COLOR_BLACK, 1);
    ui_tft_draw_text(154, 218, "0", COLOR_GREEN, COLOR_BLACK, 1);
    ui_tft_draw_text(286, 218, "+50", COLOR_MIDGRAY, COLOR_BLACK, 1);
}

static void render_tuner(bool full_redraw) {
    if (full_redraw) {
        ui_tft_clear(COLOR_BLACK);
        ui_tft_fill_rect(0, 0, LCD_WIDTH, 28, COLOR_NAVY);
        ui_tft_draw_hline(0, 28, LCD_WIDTH, COLOR_CYAN);
        ui_tft_draw_text(14, 6, "CHROMATIC TUNER", COLOR_WHITE, COLOR_NAVY, 2);
        draw_tuner_meter_static();

        s_prev_note[0] = '\x01';
        s_prev_cents = 999;
        s_prev_freq_tenths = -1;
        s_prev_needle_x = -1;
    }

    bool valid = g_sys.tuner_signal_valid;
    int16_t cents = valid ? g_sys.cents_offset : 0;
    int16_t freq_tenths = valid ? (int16_t)(g_sys.detected_freq_hz * 10.0f + 0.5f) : 0;
    bool in_tune = valid && (abs((int)cents) <= 3);

    uint16_t note_color = COLOR_MIDGRAY;
    if (valid) {
        if (in_tune) note_color = COLOR_GREEN;
        else if (abs((int)cents) <= 15) note_color = COLOR_YELLOW;
        else note_color = COLOR_RED;
    }

    // Update note name (6x scale) if note or lock color changed
    if (strcmp(g_sys.note_name, s_prev_note) != 0 ||
        (valid && (abs((int)cents) <= 3) != (abs((int)s_prev_cents) <= 3)) ||
        full_redraw) {

        ui_tft_fill_rect(250, 5, 62, 18, in_tune ? COLOR_GREEN : COLOR_DARKGRAY);
        ui_tft_draw_text(260, 10, in_tune ? "LOCKED" : "TUNING",
                         in_tune ? COLOR_BLACK : COLOR_WHITE,
                         in_tune ? COLOR_GREEN : COLOR_DARKGRAY, 1);

        ui_tft_fill_rect(80, 44, 160, 50, COLOR_BLACK);
        size_t len = strlen(g_sys.note_name);
        uint16_t text_w = (uint16_t)(len * 36u);
        uint16_t nx = (uint16_t)((LCD_WIDTH - text_w) / 2u);
        ui_tft_draw_text(nx, 48, g_sys.note_name, note_color, COLOR_BLACK, 6);
        snprintf(s_prev_note, sizeof(s_prev_note), "%s", g_sys.note_name);
    }

    // Update frequency & cents text if changed
    if (freq_tenths != s_prev_freq_tenths || cents != s_prev_cents || full_redraw) {
        char fbuf[20];
        char cbuf[20];
        if (valid) {
            snprintf(fbuf, sizeof(fbuf), "  %3d.%d Hz  ", freq_tenths / 10, freq_tenths % 10);
            if (in_tune) {
                snprintf(cbuf, sizeof(cbuf), "   IN TUNE   ");
            } else {
                snprintf(cbuf, sizeof(cbuf), " %+3d cents   ", (int)cents);
            }
        } else {
            snprintf(fbuf, sizeof(fbuf), "  ---.- Hz   ");
            snprintf(cbuf, sizeof(cbuf), " PLAY STRING ");
        }

        ui_tft_draw_text(88, 108, fbuf, COLOR_CYAN, COLOR_BLACK, 2);
        ui_tft_draw_text(82, 138, cbuf, note_color, COLOR_BLACK, 2);

        s_prev_freq_tenths = freq_tenths;
    }

    // Update needle bar on cent-deviation meter
    int16_t needle_x = valid ? (int16_t)(160 + ((int32_t)cents * 134) / 50) : -1;
    if (needle_x != s_prev_needle_x || full_redraw) {
        if (s_prev_needle_x >= 22 && s_prev_needle_x <= 298) {
            uint16_t restore_bg = (s_prev_needle_x >= 152 && s_prev_needle_x <= 168)
                                  ? COLOR_DARKGREEN : COLOR_DARKGRAY;
            ui_tft_fill_rect((uint16_t)(s_prev_needle_x - 2), 180, 5, 28, restore_bg);
            ui_tft_draw_vline(160, 174, 40, COLOR_WHITE);
        }
        if (needle_x >= 22 && needle_x <= 298) {
            ui_tft_fill_rect((uint16_t)(needle_x - 2), 180, 5, 28, note_color);
        }
        s_prev_needle_x = needle_x;
    }

    s_prev_cents = cents;
}

void ui_tft_render(void) {
    bool tuner = g_sys.tuner_mode;
    bool full_redraw = (!s_ui_initialized) || (tuner != s_prev_tuner_mode);

    if (full_redraw) {
        s_ui_initialized = true;
        s_prev_tuner_mode = tuner;
    }

    if (tuner) {
        render_tuner(full_redraw);
    } else {
        render_pedalboard(full_redraw);
    }

    g_sys.ui_dirty = false;
}
