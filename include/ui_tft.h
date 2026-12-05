#ifndef UI_TFT_H
#define UI_TFT_H

#include <stdint.h>
#include <stdbool.h>

// Standard RGB565 colors
#define COLOR_BLACK     0x0000u
#define COLOR_WHITE     0xFFFFu
#define COLOR_RED       0xF800u
#define COLOR_GREEN     0x07E0u
#define COLOR_BLUE      0x001Fu
#define COLOR_CYAN      0x07FFu
#define COLOR_MAGENTA   0xF81Fu
#define COLOR_YELLOW    0xFFE0u
#define COLOR_ORANGE    0xFD20u
#define COLOR_DARKGRAY  0x2104u
#define COLOR_MIDGRAY   0x632Cu
#define COLOR_NAVY      0x0010u
#define COLOR_DARKGREEN 0x03E0u

/**
 * @brief Initialize SPI0 + ILI9341 TFT LCD (320x240 landscape) and claim DMA_CH_LCD_SPI_TX.
 */
void ui_tft_init(void);

/**
 * @brief Low-level ILI9341 drawing primitives.
 */
void ui_tft_clear(uint16_t color);
void ui_tft_fill_rect(uint16_t x, uint16_t y, uint16_t w, uint16_t h, uint16_t color);
void ui_tft_draw_rect(uint16_t x, uint16_t y, uint16_t w, uint16_t h, uint16_t color);
void ui_tft_draw_hline(uint16_t x, uint16_t y, uint16_t w, uint16_t color);
void ui_tft_draw_vline(uint16_t x, uint16_t y, uint16_t h, uint16_t color);
void ui_tft_draw_pixel(uint16_t x, uint16_t y, uint16_t color);
void ui_tft_draw_char(uint16_t x, uint16_t y, char c, uint16_t fg, uint16_t bg, uint8_t scale);
void ui_tft_draw_text(uint16_t x, uint16_t y, const char *str, uint16_t fg, uint16_t bg, uint8_t scale);
void ui_tft_blit_rgb565(uint16_t x, uint16_t y, uint16_t w, uint16_t h, const uint16_t *pixels);

/**
 * @brief Render Pedalboard / Tuner dirty-rectangle UI from g_sys.
 */
void ui_tft_render(void);

#endif // UI_TFT_H
