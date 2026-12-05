#include "keypad_controls.h"
#include "board_pins.h"
#include "system_state.h"
#include "pio_eeprom.h"
#include "hardware/gpio.h"
#include "hardware/timer.h"
#include "pico/stdlib.h"
#include <stdio.h>

static const uint8_t s_row_pins[KEYPAD_NUM_ROWS] = {
    KEYPAD_ROW0_PIN, KEYPAD_ROW1_PIN, KEYPAD_ROW2_PIN, KEYPAD_ROW3_PIN
};

static const uint8_t s_col_pins[KEYPAD_NUM_COLS] = {
    KEYPAD_COL0_PIN, KEYPAD_COL1_PIN, KEYPAD_COL2_PIN, KEYPAD_COL3_PIN
};

static uint8_t s_key_hist[16] = {0};
static uint16_t s_key_stable = 0;

static uint8_t s_sw_bypass_hist = 0;
static uint8_t s_sw_tuner_hist = 0;
static bool s_sw_bypass_prev = false;
static bool s_sw_tuner_prev = false;

static uint64_t s_last_tap_us = 0;
static char s_banner_text[24] = "";
static uint64_t s_banner_until_us = 0;

void keypad_controls_init(void) {
    for (int r = 0; r < KEYPAD_NUM_ROWS; r++) {
        gpio_init(s_row_pins[r]);
        gpio_set_dir(s_row_pins[r], GPIO_OUT);
        gpio_put(s_row_pins[r], 1); // Idle HIGH
    }

    // RP2350-E9 safe: active-low inputs using internal pull-up only (never pull-down)
    for (int c = 0; c < KEYPAD_NUM_COLS; c++) {
        gpio_init(s_col_pins[c]);
        gpio_set_dir(s_col_pins[c], GPIO_IN);
        gpio_pull_up(s_col_pins[c]);
    }

    gpio_init(SW_PIN_BYPASS);
    gpio_set_dir(SW_PIN_BYPASS, GPIO_IN);
    gpio_pull_up(SW_PIN_BYPASS);

    gpio_init(SW_PIN_TUNER);
    gpio_set_dir(SW_PIN_TUNER, GPIO_IN);
    gpio_pull_up(SW_PIN_TUNER);
}

uint16_t keypad_scan_raw(void) {
    uint16_t raw = 0;
    for (int r = 0; r < KEYPAD_NUM_ROWS; r++) {
        gpio_put(s_row_pins[r], 0);
        busy_wait_us(5);
        for (int c = 0; c < KEYPAD_NUM_COLS; c++) {
            if (!gpio_get(s_col_pins[c])) {
                raw |= (uint16_t)(1u << (r * KEYPAD_NUM_COLS + c));
            }
        }
        gpio_put(s_row_pins[r], 1);
    }
    return raw;
}

uint16_t keypad_poll_events(void) {
    uint16_t raw = keypad_scan_raw();
    uint16_t pressed_events = 0;

    for (int k = 0; k < 16; k++) {
        uint8_t bit = (uint8_t)((raw >> k) & 1u);
        s_key_hist[k] = (uint8_t)(((s_key_hist[k] << 1) | bit) & 0x07u);

        uint16_t mask = (uint16_t)(1u << k);
        if (s_key_hist[k] == 0x07u && !(s_key_stable & mask)) {
            s_key_stable |= mask;
            pressed_events |= mask;
        } else if (s_key_hist[k] == 0x00u && (s_key_stable & mask)) {
            s_key_stable &= (uint16_t)(~mask);
        }
    }
    return pressed_events;
}

bool keypad_is_bypass_switch_active(void) {
    return !gpio_get(SW_PIN_BYPASS);
}

bool keypad_is_tuner_switch_active(void) {
    return !gpio_get(SW_PIN_TUNER);
}

static void set_banner(const char *msg) {
    snprintf(s_banner_text, sizeof(s_banner_text), "%s", msg);
    s_banner_until_us = time_us_64() + 1500000ULL;
    g_sys.ui_dirty = true;
}

const char *keypad_get_banner_text(void) {
    if (s_banner_text[0] != '\0' && time_us_64() < s_banner_until_us) {
        return s_banner_text;
    }
    if (s_banner_text[0] != '\0') {
        s_banner_text[0] = '\0';
        g_sys.ui_dirty = true;
    }
    return NULL;
}

void keypad_controls_process(void) {
    uint16_t events = keypad_poll_events();

    for (int k = 0; k < 16; k++) {
        if (!(events & (1u << k))) continue;

        switch ((KeypadButton_t)k) {
        case KEY_FX_OVERDRIVE:
            g_sys.active_effects ^= FX_OVERDRIVE;
            g_sys.ui_dirty = true;
            break;
        case KEY_FX_TREMOLO:
            g_sys.active_effects ^= FX_TREMOLO;
            g_sys.ui_dirty = true;
            break;
        case KEY_FX_DELAY:
            g_sys.active_effects ^= FX_DELAY;
            g_sys.ui_dirty = true;
            break;
        case KEY_FX_PITCH_MOD:
            g_sys.active_effects ^= FX_PITCH_MOD;
            g_sys.ui_dirty = true;
            break;

        case KEY_LOAD_PRESET_0:
        case KEY_LOAD_PRESET_1:
        case KEY_LOAD_PRESET_2:
        case KEY_LOAD_PRESET_3: {
            uint8_t slot = (uint8_t)(k - KEY_LOAD_PRESET_0);
            PedalPreset_t preset;
            if (pio_eeprom_load_preset(slot, &preset)) {
                g_sys.active_effects = preset.effects_mask;
                g_sys.tap_delay_samples = preset.tap_delay_samples;
                g_sys.active_preset_slot = slot;
                char msg[24];
                snprintf(msg, sizeof(msg), "LOADED P%u", (unsigned)(slot + 1u));
                set_banner(msg);
            } else {
                set_banner("LOAD ERR");
            }
            break;
        }

        case KEY_SAVE_PRESET_0:
        case KEY_SAVE_PRESET_1:
        case KEY_SAVE_PRESET_2:
        case KEY_SAVE_PRESET_3: {
            uint8_t slot = (uint8_t)(k - KEY_SAVE_PRESET_0);
            PedalPreset_t preset = {
                .magic = PRESET_MAGIC,
                .effects_mask = g_sys.active_effects,
                .version = 1,
                .pot1_q15 = g_sys.pot_drive_depth_q15,
                .pot2_q15 = g_sys.pot_mod_rate_q15,
                .pot3_q15 = g_sys.pot_mix_fb_q15,
                .pot4_q15 = g_sys.pot_master_vol_q15,
                .tap_delay_samples = g_sys.tap_delay_samples,
                .reserved = 0,
                .crc8 = 0
            };
            if (pio_eeprom_save_preset(slot, &preset)) {
                g_sys.active_preset_slot = slot;
                char msg[24];
                snprintf(msg, sizeof(msg), "SAVED P%u", (unsigned)(slot + 1u));
                set_banner(msg);
            } else {
                set_banner("SAVE ERR");
            }
            break;
        }

        case KEY_TOGGLE_TUNER:
            g_sys.tuner_mode = !g_sys.tuner_mode;
            g_sys.tuner_ready = false;
            g_sys.ui_dirty = true;
            break;

        case KEY_BYPASS_ALL:
            g_sys.bypass_all = !g_sys.bypass_all;
            g_sys.ui_dirty = true;
            break;

        case KEY_TAP_TEMPO: {
            uint64_t now = time_us_64();
            if (s_last_tap_us != 0) {
                uint64_t dt_us = now - s_last_tap_us;
                if (dt_us >= 150000ULL && dt_us <= 650000ULL) {
                    uint32_t samples = (uint32_t)((dt_us * AUDIO_SAMPLE_RATE_HZ) / 1000000ULL);
                    if (samples < 1200u) samples = 1200u;
                    if (samples > 16380u) samples = 16380u;
                    g_sys.tap_delay_samples = (uint16_t)samples;
                    char msg[24];
                    snprintf(msg, sizeof(msg), "TAP %ums", (unsigned)(dt_us / 1000ULL));
                    set_banner(msg);
                }
            }
            s_last_tap_us = now;
            break;
        }

        case KEY_SCOPE_ZOOM:
            if (g_sys.scope_zoom == 1u) {
                g_sys.scope_zoom = 2u;
            } else if (g_sys.scope_zoom == 2u) {
                g_sys.scope_zoom = 4u;
            } else {
                g_sys.scope_zoom = 1u;
            }
            g_sys.ui_dirty = true;
            break;
        }
    }

    // Optional physical toggle switches (edge-triggered so keypad toggles also remain usable)
    s_sw_bypass_hist = (uint8_t)(((s_sw_bypass_hist << 1) | (keypad_is_bypass_switch_active() ? 1u : 0u)) & 0x07u);
    if (s_sw_bypass_hist == 0x07u && !s_sw_bypass_prev) {
        s_sw_bypass_prev = true;
        g_sys.bypass_all = true;
        g_sys.ui_dirty = true;
    } else if (s_sw_bypass_hist == 0x00u && s_sw_bypass_prev) {
        s_sw_bypass_prev = false;
        g_sys.bypass_all = false;
        g_sys.ui_dirty = true;
    }

    s_sw_tuner_hist = (uint8_t)(((s_sw_tuner_hist << 1) | (keypad_is_tuner_switch_active() ? 1u : 0u)) & 0x07u);
    if (s_sw_tuner_hist == 0x07u && !s_sw_tuner_prev) {
        s_sw_tuner_prev = true;
        g_sys.tuner_mode = true;
        g_sys.tuner_ready = false;
        g_sys.ui_dirty = true;
    } else if (s_sw_tuner_hist == 0x00u && s_sw_tuner_prev) {
        s_sw_tuner_prev = false;
        g_sys.tuner_mode = false;
        g_sys.ui_dirty = true;
    }
}
