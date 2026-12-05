#include "board_pins.h"
#include "system_state.h"
#include "adc_input.h"
#include "dac_i2c.h"
#include "dsp_effects.h"
#include "tuner.h"
#include "pio_eeprom.h"
#include "keypad_controls.h"
#include "ui_tft.h"
#include "hardware/gpio.h"
#include "hardware/timer.h"
#include "pico/multicore.h"
#include "pico/stdlib.h"
#include <stdio.h>

SystemState_t g_sys = {
    .active_effects = 0,
    .bypass_all = false,
    .tuner_mode = false,
    .active_preset_slot = 0,
    .scope_zoom = 1,
    .pot_drive_depth_q15 = 16384,
    .pot_mod_rate_q15 = 16384,
    .pot_mix_fb_q15 = 16384,
    .pot_master_vol_q15 = 32767,
    .tap_delay_samples = 0,
    .scope_ready = false,
    .input_peak_abs = 0,
    .clip_detected = false,
    .tuner_ready = false,
    .detected_freq_hz = 0.0f,
    .note_name = "---",
    .cents_offset = 0,
    .tuner_signal_valid = false,
    .ui_dirty = true
};

static void init_status_leds(void) {
    const uint pins[4] = {
        LED_PIN_CLIP, LED_PIN_AUDIO_LOAD, LED_PIN_TUNER_LOCK, LED_PIN_HEARTBEAT
    };
    for (int i = 0; i < 4; i++) {
        gpio_init(pins[i]);
        gpio_set_dir(pins[i], GPIO_OUT);
        gpio_put(pins[i], 0);
    }
}

static void core1_audio_entry(void) {
    // Core 1 exclusively owns ADC, i2c0 (AD5693R), DMA0/1, and DMA_IRQ_0.
    // Never call printf(), SPI0, PIO0, or blocking delays here.
    (void)dac_i2c_init();
    dsp_effects_init();
    adc_input_init();

    multicore_fifo_push_blocking(1u);

    int16_t out_block[AUDIO_BLOCK_SIZE];

    while (true) {
        const uint16_t *in_block = adc_input_acquire_block();

        gpio_put(LED_PIN_AUDIO_LOAD, 1);
        dsp_effects_process_block(in_block, out_block, AUDIO_BLOCK_SIZE);
        gpio_put(LED_PIN_AUDIO_LOAD, 0);

        // Synchronous 24 kHz pacing across 64 samples (40 us/step fits cleanly in 2667 us block)
        uint64_t next_dac_us = time_us_64();
        for (uint32_t i = 0; i < AUDIO_BLOCK_SIZE; i++) {
            while (time_us_64() < next_dac_us) {
                tight_loop_contents();
            }
            dac_i2c_write_sample(out_block[i]);
            next_dac_us += 40ULL;
        }
    }
}

int main(void) {
    stdio_init_all();
    init_status_leds();

    printf("\nAudio Jammers RP2350B Booting...\n");

    if (pio_eeprom_init()) {
        pio_eeprom_init_defaults_if_blank();
        PedalPreset_t boot_preset;
        if (pio_eeprom_load_preset(0u, &boot_preset)) {
            g_sys.active_effects = boot_preset.effects_mask;
            g_sys.tap_delay_samples = boot_preset.tap_delay_samples;
            g_sys.active_preset_slot = 0u;
        }
    } else {
        printf("WARN: pio_eeprom_init failed\n");
    }

    keypad_controls_init();
    tuner_init();
    ui_tft_init();

    multicore_launch_core1(core1_audio_entry);
    (void)multicore_fifo_pop_blocking();
    printf("Core 1 Audio Engine active (24 kHz, Q15 DSP).\n");

    uint64_t next_keypad_us = time_us_64();
    uint64_t next_ui_us = next_keypad_us;
    uint64_t next_hb_us = next_keypad_us + 250000ULL;

    while (true) {
        uint64_t now = time_us_64();

        if (now >= next_keypad_us) {
            next_keypad_us = now + 10000ULL; // 10 ms scan (30 ms 3-sample debounce)
            keypad_controls_process();
        }

        tuner_process_if_ready();

        if (g_sys.ui_dirty || g_sys.scope_ready || now >= next_ui_us) {
            if (now >= next_ui_us || g_sys.ui_dirty) {
                next_ui_us = now + 33000ULL; // ~30 FPS UI ceiling
                ui_tft_render();
            }
        }

        if (now >= next_hb_us) {
            next_hb_us = now + 250000ULL; // 2 Hz Core 0 heartbeat
            gpio_xor_mask(1u << LED_PIN_HEARTBEAT);
        }

        sleep_ms(1);
    }

    return 0;
}
