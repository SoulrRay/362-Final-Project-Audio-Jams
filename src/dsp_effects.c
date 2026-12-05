#include "dsp_effects.h"
#include "board_pins.h"
#include "system_state.h"
#include "hardware/gpio.h"
#include "hardware/sync.h"
#include <string.h>

// 256-entry unipolar shifted sine LUT [0..32767]: (1 + sin(2*pi*i/256)) / 2
static const int16_t s_unipolar_sin_lut[256] = {
    16384, 16786, 17187, 17589, 17989, 18389, 18788, 19185,
    19580, 19973, 20364, 20753, 21139, 21523, 21903, 22280,
    22653, 23023, 23388, 23750, 24107, 24459, 24806, 25149,
    25486, 25817, 26143, 26463, 26777, 27085, 27386, 27681,
    27968, 28249, 28523, 28789, 29048, 29299, 29543, 29778,
    30006, 30225, 30436, 30638, 30832, 31018, 31194, 31361,
    31520, 31669, 31809, 31940, 32061, 32173, 32276, 32369,
    32452, 32526, 32590, 32644, 32688, 32723, 32747, 32762,
    32767, 32762, 32747, 32723, 32688, 32644, 32590, 32526,
    32452, 32369, 32276, 32173, 32061, 31940, 31809, 31669,
    31520, 31361, 31194, 31018, 30832, 30638, 30436, 30225,
    30006, 29778, 29543, 29299, 29048, 28789, 28523, 28249,
    27968, 27681, 27386, 27085, 26777, 26463, 26143, 25817,
    25486, 25149, 24806, 24459, 24107, 23750, 23388, 23023,
    22653, 22280, 21903, 21523, 21139, 20753, 20364, 19973,
    19580, 19185, 18788, 18389, 17989, 17589, 17187, 16786,
    16384, 15981, 15580, 15178, 14778, 14378, 13979, 13582,
    13187, 12794, 12403, 12014, 11628, 11244, 10864, 10487,
    10114,  9744,  9379,  9017,  8660,  8308,  7961,  7618,
     7281,  6950,  6624,  6304,  5990,  5682,  5381,  5086,
     4799,  4518,  4244,  3978,  3719,  3468,  3224,  2989,
     2761,  2542,  2331,  2129,  1935,  1749,  1573,  1406,
     1247,  1098,   958,   827,   706,   594,   491,   398,
      315,   241,   177,   123,    79,    44,    20,     5,
        0,     5,    20,    44,    79,   123,   177,   241,
      315,   398,   491,   594,   706,   827,   958,  1098,
     1247,  1406,  1573,  1749,  1935,  2129,  2331,  2542,
     2761,  2989,  3224,  3468,  3719,  3978,  4244,  4518,
     4799,  5086,  5381,  5682,  5990,  6304,  6624,  6950,
     7281,  7618,  7961,  8308,  8660,  9017,  9379,  9744,
    10114, 10487, 10864, 11244, 11628, 12014, 12403, 12794,
    13187, 13582, 13979, 14378, 14778, 15178, 15580, 15981
};

static int16_t s_vib_buf[512];
static int16_t s_delay_buf[16384];

static uint32_t s_vib_w = 0;
static uint32_t s_delay_w = 0;
static uint32_t s_trem_phase = 0;
static uint32_t s_vib_phase = 0;

static int32_t s_dc_x_prev = 0;
static int32_t s_dc_y_q8 = 0;

static uint16_t s_tuner_idx = 0;
static uint16_t s_scope_idx = 0;
static uint8_t  s_scope_decim = 0;
static uint16_t s_clip_hold_blocks = 0;

static inline int32_t clamp_s16(int32_t v) {
    if (v > 32767) return 32767;
    if (v < -32768) return -32768;
    return v;
}

void dsp_effects_init(void) {
    memset(s_vib_buf, 0, sizeof(s_vib_buf));
    memset(s_delay_buf, 0, sizeof(s_delay_buf));
    s_vib_w = 0;
    s_delay_w = 0;
    s_trem_phase = 0;
    s_vib_phase = 0;
    s_dc_x_prev = 0;
    s_dc_y_q8 = 0;
    s_tuner_idx = 0;
    s_scope_idx = 0;
    s_scope_decim = 0;
    s_clip_hold_blocks = 0;
}

void dsp_effects_process_block(const uint16_t *adc_raw, int16_t *dac_out, uint32_t count) {
    const uint8_t  fx_mask     = g_sys.active_effects;
    const bool     bypass      = g_sys.bypass_all;
    const bool     tuner       = g_sys.tuner_mode;
    const uint16_t pot1_q15    = g_sys.pot_drive_depth_q15;
    const uint16_t pot2_q15    = g_sys.pot_mod_rate_q15;
    const uint16_t pot3_q15    = g_sys.pot_mix_fb_q15;
    const uint16_t pot4_q15    = g_sys.pot_master_vol_q15;
    const uint16_t tap_samples = g_sys.tap_delay_samples;
    uint8_t        zoom        = g_sys.scope_zoom;
    if (zoom != 1u && zoom != 2u && zoom != 4u) zoom = 1u;

    // Precompute block-rate effect parameters
    const int32_t  od_gain_q8    = 256 + (((int32_t)pot1_q15 * 2816) >> 15); // [1.0..12.0] in Q8.8
    const uint32_t trem_inc      = 178957u + (uint32_t)(((uint64_t)pot2_q15 * 1968527ULL) >> 15); // 1..12 Hz
    const int32_t  trem_depth    = (int32_t)pot3_q15;
    const uint32_t vib_inc       = 536871u + (uint32_t)(((uint64_t)pot2_q15 * 715828ULL) >> 15);  // 3..7 Hz
    const uint32_t delay_len     = (tap_samples >= 1200u && tap_samples <= 16380u)
                                   ? (uint32_t)tap_samples
                                   : (1200u + (((uint32_t)pot2_q15 * 15180u) >> 15));
    const int32_t  delay_fb_q15  = ((int32_t)pot3_q15 * 25559) >> 15; // <= 0.78
    const int32_t  delay_mix_q15 = (int32_t)pot3_q15;

    uint16_t block_peak = 0;
    bool block_clip = false;

    for (uint32_t i = 0; i < count; i++) {
        uint16_t raw = adc_raw[i] & 0x0FFFu;
        if (raw < AUDIO_CLIP_LOW_THRESH || raw > AUDIO_CLIP_HIGH_THRESH) {
            block_clip = true;
        }

        // Convert 12-bit unsigned [0..4095] to signed 16-bit
        int32_t x = ((int32_t)raw - AUDIO_ADC_MIDPOINT) << 4;

        // Digital DC blocker: y[n] = x[n] - x[n-1] + (255/256)*y[n-1] (Q8 accumulator)
        int32_t diff = x - s_dc_x_prev;
        s_dc_x_prev = x;
        s_dc_y_q8 = (diff << 8) + ((s_dc_y_q8 * 255) >> 8);
        int32_t y = clamp_s16(s_dc_y_q8 >> 8);

        int32_t abs_y = (y < 0) ? -y : y;
        if ((uint16_t)abs_y > block_peak) {
            block_peak = (uint16_t)abs_y;
        }

        if (tuner) {
            if (!g_sys.tuner_ready) {
                g_sys.tuner_samples[s_tuner_idx++] = (int16_t)y;
                if (s_tuner_idx >= TUNER_WINDOW_SIZE) {
                    s_tuner_idx = 0;
                    __dmb();
                    g_sys.tuner_ready = true;
                }
            }
            dac_out[i] = 0;
            continue;
        }
        s_tuner_idx = 0;

        if (!bypass) {
            // Effect 1: Overdrive (cubic soft clipper)
            if (fx_mask & FX_OVERDRIVE) {
                int32_t u = clamp_s16((y * od_gain_q8) >> 8);
                int32_t u2_q15 = (u * u) >> 15;
                int32_t u3_q15 = (u2_q15 * u) >> 15;
                int32_t od = u - (u3_q15 / 3);
                y = clamp_s16((od * 3) >> 1);
            }

            // Effect 2: Tremolo (LFO amplitude modulation)
            if (fx_mask & FX_TREMOLO) {
                int32_t lfo = s_unipolar_sin_lut[s_trem_phase >> 24];
                int32_t mod_gain = 32767 - ((trem_depth * lfo) >> 15);
                y = (y * mod_gain) >> 15;
                s_trem_phase += trem_inc;
            }

            // Effect 3: Pitch-Modulation / Vibrato (fractional delay line)
            if (fx_mask & FX_PITCH_MOD) {
                s_vib_buf[s_vib_w] = (int16_t)y;
                uint64_t lfo_u = (uint64_t)s_unipolar_sin_lut[s_vib_phase >> 24];
                uint64_t mod_q30 = lfo_u * (uint64_t)pot1_q15;
                uint32_t delay_q16 = (24u << 16) + (uint32_t)((mod_q30 * (216ULL << 16)) >> 30);
                uint32_t k = delay_q16 >> 16;
                int32_t alpha = (int32_t)((delay_q16 >> 8) & 0xFFu);

                int32_t s0 = s_vib_buf[(s_vib_w - k) & 0x1FFu];
                int32_t s1 = s_vib_buf[(s_vib_w - k - 1u) & 0x1FFu];
                y = s0 + ((alpha * (s1 - s0)) >> 8);

                s_vib_w = (s_vib_w + 1u) & 0x1FFu;
                s_vib_phase += vib_inc;
            }

            // Effect 4: Delay / Echo (682 ms max ring buffer)
            if (fx_mask & FX_DELAY) {
                int32_t d = s_delay_buf[(s_delay_w - delay_len) & 0x3FFFu];
                s_delay_buf[s_delay_w] = (int16_t)clamp_s16(y + ((delay_fb_q15 * d) >> 15));
                y = clamp_s16(y + ((delay_mix_q15 * d) >> 15));
                s_delay_w = (s_delay_w + 1u) & 0x3FFFu;
            }

            // Master output volume (Q15)
            y = (y * (int32_t)pot4_q15) >> 15;
        }

        int16_t out_s16 = (int16_t)clamp_s16(y);
        dac_out[i] = out_s16;

        // Export oscilloscope snapshot when Core 0 is ready
        if (!g_sys.scope_ready) {
            if (s_scope_decim == 0u) {
                g_sys.scope_samples[s_scope_idx++] = out_s16;
                if (s_scope_idx >= SCOPE_BUFFER_SIZE) {
                    s_scope_idx = 0;
                    __dmb();
                    g_sys.scope_ready = true;
                }
            }
            s_scope_decim++;
            if (s_scope_decim >= zoom) {
                s_scope_decim = 0u;
            }
        }
    }

    // Smooth peak meter decay & clip LED latch (~200 ms = 75 blocks)
    uint16_t prev_peak = g_sys.input_peak_abs;
    uint16_t decayed = (uint16_t)((prev_peak * 7u) >> 3);
    g_sys.input_peak_abs = (block_peak > decayed) ? block_peak : decayed;

    if (block_clip) {
        s_clip_hold_blocks = 75u;
        gpio_put(LED_PIN_CLIP, 1);
        g_sys.clip_detected = true;
    } else if (s_clip_hold_blocks > 0u) {
        s_clip_hold_blocks--;
        if (s_clip_hold_blocks == 0u) {
            gpio_put(LED_PIN_CLIP, 0);
            g_sys.clip_detected = false;
        }
    }
}
