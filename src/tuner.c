#include "tuner.h"
#include "board_pins.h"
#include "system_state.h"
#include "hardware/gpio.h"
#include "hardware/sync.h"
#include <math.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

#define YIN_MIN_LAG         34u
#define YIN_MAX_LAG         340u
#define YIN_INT_WINDOW      512u
#define YIN_NOISE_GATE_AVG  350u
#define YIN_THRESH_PRIMARY  0.15f
#define YIN_THRESH_FALLBACK 0.35f

static float s_cmndf[YIN_MAX_LAG + 1u];

void tuner_init(void) {
    gpio_put(LED_PIN_TUNER_LOCK, 0);
    g_sys.detected_freq_hz = 0.0f;
    snprintf(g_sys.note_name, sizeof(g_sys.note_name), "---");
    g_sys.cents_offset = 0;
    g_sys.tuner_signal_valid = false;
}

static void tuner_clear_result(void) {
    g_sys.detected_freq_hz = 0.0f;
    snprintf(g_sys.note_name, sizeof(g_sys.note_name), "---");
    g_sys.cents_offset = 0;
    g_sys.tuner_signal_valid = false;
    gpio_put(LED_PIN_TUNER_LOCK, 0);
}

void tuner_process_if_ready(void) {
    if (!g_sys.tuner_mode) {
        if (g_sys.tuner_signal_valid) {
            tuner_clear_result();
        } else {
            gpio_put(LED_PIN_TUNER_LOCK, 0);
        }
        return;
    }

    if (!g_sys.tuner_ready) {
        return;
    }

    __dmb();

    // 1. Noise gate over all 1024 captured samples
    uint32_t abs_sum = 0;
    for (uint32_t i = 0; i < TUNER_WINDOW_SIZE; i++) {
        int32_t s = g_sys.tuner_samples[i];
        abs_sum += (uint32_t)((s < 0) ? -s : s);
    }
    uint32_t mean_abs = abs_sum / TUNER_WINDOW_SIZE;
    if (mean_abs < YIN_NOISE_GATE_AVG) {
        tuner_clear_result();
        g_sys.ui_dirty = true;
        __dmb();
        g_sys.tuner_ready = false;
        return;
    }

    // 2. YIN difference function & CMNDF across lags [1..YIN_MAX_LAG]
    s_cmndf[0] = 1.0f;
    float running_sum = 0.0f;

    for (uint32_t tau = 1u; tau <= YIN_MAX_LAG; tau++) {
        uint64_t diff_sq = 0;
        for (uint32_t j = 0; j < YIN_INT_WINDOW; j++) {
            int32_t delta = (int32_t)g_sys.tuner_samples[j] - (int32_t)g_sys.tuner_samples[j + tau];
            diff_sq += (uint64_t)((int64_t)delta * (int64_t)delta);
        }
        float d = (float)diff_sq;
        running_sum += d;
        s_cmndf[tau] = (running_sum > 0.0f) ? ((d * (float)tau) / running_sum) : 1.0f;
    }

    // 3. Absolute threshold search in [YIN_MIN_LAG..YIN_MAX_LAG]
    uint32_t tau_est = 0;
    for (uint32_t tau = YIN_MIN_LAG; tau <= YIN_MAX_LAG; tau++) {
        if (s_cmndf[tau] < YIN_THRESH_PRIMARY) {
            while ((tau + 1u) <= YIN_MAX_LAG && s_cmndf[tau + 1u] < s_cmndf[tau]) {
                tau++;
            }
            tau_est = tau;
            break;
        }
    }

    // Fallback to global minimum if < 0.35
    if (tau_est == 0u) {
        uint32_t best_tau = YIN_MIN_LAG;
        float best_val = s_cmndf[YIN_MIN_LAG];
        for (uint32_t tau = YIN_MIN_LAG + 1u; tau <= YIN_MAX_LAG; tau++) {
            if (s_cmndf[tau] < best_val) {
                best_val = s_cmndf[tau];
                best_tau = tau;
            }
        }
        if (best_val < YIN_THRESH_FALLBACK) {
            tau_est = best_tau;
        }
    }

    if (tau_est == 0u) {
        tuner_clear_result();
        g_sys.ui_dirty = true;
        __dmb();
        g_sys.tuner_ready = false;
        return;
    }

    // 4. Parabolic interpolation for sub-sample lag accuracy
    float tau_hat = (float)tau_est;
    if (tau_est > YIN_MIN_LAG && tau_est < YIN_MAX_LAG) {
        float y0 = s_cmndf[tau_est - 1u];
        float y1 = s_cmndf[tau_est];
        float y2 = s_cmndf[tau_est + 1u];
        float denom = 2.0f * (y0 - 2.0f * y1 + y2);
        if (fabsf(denom) > 1e-9f) {
            float shift = (y0 - y2) / denom;
            if (shift > 0.5f) shift = 0.5f;
            if (shift < -0.5f) shift = -0.5f;
            tau_hat += shift;
        }
    }

    float freq_hz = (float)AUDIO_SAMPLE_RATE_HZ / tau_hat;

    // 5. Note name & cents offset mapping
    static const char *const k_note_names[12] = {
        "C", "C#", "D", "D#", "E", "F", "F#", "G", "G#", "A", "A#", "B"
    };

    float midi_f = 69.0f + 12.0f * log2f(freq_hz / 440.0f);
    int midi = (int)lroundf(midi_f);
    int16_t cents = (int16_t)lroundf((midi_f - (float)midi) * 100.0f);
    if (cents > 50) cents = 50;
    if (cents < -50) cents = -50;

    int note_idx = ((midi % 12) + 12) % 12;
    int octave = (midi / 12) - 1;
    if (octave < 0) octave = 0;
    if (octave > 9) octave = 9;

    g_sys.detected_freq_hz = freq_hz;
    snprintf(g_sys.note_name, sizeof(g_sys.note_name), "%s%d", k_note_names[note_idx], octave);
    g_sys.cents_offset = cents;
    g_sys.tuner_signal_valid = true;
    g_sys.ui_dirty = true;

    gpio_put(LED_PIN_TUNER_LOCK, (abs((int)cents) <= 3) ? 1 : 0);

    __dmb();
    g_sys.tuner_ready = false;
}
