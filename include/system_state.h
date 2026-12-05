#ifndef SYSTEM_STATE_H
#define SYSTEM_STATE_H

#include <stdint.h>
#include <stdbool.h>

#define AUDIO_BLOCK_SIZE        64      // 2.67 ms per block at 24 kHz
#define SCOPE_BUFFER_SIZE       160     // Oscilloscope width on TFT LCD
#define TUNER_WINDOW_SIZE       1024    // 42.7 ms at 24 kHz (>= 3.5 cycles of low E2)

#define FX_OVERDRIVE            (1u << 0)
#define FX_TREMOLO              (1u << 1)
#define FX_DELAY                (1u << 2)
#define FX_PITCH_MOD            (1u << 3)

#define PRESET_MAGIC            0xA55A

typedef struct {
    // Control state (Written by Core 0, Read by Core 1)
    volatile uint8_t  active_effects;     // Bitmask of FX_* flags
    volatile bool     bypass_all;         // True = dry pass-through
    volatile bool     tuner_mode;         // True = mute effects, feed tuner_samples
    volatile uint8_t  active_preset_slot; // 0..3
    volatile uint8_t  scope_zoom;         // 1, 2, or 4 horizontal stride

    // Smoothed Q15 control parameters [0..32767] (Written by Core 1 ADC burst, Read by Core 0 & 1)
    // Using uint16_t Q15 avoids floating-point ops on Core 1 (Hazard3 RISC-V safe)
    volatile uint16_t pot_drive_depth_q15;  // Pot 1: Overdrive Gain / Pitch-Mod Depth
    volatile uint16_t pot_mod_rate_q15;     // Pot 2: Tremolo Rate / Delay Time
    volatile uint16_t pot_mix_fb_q15;       // Pot 3: Wet-Dry Mix / Delay Feedback
    volatile uint16_t pot_master_vol_q15;   // Pot 4: Master Output Volume (default 32767 if unused)
    volatile uint16_t tap_delay_samples;    // Non-zero overrides delay time from Tap Tempo

    // Telemetry & Scope Snapshot (Core 1 writes when scope_ready == false, sets true; Core 0 clears)
    int16_t           scope_samples[SCOPE_BUFFER_SIZE];
    volatile bool     scope_ready;
    volatile uint16_t input_peak_abs;       // [0..32767] for clipping / VU bar
    volatile bool     clip_detected;

    // Tuner Capture Snapshot (Core 1 fills when tuner_mode && !tuner_ready, sets true; Core 0 clears)
    int16_t           tuner_samples[TUNER_WINDOW_SIZE];
    volatile bool     tuner_ready;

    // Chromatic Tuner Results (Written & Read by Core 0)
    float             detected_freq_hz;
    char              note_name[4];         // e.g., "E2 ", "A#2", "D3 ", "---"
    int16_t           cents_offset;         // [-50..+50]
    bool              tuner_signal_valid;
    bool              ui_dirty;             // Forces redraw of non-scope UI regions
} SystemState_t;

// 16-byte packed struct stored in 24AA32AF EEPROM (fits cleanly inside 32-byte page)
typedef struct __attribute__((packed)) {
    uint16_t magic;             // Must equal PRESET_MAGIC (0xA55A)
    uint8_t  effects_mask;      // Bitmask of FX_*
    uint8_t  version;           // Struct version = 1
    uint16_t pot1_q15;
    uint16_t pot2_q15;
    uint16_t pot3_q15;
    uint16_t pot4_q15;
    uint16_t tap_delay_samples;
    uint8_t  reserved;
    uint8_t  crc8;              // CRC-8 (poly 0x07) over first 15 bytes
} PedalPreset_t;

extern SystemState_t g_sys;

#endif // SYSTEM_STATE_H
