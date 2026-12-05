#ifndef DSP_EFFECTS_H
#define DSP_EFFECTS_H

#include <stdint.h>

/**
 * @brief Reset all DSP filter states, LFO phases, and delay/vibrato ring buffers.
 */
void dsp_effects_init(void);

/**
 * @brief Process one block of raw 12-bit ADC samples on Core 1 using Q15/Q31
 *        fixed-point arithmetic, updating scope/tuner snapshots and clip telemetry.
 * @param adc_raw  Pointer to count raw 12-bit unsigned ADC samples.
 * @param dac_out  Pointer to count signed 16-bit PCM output samples.
 * @param count    Number of samples (typically AUDIO_BLOCK_SIZE = 64).
 */
void dsp_effects_process_block(const uint16_t *adc_raw, int16_t *dac_out, uint32_t count);

#endif // DSP_EFFECTS_H
