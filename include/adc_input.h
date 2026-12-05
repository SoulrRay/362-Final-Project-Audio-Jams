#ifndef ADC_INPUT_H
#define ADC_INPUT_H

#include <stdint.h>
#include <stdbool.h>

/**
 * @brief Initialize RP2350B ADC (GP40..GP44) and ping-pong DMA channels 0 & 1
 *        routed to DMA_IRQ_0. MUST be called from Core 1.
 */
void adc_input_init(void);

/**
 * @brief Block until the next 64-sample ADC DMA buffer is ready, perform a single
 *        interleaved potentiometer read (~2 us), update smoothed Q15 values in g_sys,
 *        and return a pointer to the 64 raw 12-bit audio samples.
 *        MUST be called from Core 1.
 */
const uint16_t *adc_input_acquire_block(void);

#endif // ADC_INPUT_H
