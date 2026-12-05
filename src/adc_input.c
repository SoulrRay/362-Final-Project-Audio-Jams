#include "adc_input.h"
#include "board_pins.h"
#include "system_state.h"
#include "hardware/adc.h"
#include "hardware/dma.h"
#include "hardware/irq.h"
#include "hardware/sync.h"
#include "pico/stdlib.h"

_Static_assert(ADC_BASE_PIN == 40, "RP2350B QFN-80 requires ADC_BASE_PIN == 40");

static uint16_t s_adc_buf[2][AUDIO_BLOCK_SIZE];
static volatile uint8_t s_ready_mask = 0;
static volatile uint8_t s_next_buf_idx = 0;
static uint8_t s_pot_idx = 0;
static uint16_t s_pot_ema_q15[4] = {16384u, 16384u, 16384u, 32767u};

static void __isr adc_dma_irq0_handler(void) {
    uint32_t status = dma_hw->ints0;

    if (status & (1u << DMA_CH_ADC_PING)) {
        dma_hw->ints0 = (1u << DMA_CH_ADC_PING);
        // Pong (ch 1) is now running; re-arm Ping (ch 0) for the following chain
        dma_channel_set_write_addr(DMA_CH_ADC_PING, s_adc_buf[0], false);
        dma_channel_set_transfer_count(DMA_CH_ADC_PING,
                                       dma_encode_transfer_count(AUDIO_BLOCK_SIZE), false);
        s_ready_mask |= 0x01u;
    }

    if (status & (1u << DMA_CH_ADC_PONG)) {
        dma_hw->ints0 = (1u << DMA_CH_ADC_PONG);
        // Ping (ch 0) is now running; re-arm Pong (ch 1) for the following chain
        dma_channel_set_write_addr(DMA_CH_ADC_PONG, s_adc_buf[1], false);
        dma_channel_set_transfer_count(DMA_CH_ADC_PONG,
                                       dma_encode_transfer_count(AUDIO_BLOCK_SIZE), false);
        s_ready_mask |= 0x02u;
    }

    __sev();
}

void adc_input_init(void) {
    adc_init();
    adc_gpio_init(AUDIO_ADC_PIN);
    adc_gpio_init(POT1_ADC_PIN);
    adc_gpio_init(POT2_ADC_PIN);
    adc_gpio_init(POT3_ADC_PIN);
    adc_gpio_init(POT4_ADC_PIN);

    // Seed pot EMA filters once before audio DMA starts
    const uint8_t pot_ch[4] = {
        POT1_ADC_CHANNEL, POT2_ADC_CHANNEL, POT3_ADC_CHANNEL, POT4_ADC_CHANNEL
    };
    for (int i = 0; i < 4; i++) {
        adc_select_input(pot_ch[i]);
        s_pot_ema_q15[i] = (uint16_t)(adc_read() << 3);
    }
    g_sys.pot_drive_depth_q15 = s_pot_ema_q15[0];
    g_sys.pot_mod_rate_q15    = s_pot_ema_q15[1];
    g_sys.pot_mix_fb_q15      = s_pot_ema_q15[2];
    g_sys.pot_master_vol_q15  = s_pot_ema_q15[3];

    adc_select_input(AUDIO_ADC_CHANNEL);
    adc_set_clkdiv(AUDIO_ADC_CLKDIV);
    adc_fifo_setup(true, true, 1, false, false);
    adc_fifo_drain();

    dma_channel_claim(DMA_CH_ADC_PING);
    dma_channel_claim(DMA_CH_ADC_PONG);

    dma_channel_config cfg_ping = dma_channel_get_default_config(DMA_CH_ADC_PING);
    channel_config_set_transfer_data_size(&cfg_ping, DMA_SIZE_16);
    channel_config_set_read_increment(&cfg_ping, false);
    channel_config_set_write_increment(&cfg_ping, true);
    channel_config_set_dreq(&cfg_ping, DREQ_ADC);
    channel_config_set_chain_to(&cfg_ping, DMA_CH_ADC_PONG);

    dma_channel_configure(
        DMA_CH_ADC_PING,
        &cfg_ping,
        s_adc_buf[0],
        &adc_hw->fifo,
        dma_encode_transfer_count(AUDIO_BLOCK_SIZE),
        false
    );

    dma_channel_config cfg_pong = dma_channel_get_default_config(DMA_CH_ADC_PONG);
    channel_config_set_transfer_data_size(&cfg_pong, DMA_SIZE_16);
    channel_config_set_read_increment(&cfg_pong, false);
    channel_config_set_write_increment(&cfg_pong, true);
    channel_config_set_dreq(&cfg_pong, DREQ_ADC);
    channel_config_set_chain_to(&cfg_pong, DMA_CH_ADC_PING);

    dma_channel_configure(
        DMA_CH_ADC_PONG,
        &cfg_pong,
        s_adc_buf[1],
        &adc_hw->fifo,
        dma_encode_transfer_count(AUDIO_BLOCK_SIZE),
        false
    );

    s_ready_mask = 0;
    s_next_buf_idx = 0;

    dma_irqn_set_channel_enabled(0, DMA_CH_ADC_PING, true);
    dma_irqn_set_channel_enabled(0, DMA_CH_ADC_PONG, true);
    irq_set_exclusive_handler(DMA_IRQ_0, adc_dma_irq0_handler);
    irq_set_enabled(DMA_IRQ_0, true);

    dma_channel_start(DMA_CH_ADC_PING);
    adc_run(true);
}

const uint16_t *adc_input_acquire_block(void) {
    uint8_t wait_bit = (uint8_t)(1u << s_next_buf_idx);
    while ((s_ready_mask & wait_bit) == 0u) {
        __wfe();
    }

    uint32_t saved_irq = save_and_disable_interrupts();
    s_ready_mask &= (uint8_t)(~wait_bit);
    restore_interrupts(saved_irq);

    uint8_t buf_idx = s_next_buf_idx;
    s_next_buf_idx ^= 1u;

    // Interleave one potentiometer read (< 2 us) between 64-sample audio blocks
    adc_run(false);
    adc_fifo_drain();

    adc_select_input((uint)(1u + s_pot_idx));
    uint16_t raw_q15 = (uint16_t)(adc_read() << 3); // 12-bit [0..4095] -> [0..32760]

    adc_select_input(AUDIO_ADC_CHANNEL);
    adc_run(true);

    // Integer EMA: P[n] = (7 * P[n-1] + P_raw) / 8
    uint32_t ema = ((uint32_t)s_pot_ema_q15[s_pot_idx] * 7u + (uint32_t)raw_q15) >> 3;
    s_pot_ema_q15[s_pot_idx] = (uint16_t)ema;

    switch (s_pot_idx) {
    case 0: g_sys.pot_drive_depth_q15 = (uint16_t)ema; break;
    case 1: g_sys.pot_mod_rate_q15    = (uint16_t)ema; break;
    case 2: g_sys.pot_mix_fb_q15      = (uint16_t)ema; break;
    case 3: g_sys.pot_master_vol_q15  = (uint16_t)ema; break;
    }
    s_pot_idx = (uint8_t)((s_pot_idx + 1u) & 3u);

    return s_adc_buf[buf_idx];
}
