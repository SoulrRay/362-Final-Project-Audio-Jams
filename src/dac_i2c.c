#include "dac_i2c.h"
#include "board_pins.h"
#include "hardware/gpio.h"
#include "hardware/i2c.h"
#include "pico/stdlib.h"

static uint32_t s_last_abrt = 0;

bool dac_i2c_probe(void) {
    uint8_t rx = 0;
    int ret = i2c_read_blocking_until(DAC_I2C_INST, DAC_I2C_ADDR, &rx, 1, false,
                                      make_timeout_time_us(2000));
    return ret >= 0;
}

bool dac_i2c_init(void) {
    i2c_init(DAC_I2C_INST, DAC_I2C_BAUD_HZ);
    gpio_set_function(DAC_PIN_SDA, GPIO_FUNC_I2C);
    gpio_set_function(DAC_PIN_SCL, GPIO_FUNC_I2C);
    gpio_pull_up(DAC_PIN_SDA);
    gpio_pull_up(DAC_PIN_SCL);

    // Control Register: Normal mode, Internal VREF ON, 1x Gain (0..2.5V)
    const uint8_t ctrl_cmd[3] = {
        DAC_CMD_WRITE_CTRL,
        (uint8_t)(DAC_CTRL_1X_GAIN_VREF >> 8),
        (uint8_t)(DAC_CTRL_1X_GAIN_VREF & 0xFFu)
    };
    int w1 = i2c_write_blocking_until(DAC_I2C_INST, DAC_I2C_ADDR, ctrl_cmd, 3, false,
                                      make_timeout_time_us(2000));

    // Set resting mid-scale silence (0x8000 = 1.25 V)
    const uint8_t mid_cmd[3] = {
        DAC_CMD_WRITE_UPDATE,
        (uint8_t)(DAC_MIDSCALE_CODE >> 8),
        (uint8_t)(DAC_MIDSCALE_CODE & 0xFFu)
    };
    int w2 = i2c_write_blocking_until(DAC_I2C_INST, DAC_I2C_ADDR, mid_cmd, 3, false,
                                      make_timeout_time_us(2000));

    // Lock target address for fast direct data_cmd writes
    DAC_I2C_INST->hw->enable = 0;
    DAC_I2C_INST->hw->tar = DAC_I2C_ADDR;
    DAC_I2C_INST->hw->enable = 1;
    (void)DAC_I2C_INST->hw->clr_tx_abrt;
    s_last_abrt = 0;

    return (w1 == 3) && (w2 == 3);
}

void dac_i2c_write_sample(int16_t sample_s16) {
    i2c_hw_t *hw = DAC_I2C_INST->hw;

    if (hw->raw_intr_stat & I2C_IC_RAW_INTR_STAT_TX_ABRT_BITS) {
        s_last_abrt = hw->tx_abrt_source;
        (void)hw->clr_tx_abrt;
    }

    // Wait briefly if TX FIFO has fewer than 3 free entries (FIFO depth is 16)
    uint32_t spins = 2000u;
    while ((16u - hw->txflr) < 3u && spins > 0u) {
        spins--;
        tight_loop_contents();
    }
    if ((16u - hw->txflr) < 3u) {
        return;
    }

    uint16_t code = (uint16_t)((int32_t)sample_s16 + 32768);
    hw->data_cmd = (uint32_t)DAC_CMD_WRITE_UPDATE;
    hw->data_cmd = (uint32_t)(code >> 8);
    hw->data_cmd = I2C_IC_DATA_CMD_STOP_BITS | (uint32_t)(code & 0xFFu);
}

uint32_t dac_i2c_check_and_clear_abort(void) {
    i2c_hw_t *hw = DAC_I2C_INST->hw;
    if (hw->raw_intr_stat & I2C_IC_RAW_INTR_STAT_TX_ABRT_BITS) {
        s_last_abrt |= hw->tx_abrt_source;
        (void)hw->clr_tx_abrt;
    }
    uint32_t abrt = s_last_abrt;
    s_last_abrt = 0;
    return abrt;
}
