#ifndef DAC_I2C_H
#define DAC_I2C_H

#include <stdint.h>
#include <stdbool.h>

/**
 * @brief Initialize i2c0 at 1 MHz FM+ on GP36 (SDA) / GP37 (SCL) and configure
 *        the AD5693R DAC (0x4C) for normal mode, internal 2.5 V VREF ON, 1x gain.
 *        Sets initial output to mid-scale (0x8000 = 1.25 V).
 * @return true if AD5693R acknowledged configuration writes, false otherwise.
 */
bool dac_i2c_init(void);

/**
 * @brief Probe AD5693R at 0x4C on i2c0.
 * @return true if device ACKs address 0x4C.
 */
bool dac_i2c_probe(void);

/**
 * @brief Write a signed 16-bit audio sample to AD5693R using direct i2c0_hw->data_cmd
 *        FIFO writes (zero SDK overhead for Core 1 24 kHz real-time streaming).
 * @param sample_s16 Signed 16-bit PCM sample [-32768..32767].
 */
void dac_i2c_write_sample(int16_t sample_s16);

/**
 * @brief Return last observed IC_TX_ABRT_SOURCE bitmask (0 = healthy, no aborts)
 *        and clear any latched abort flag.
 */
uint32_t dac_i2c_check_and_clear_abort(void);

#endif // DAC_I2C_H
