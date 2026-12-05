#ifndef PIO_EEPROM_H
#define PIO_EEPROM_H

#include <stdint.h>
#include <stddef.h>
#include <stdbool.h>
#include "system_state.h"

/**
 * @brief Initialize PIO0 SM0 I2C master on GP12 (SDA) / GP13 (SCL) for 24AA32AF EEPROM.
 * @return true if PIO program loaded and initialized cleanly.
 */
bool pio_eeprom_init(void);

/**
 * @brief Write up to one 32-byte page (or arbitrary length split across page boundaries)
 *        to 24AA32AF EEPROM starting at mem_addr, waiting 5 ms per page write cycle.
 */
bool pio_eeprom_write_bytes(uint16_t mem_addr, const uint8_t *data, size_t len);

/**
 * @brief Read len bytes from 24AA32AF EEPROM starting at mem_addr using repeated START.
 */
bool pio_eeprom_read_bytes(uint16_t mem_addr, uint8_t *data, size_t len);

/**
 * @brief Compute CRC-8 (polynomial 0x07, init 0x00) over a byte buffer.
 */
uint8_t pio_eeprom_crc8(const uint8_t *data, size_t len);

/**
 * @brief Save a PedalPreset_t to slot [0..3] (page-aligned 0x0000..0x0060).
 */
bool pio_eeprom_save_preset(uint8_t slot, const PedalPreset_t *preset);

/**
 * @brief Load and validate a PedalPreset_t from slot [0..3].
 */
bool pio_eeprom_load_preset(uint8_t slot, PedalPreset_t *preset);

/**
 * @brief Check slot 0 on boot; if invalid/blank, populate and save 4 factory presets.
 */
void pio_eeprom_init_defaults_if_blank(void);

#endif // PIO_EEPROM_H
