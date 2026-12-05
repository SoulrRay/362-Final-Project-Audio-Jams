#include "pio_eeprom.h"
#include "board_pins.h"
#include "pio_i2c.pio.h"
#include "hardware/pio.h"
#include "pico/stdlib.h"
#include <string.h>

_Static_assert(sizeof(PedalPreset_t) == 16, "PedalPreset_t must be 16 bytes");

#define PIO_I2C_TIMEOUT_US 10000u

static uint s_pio_offset = 0;
static bool s_pio_ready = false;

static bool pio_i2c_check_error(void) {
    return pio_interrupt_get(EEPROM_PIO_INST, EEPROM_PIO_SM);
}

static bool pio_i2c_wait_idle(void) {
    absolute_time_t deadline = make_timeout_time_us(PIO_I2C_TIMEOUT_US);
    uint32_t pull_stall_mask = 1u << (PIO_FDEBUG_TXSTALL_LSB + EEPROM_PIO_SM);
    EEPROM_PIO_INST->fdebug = pull_stall_mask;

    while (!pio_i2c_check_error()) {
        if (pio_sm_is_tx_fifo_empty(EEPROM_PIO_INST, EEPROM_PIO_SM) &&
            (EEPROM_PIO_INST->fdebug & pull_stall_mask)) {
            return true;
        }
        if (time_reached(deadline)) {
            return false;
        }
    }
    return false;
}

static bool pio_i2c_put_or_err(uint16_t data) {
    absolute_time_t deadline = make_timeout_time_us(PIO_I2C_TIMEOUT_US);
    while (pio_sm_is_tx_fifo_full(EEPROM_PIO_INST, EEPROM_PIO_SM)) {
        if (pio_i2c_check_error() || time_reached(deadline)) {
            return false;
        }
    }
    if (pio_i2c_check_error()) {
        return false;
    }
    pio_sm_put(EEPROM_PIO_INST, EEPROM_PIO_SM, (uint32_t)data << 16);
    return true;
}

static void pio_i2c_resume_after_error(void) {
    pio_sm_set_enabled(EEPROM_PIO_INST, EEPROM_PIO_SM, false);
    pio_sm_clear_fifos(EEPROM_PIO_INST, EEPROM_PIO_SM);
    pio_interrupt_clear(EEPROM_PIO_INST, EEPROM_PIO_SM);
    pio_sm_restart(EEPROM_PIO_INST, EEPROM_PIO_SM);
    pio_sm_exec(EEPROM_PIO_INST, EEPROM_PIO_SM,
                pio_encode_jmp(s_pio_offset + i2c_offset_entry_point));
    pio_sm_set_enabled(EEPROM_PIO_INST, EEPROM_PIO_SM, true);
}

static bool pio_i2c_start(void) {
    // 3 instructions: SCL=1,SDA=0 ; SCL=0,SDA=0 ; mov isr, null
    if (!pio_i2c_put_or_err(2u << 10)) return false;
    if (!pio_i2c_put_or_err(set_scl_sda_program_instructions[2])) return false;
    if (!pio_i2c_put_or_err(set_scl_sda_program_instructions[0])) return false;
    if (!pio_i2c_put_or_err((uint16_t)pio_encode_mov(pio_isr, pio_null))) return false;
    return true;
}

static bool pio_i2c_repstart(void) {
    // 5 instructions: SCL=0,SDA=1 ; SCL=1,SDA=1 ; SCL=1,SDA=0 ; SCL=0,SDA=0 ; mov isr, null
    if (!pio_i2c_put_or_err(4u << 10)) return false;
    if (!pio_i2c_put_or_err(set_scl_sda_program_instructions[1])) return false;
    if (!pio_i2c_put_or_err(set_scl_sda_program_instructions[3])) return false;
    if (!pio_i2c_put_or_err(set_scl_sda_program_instructions[2])) return false;
    if (!pio_i2c_put_or_err(set_scl_sda_program_instructions[0])) return false;
    if (!pio_i2c_put_or_err((uint16_t)pio_encode_mov(pio_isr, pio_null))) return false;
    return true;
}

static bool pio_i2c_stop(void) {
    // 3 instructions: SCL=0,SDA=0 ; SCL=1,SDA=0 ; SCL=1,SDA=1
    if (!pio_i2c_put_or_err(2u << 10)) return false;
    if (!pio_i2c_put_or_err(set_scl_sda_program_instructions[0])) return false;
    if (!pio_i2c_put_or_err(set_scl_sda_program_instructions[2])) return false;
    if (!pio_i2c_put_or_err(set_scl_sda_program_instructions[3])) return false;
    return true;
}

static void pio_i2c_rx_enable(bool en) {
    if (en) {
        hw_set_bits(&EEPROM_PIO_INST->sm[EEPROM_PIO_SM].shiftctrl,
                    PIO_SM0_SHIFTCTRL_AUTOPUSH_BITS);
    } else {
        hw_clear_bits(&EEPROM_PIO_INST->sm[EEPROM_PIO_SM].shiftctrl,
                      PIO_SM0_SHIFTCTRL_AUTOPUSH_BITS);
    }
}

static bool pio_i2c_write_raw(uint8_t addr7, const uint8_t *src, size_t len, bool nostop) {
    if (!s_pio_ready) return false;
    pio_i2c_rx_enable(false);
    pio_sm_clear_fifos(EEPROM_PIO_INST, EEPROM_PIO_SM);

    bool ok = pio_i2c_start();
    if (ok) {
        // Address + Write (0), Final = (len == 0), NAK = 1 (release SDA for slave ACK)
        uint16_t hdr = (uint16_t)(((uint16_t)(addr7 << 1) << 1) | ((len == 0) ? (1u << 9) : 0u) | 1u);
        ok = pio_i2c_put_or_err(hdr);
    }
    for (size_t i = 0; ok && i < len; i++) {
        // Do NOT set Final (1 << 9) on written bytes so EEPROM NACKs are detected
        uint16_t word = (uint16_t)(((uint16_t)src[i] << 1) | 1u);
        ok = pio_i2c_put_or_err(word);
    }
    if (ok && !nostop) {
        ok = pio_i2c_stop();
    }
    if (ok) {
        ok = pio_i2c_wait_idle();
    }
    if (!ok) {
        pio_i2c_resume_after_error();
        pio_i2c_stop();
        pio_i2c_wait_idle();
        pio_i2c_resume_after_error();
    }
    return ok;
}

static bool pio_i2c_read_after_repstart(uint8_t addr7, uint8_t *dst, size_t len) {
    if (!s_pio_ready || len == 0) return false;
    pio_i2c_rx_enable(true);
    while (!pio_sm_is_rx_fifo_empty(EEPROM_PIO_INST, EEPROM_PIO_SM)) {
        (void)pio_sm_get(EEPROM_PIO_INST, EEPROM_PIO_SM);
    }

    bool ok = pio_i2c_repstart();
    if (ok) {
        // Address + Read (1), Final = 0 (must ACK), NAK = 1 (release SDA for slave ACK)
        uint16_t addr_word = (uint16_t)((((uint16_t)(addr7 << 1) | 1u) << 1) | 1u);
        ok = pio_i2c_put_or_err(addr_word);
    }
    // Wait until address byte finishes before reading RX bytes (actually RX autopush only pushes 8 bits per byte;
    // address byte also pushes 8 bits into RX FIFO!). Drain the address echo byte cleanly.
    if (ok) {
        absolute_time_t deadline = make_timeout_time_us(PIO_I2C_TIMEOUT_US);
        while (pio_sm_is_rx_fifo_empty(EEPROM_PIO_INST, EEPROM_PIO_SM)) {
            if (pio_i2c_check_error() || time_reached(deadline)) {
                ok = false;
                break;
            }
        }
        if (ok) {
            (void)pio_sm_get(EEPROM_PIO_INST, EEPROM_PIO_SM);
        }
    }

    for (size_t i = 0; ok && i < len; i++) {
        bool last = (i == len - 1u);
        // Send 0xFF (release SDA during 8 read bits); Final=last, NAK=last (ACK=0 on earlier bytes, NAK=1 on last)
        uint16_t word = (uint16_t)((0xFFu << 1) | (last ? ((1u << 9) | 1u) : 0u));
        ok = pio_i2c_put_or_err(word);
        if (!ok) break;

        absolute_time_t deadline = make_timeout_time_us(PIO_I2C_TIMEOUT_US);
        while (pio_sm_is_rx_fifo_empty(EEPROM_PIO_INST, EEPROM_PIO_SM)) {
            if (pio_i2c_check_error() || time_reached(deadline)) {
                ok = false;
                break;
            }
        }
        if (ok) {
            dst[i] = (uint8_t)(pio_sm_get(EEPROM_PIO_INST, EEPROM_PIO_SM) & 0xFFu);
        }
    }

    if (ok) {
        ok = pio_i2c_stop();
    }
    if (ok) {
        ok = pio_i2c_wait_idle();
    }
    if (!ok) {
        pio_i2c_resume_after_error();
        pio_i2c_stop();
        pio_i2c_wait_idle();
        pio_i2c_resume_after_error();
    }
    pio_i2c_rx_enable(false);
    return ok;
}

bool pio_eeprom_init(void) {
    if (s_pio_ready) return true;
    if (!pio_can_add_program(EEPROM_PIO_INST, &i2c_program)) {
        return false;
    }
    pio_sm_claim(EEPROM_PIO_INST, EEPROM_PIO_SM);
    s_pio_offset = pio_add_program(EEPROM_PIO_INST, &i2c_program);
    i2c_program_init(EEPROM_PIO_INST, EEPROM_PIO_SM, s_pio_offset,
                     EEPROM_PIN_SDA, EEPROM_PIN_SCL, EEPROM_I2C_BAUD_HZ);
    s_pio_ready = true;
    return true;
}

bool pio_eeprom_write_bytes(uint16_t mem_addr, const uint8_t *data, size_t len) {
    if (!s_pio_ready || data == NULL || len == 0) return false;

    size_t offset = 0;
    while (offset < len) {
        uint16_t cur_addr = (uint16_t)(mem_addr + offset);
        size_t page_rem = EEPROM_PAGE_SIZE_BYTES - (cur_addr % EEPROM_PAGE_SIZE_BYTES);
        size_t chunk = len - offset;
        if (chunk > page_rem) chunk = page_rem;

        uint8_t buf[2 + EEPROM_PAGE_SIZE_BYTES];
        buf[0] = (uint8_t)(cur_addr >> 8);
        buf[1] = (uint8_t)(cur_addr & 0xFFu);
        memcpy(&buf[2], &data[offset], chunk);

        if (!pio_i2c_write_raw(EEPROM_I2C_ADDR, buf, 2u + chunk, false)) {
            return false;
        }
        sleep_ms(EEPROM_WRITE_DELAY_MS);
        offset += chunk;
    }
    return true;
}

bool pio_eeprom_read_bytes(uint16_t mem_addr, uint8_t *data, size_t len) {
    if (!s_pio_ready || data == NULL || len == 0) return false;

    uint8_t addr_bytes[2] = {
        (uint8_t)(mem_addr >> 8),
        (uint8_t)(mem_addr & 0xFFu)
    };
    if (!pio_i2c_write_raw(EEPROM_I2C_ADDR, addr_bytes, 2u, true)) {
        return false;
    }
    return pio_i2c_read_after_repstart(EEPROM_I2C_ADDR, data, len);
}

uint8_t pio_eeprom_crc8(const uint8_t *data, size_t len) {
    uint8_t crc = 0x00u;
    for (size_t i = 0; i < len; i++) {
        crc ^= data[i];
        for (int b = 0; b < 8; b++) {
            if (crc & 0x80u) {
                crc = (uint8_t)((crc << 1) ^ 0x07u);
            } else {
                crc <<= 1;
            }
        }
    }
    return crc;
}

bool pio_eeprom_save_preset(uint8_t slot, const PedalPreset_t *preset) {
    if (slot >= EEPROM_NUM_SLOTS || preset == NULL) return false;

    PedalPreset_t copy = *preset;
    copy.magic = PRESET_MAGIC;
    copy.version = 1;
    copy.reserved = 0;
    copy.crc8 = pio_eeprom_crc8((const uint8_t *)&copy, sizeof(PedalPreset_t) - 1u);

    uint16_t addr = (uint16_t)(slot * EEPROM_SLOT_STRIDE);
    return pio_eeprom_write_bytes(addr, (const uint8_t *)&copy, sizeof(PedalPreset_t));
}

bool pio_eeprom_load_preset(uint8_t slot, PedalPreset_t *preset) {
    if (slot >= EEPROM_NUM_SLOTS || preset == NULL) return false;

    uint16_t addr = (uint16_t)(slot * EEPROM_SLOT_STRIDE);
    PedalPreset_t tmp;
    if (!pio_eeprom_read_bytes(addr, (uint8_t *)&tmp, sizeof(PedalPreset_t))) {
        return false;
    }
    if (tmp.magic != PRESET_MAGIC || tmp.version != 1) {
        return false;
    }
    uint8_t expected_crc = pio_eeprom_crc8((const uint8_t *)&tmp, sizeof(PedalPreset_t) - 1u);
    if (tmp.crc8 != expected_crc) {
        return false;
    }
    *preset = tmp;
    return true;
}

void pio_eeprom_init_defaults_if_blank(void) {
    PedalPreset_t p0;
    if (pio_eeprom_load_preset(0, &p0)) {
        return;
    }

    const PedalPreset_t defaults[EEPROM_NUM_SLOTS] = {
        // Slot 0: Clean Boost
        { PRESET_MAGIC, 0x00u, 1, 8192,  16384, 16384, 32767, 0,     0, 0 },
        // Slot 1: Blues Overdrive + Slapback Delay
        { PRESET_MAGIC, FX_OVERDRIVE | FX_DELAY, 1, 14000, 6000, 12000, 30000, 2880, 0, 0 },
        // Slot 2: Ambient Tremolo + Echo
        { PRESET_MAGIC, FX_TREMOLO | FX_DELAY, 1, 16384, 12000, 20000, 30000, 7200, 0, 0 },
        // Slot 3: Psychedelic Pitch-Mod + Overdrive
        { PRESET_MAGIC, FX_PITCH_MOD | FX_OVERDRIVE, 1, 22000, 18000, 22000, 29000, 0, 0, 0 }
    };

    for (uint8_t s = 0; s < EEPROM_NUM_SLOTS; s++) {
        (void)pio_eeprom_save_preset(s, &defaults[s]);
    }
}
