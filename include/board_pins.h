#ifndef BOARD_PINS_H
#define BOARD_PINS_H

#include "hardware/spi.h"
#include "hardware/i2c.h"
#include "hardware/pio.h"
#include "hardware/uart.h"

/* 1. DEBUG CONSOLE (UART0) & ONBOARD DIAGNOSTICS */
#define DEBUG_UART_INST         uart0
#define DEBUG_UART_BAUD         115200
#define DEBUG_UART_TX_PIN       0
#define DEBUG_UART_RX_PIN       1

#define LED_PIN_CLIP            22      // Proton UD1: Audio input clip warning
#define LED_PIN_AUDIO_LOAD      23      // Proton UD2: Core 1 DSP load timing pin
#define LED_PIN_TUNER_LOCK      24      // Proton UD3: Chromatic tuner locked (<= +/-3 cents)
#define LED_PIN_HEARTBEAT       25      // Proton UD4: Core 0 2 Hz heartbeat

#define SPARE_GPIO_14           14
#define SPARE_GPIO_15           15
// FORBIDDEN PINS: GP21 and GP26 (onboard RC-debounced pushbuttons)

/* 2. ANALOG INPUTS (RP2350B QFN-80: GP40..GP47 = ADC0..ADC7) */
#define AUDIO_ADC_PIN           40
#define AUDIO_ADC_CHANNEL       0
#define POT1_ADC_PIN            41      // Overdrive Gain / Pitch-Mod Depth
#define POT1_ADC_CHANNEL        1
#define POT2_ADC_PIN            42      // Tremolo Rate / Delay Time
#define POT2_ADC_CHANNEL        2
#define POT3_ADC_PIN            43      // Wet-Dry Mix / Delay Feedback
#define POT3_ADC_CHANNEL        3
#define POT4_ADC_PIN            44      // Optional Master Volume
#define POT4_ADC_CHANNEL        4

#define AUDIO_SAMPLE_RATE_HZ    24000u
#define AUDIO_ADC_CLKDIV        1999.0f // 48 MHz / (1999 + 1) = 24,000 Hz exact
#define AUDIO_ADC_MIDPOINT      2048    // 1.65 V DC bias on 12-bit ADC
#define AUDIO_CLIP_LOW_THRESH   64
#define AUDIO_CLIP_HIGH_THRESH  4032

/* 3. AUDIO OUTPUT DAC (ADAFRUIT AD5693R ON I2C0 - CORE 1) */
#define DAC_I2C_INST            i2c0
#define DAC_PIN_SDA             36
#define DAC_PIN_SCL             37
#define DAC_I2C_BAUD_HZ         1000000 // 1 MHz Fast Mode Plus (FM+)
#define DAC_I2C_ADDR            0x4C    // A0 tied to GND

#define DAC_CMD_WRITE_INPUT     0x10
#define DAC_CMD_UPDATE_DAC      0x20
#define DAC_CMD_WRITE_UPDATE    0x30    // Write Input Reg & Update DAC immediately
#define DAC_CMD_WRITE_CTRL      0x40    // Write Control Register
// Control Reg: D15=Reset(0), D14:13=PD(00 Normal), D12=REF(0 ON), D11=Gain(0 1x = 0..2.5V)
#define DAC_CTRL_1X_GAIN_VREF   0x0000
#define DAC_MIDSCALE_CODE       0x8000  // 1.25 V resting silence

/* 4. TFT LCD DISPLAY (MSP2202 ILI9341 ON SPI0 - CORE 0) */
#define LCD_SPI_INST            spi0
#define LCD_SPI_BAUD_INIT_HZ    12000000
#define LCD_SPI_BAUD_FAST_HZ    40000000
#define LCD_PIN_DC              16      // SIO Output (0=Cmd, 1=Data)
#define LCD_PIN_CS              17      // SIO Output (Active-Low)
#define LCD_PIN_SCK             18      // SPI0 SCK
#define LCD_PIN_MOSI            19      // SPI0 TX
#define LCD_PIN_RST             20      // SIO Output (Active-Low)
#define LCD_WIDTH               320
#define LCD_HEIGHT              240

/* 5. PRESET STORAGE EEPROM (MICROCHIP 24AA32AF ON PIO0 - CORE 0) */
#define EEPROM_PIO_INST         pio0
#define EEPROM_PIO_SM           0
#define EEPROM_PIN_SDA          12      // 4.7k pull-up to 3V3
#define EEPROM_PIN_SCL          13      // 4.7k pull-up to 3V3 (must be SDA + 1)
#define EEPROM_I2C_ADDR         0x50    // A0=A1=A2=GND
#define EEPROM_I2C_BAUD_HZ      100000  // 100 kHz reliable bring-up (up to 400 kHz)
#define EEPROM_PAGE_SIZE_BYTES  32
#define EEPROM_WRITE_DELAY_MS   5
#define EEPROM_NUM_SLOTS        4
#define EEPROM_SLOT_STRIDE      0x0020  // Page-aligned: 0x0000, 0x0020, 0x0040, 0x0060

/* 6. USER CONTROLS (4x4 KEYPAD & OPTIONAL TOGGLE SWITCHES - CORE 0) */
#define KEYPAD_NUM_ROWS         4
#define KEYPAD_NUM_COLS         4
#define KEYPAD_ROW0_PIN         2
#define KEYPAD_ROW1_PIN         3
#define KEYPAD_ROW2_PIN         4
#define KEYPAD_ROW3_PIN         5
#define KEYPAD_COL0_PIN         6       // Internal pull-up, active-low
#define KEYPAD_COL1_PIN         7
#define KEYPAD_COL2_PIN         8
#define KEYPAD_COL3_PIN         9

#define SW_PIN_BYPASS           10      // Internal pull-up, active-low
#define SW_PIN_TUNER            11      // Internal pull-up, active-low

typedef enum {
    KEY_FX_OVERDRIVE  = 0,  KEY_FX_TREMOLO    = 1,  KEY_FX_DELAY      = 2,  KEY_FX_PITCH_MOD  = 3,
    KEY_LOAD_PRESET_0 = 4,  KEY_LOAD_PRESET_1 = 5,  KEY_LOAD_PRESET_2 = 6,  KEY_LOAD_PRESET_3 = 7,
    KEY_SAVE_PRESET_0 = 8,  KEY_SAVE_PRESET_1 = 9,  KEY_SAVE_PRESET_2 = 10, KEY_SAVE_PRESET_3 = 11,
    KEY_TOGGLE_TUNER  = 12, KEY_BYPASS_ALL    = 13, KEY_TAP_TEMPO     = 14, KEY_SCOPE_ZOOM    = 15
} KeypadButton_t;

/* 7. DMA CHANNEL & IRQ RESERVATIONS */
#define DMA_CH_ADC_PING         0       // Core 1 -> DMA_IRQ_0
#define DMA_CH_ADC_PONG         1       // Core 1 -> DMA_IRQ_0
#define DMA_CH_DAC_I2C_TX       2       // Core 1 (optional I2C0 TX DMA)
#define DMA_CH_LCD_SPI_TX       3       // Core 0 -> DMA_IRQ_1

#endif // BOARD_PINS_H
