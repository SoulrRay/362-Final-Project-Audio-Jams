#ifndef KEYPAD_CONTROLS_H
#define KEYPAD_CONTROLS_H

#include <stdint.h>
#include <stdbool.h>

/**
 * @brief Initialize 4x4 keypad rows (GP2..GP5 out idle HIGH), columns (GP6..GP9 in pull-up),
 *        and optional active-low toggle switches GP10 (Bypass), GP11 (Tuner) with pull-up.
 */
void keypad_controls_init(void);

/**
 * @brief Perform a single raw matrix scan. Bit i corresponds to key i [0..15].
 */
uint16_t keypad_scan_raw(void);

/**
 * @brief Debounce keypad matrix (3-sample stable history; call every ~10 ms).
 * @return Bitmask of newly pressed (rising-edge) keys [0..15].
 */
uint16_t keypad_poll_events(void);

/**
 * @brief Read debounced active-low toggle switch states.
 */
bool keypad_is_bypass_switch_active(void);
bool keypad_is_tuner_switch_active(void);

/**
 * @brief Poll keypad + switches and apply actions to g_sys (effects, presets, tuner,
 *        bypass, tap tempo, scope zoom). Sets a transient status banner message if needed.
 */
void keypad_controls_process(void);

/**
 * @brief Retrieve transient status banner text (e.g. "SAVED P1") if active.
 */
const char *keypad_get_banner_text(void);

#endif // KEYPAD_CONTROLS_H
