#ifndef TUNER_H
#define TUNER_H

/**
 * @brief Initialize chromatic tuner state and lock LED (GP24).
 */
void tuner_init(void);

/**
 * @brief Run YIN pitch detection on Core 0 whenever g_sys.tuner_mode && g_sys.tuner_ready.
 *        Updates detected_freq_hz, note_name, cents_offset, tuner_signal_valid,
 *        and LED_PIN_TUNER_LOCK (GP24).
 */
void tuner_process_if_ready(void);

#endif // TUNER_H
