#ifndef ECU_CORE_H
#define ECU_CORE_H

#include <stdint.h>
#include <stddef.h>

#ifdef _WIN32
  #define ECU_API __declspec(dllexport)
#else
  #define ECU_API
#endif

#ifdef __cplusplus
extern "C" {
#endif

/**
 * @brief Fault debounce state structure following AUTOSAR Dem counter-based debouncing.
 *
 * Counter moves toward +threshold_fail on failed cycles and toward -threshold_pass
 * on passed cycles. Once counter >= threshold_fail, the fault latches as confirmed
 * until explicitly cleared.
 */
typedef struct {
    int16_t counter;
    int16_t threshold_fail;
    int16_t threshold_pass;
    int16_t step_up;
    int16_t step_down;
    uint8_t active;
    uint8_t confirmed;
} FaultDebounceState;

/**
 * @brief Compute SAE J1850 CRC-8 checksum (poly 0x1D, init 0xFF, final XOR 0xFF).
 *
 * @param data Pointer to byte buffer (e.g., first 7 bytes of an 8-byte CAN frame).
 * @param length Number of bytes to process.
 * @return Calculated 8-bit CRC value.
 */
ECU_API uint8_t ecu_crc8_sae_j1850(const uint8_t *data, size_t length);

/**
 * @brief Initialize a counter-based fault debounce state.
 */
ECU_API void ecu_debounce_init(
    FaultDebounceState *state,
    int16_t threshold_fail,
    int16_t threshold_pass,
    int16_t step_up,
    int16_t step_down
);

/**
 * @brief Update debounce counter with a single test sample (1 = failed, 0 = passed).
 *
 * @return 1 if fault is currently active after update, 0 otherwise.
 */
ECU_API uint8_t ecu_debounce_update(FaultDebounceState *state, uint8_t test_failed);

/**
 * @brief Reset debounce state and clear confirmed latch (used on UDS 0x14 ClearDTC).
 */
ECU_API void ecu_debounce_clear(FaultDebounceState *state);

#ifdef __cplusplus
}
#endif

#endif /* ECU_CORE_H */
