#include "ecu_core.h"

uint8_t ecu_crc8_sae_j1850(const uint8_t *data, size_t length) {
    if (data == NULL || length == 0) {
        return 0x00U;
    }

    uint8_t crc = 0xFFU;
    for (size_t i = 0; i < length; ++i) {
        crc ^= data[i];
        for (uint8_t bit = 0; bit < 8U; ++bit) {
            if ((crc & 0x80U) != 0U) {
                crc = (uint8_t)((crc << 1U) ^ 0x1DU);
            } else {
                crc = (uint8_t)(crc << 1U);
            }
        }
    }
    return (uint8_t)(crc ^ 0xFFU);
}

void ecu_debounce_init(
    FaultDebounceState *state,
    int16_t threshold_fail,
    int16_t threshold_pass,
    int16_t step_up,
    int16_t step_down
) {
    if (state == NULL) {
        return;
    }
    state->counter = 0;
    state->threshold_fail = (threshold_fail > 0) ? threshold_fail : 1;
    state->threshold_pass = (threshold_pass < 0) ? threshold_pass : -1;
    state->step_up = (step_up > 0) ? step_up : 1;
    state->step_down = (step_down > 0) ? step_down : 1;
    state->active = 0U;
    state->confirmed = 0U;
}

uint8_t ecu_debounce_update(FaultDebounceState *state, uint8_t test_failed) {
    if (state == NULL) {
        return 0U;
    }

    if (test_failed != 0U) {
        int32_t next_val = (int32_t)state->counter + (int32_t)state->step_up;
        if (next_val >= (int32_t)state->threshold_fail) {
            state->counter = state->threshold_fail;
            state->active = 1U;
            state->confirmed = 1U;
        } else {
            state->counter = (int16_t)next_val;
        }
    } else {
        int32_t next_val = (int32_t)state->counter - (int32_t)state->step_down;
        if (next_val <= (int32_t)state->threshold_pass) {
            state->counter = state->threshold_pass;
            state->active = 0U;
        } else {
            state->counter = (int16_t)next_val;
        }
    }

    return state->active;
}

void ecu_debounce_clear(FaultDebounceState *state) {
    if (state == NULL) {
        return;
    }
    state->counter = 0;
    state->active = 0U;
    state->confirmed = 0U;
}
