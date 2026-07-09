/**
 * @file    ir_state_machine.h
 * @brief   IR sensor handler state machine interface.
 *
 * @details Owns the state transition table, validates transitions,
 *          manages the retry counter, and drives ChangeState().
 *
 *          Enforced rules:
 *            - QUERY_REQUEST is valid in every state (no state change).
 *            - READ_REGISTER_REQUEST is valid in ACTIVE (and ERROR for
 *              diagnostics).
 *            - RESET_REQUEST is valid from INITIALIZED, ACTIVE, SUSPENDED,
 *              and ERROR; always returns to UN_INITIALIZED.
 *            - Duplicate requests return Already* codes without state change.
 *            - All invalid requests return IR_STATUS_INVALID_STATE.
 *            - Retry counter < 3 → retry (no state change).
 *            - Retry counter = 3 → transition to ERROR and reset counter.
 *
 * @author  IR Sensor Handler Team
 * @date    2024
 */

#ifndef IR_STATE_MACHINE_H
#define IR_STATE_MACHINE_H

#include "ir_types.h"

#ifdef __cplusplus
extern "C" {
#endif

/** @brief Maximum consecutive failures before ERROR transition. */
#define IR_SM_MAX_RETRIES   (3U)

/**
 * @brief   Initialise the state machine with a context pointer.
 *
 * @param[in] ctx  Pointer to the shared IRContext. Must not be NULL.
 * @return    IR_STATUS_OK or IR_STATUS_INVALID_PARAM.
 */
IRStatus ir_sm_init(IRContext *ctx);

/**
 * @brief   Reset the state machine to UN_INITIALIZED.
 *
 * @details Clears the retry counter and last error in @p ctx.
 */
void ir_sm_reset(void);

/**
 * @brief   Validate whether @p event is legal in the current state.
 *
 * @param[in]  event   Incoming event.
 * @param[out] status  IR_STATUS_OK if valid; specific error if not.
 * @return     true if the transition or in-place handling is allowed.
 */
bool ir_sm_validate(IREvent event, IRStatus *status);

/**
 * @brief   Apply the outcome of an operation to the state machine.
 *
 * @details  On success:  advance to the next state; reset retry counter.
 *           On failure:  increment retry counter; if == MAX_RETRIES,
 *                        transition to ERROR and reset counter.
 *
 * @param[in] event    The event that triggered the operation.
 * @param[in] op_status  Result of the underlying driver operation.
 * @return    New current state after applying the outcome.
 */
IRState ir_sm_apply_result(IREvent event, IRStatus op_status);

/**
 * @brief   Force a transition to the given @p new_state.
 *
 * @details Use only for well-defined forced transitions (e.g. RESET_REQUEST
 *          → UN_INITIALIZED). The caller is responsible for ensuring the
 *          transition is semantically valid.
 *
 * @param[in] new_state  Target state.
 */
void ir_sm_change_state(IRState new_state);

/**
 * @brief   Return the current state.
 */
IRState ir_sm_get_state(void);

/**
 * @brief   Return the current retry counter value.
 */
uint8_t ir_sm_get_retry_count(void);

#ifdef __cplusplus
}
#endif

#endif /* IR_STATE_MACHINE_H */
