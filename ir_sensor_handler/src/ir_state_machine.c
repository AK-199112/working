/**
 * @file    ir_state_machine.c
 * @brief   IR sensor handler state machine implementation.
 *
 * @author  IR Sensor Handler Team
 * @date    2024
 */

#include "ir_state_machine.h"
#include <string.h>

/* =========================================================================
 * Transition table
 * =========================================================================
 * Encodes { from_state, event } → { allowed, next_state_on_success,
 *                                   status_if_duplicate }
 * A next_state of IR_STATE_COUNT means "use the general apply_result logic".
 * ========================================================================= */

typedef struct {
    IRState  from;          /**< Source state.                                */
    IREvent  event;         /**< Triggering event.                            */
    IRState  next_ok;       /**< Next state on operation success.             */
    IRStatus dup_status;    /**< Status when already in the target condition. */
    bool     is_no_op;      /**< true = no driver call; just respond.         */
} IRTransitionEntry;

/**
 * @brief   Static transition table for the IR sensor state machine.
 *
 * @details Covers all 21 valid transition scenarios plus in-place (no-op)
 *          events such as QUERY_REQUEST from every state.
 */
static const IRTransitionEntry k_transitions[] = {

    /* ── UN_INITIALIZED ──────────────────────────────────────────────── */
    { IR_STATE_UN_INITIALIZED, IR_EVENT_INIT_REQUEST,          IR_STATE_INITIALIZED, IR_STATUS_ALREADY_INITIALIZED, false },
    { IR_STATE_UN_INITIALIZED, IR_EVENT_QUERY_REQUEST,         IR_STATE_UN_INITIALIZED, IR_STATUS_OK,               true  },

    /* ── INITIALIZED ─────────────────────────────────────────────────── */
    { IR_STATE_INITIALIZED,    IR_EVENT_ACTIVATE_REQUEST,      IR_STATE_ACTIVE,      IR_STATUS_ALREADY_ACTIVE,      false },
    { IR_STATE_INITIALIZED,    IR_EVENT_RESET_REQUEST,         IR_STATE_UN_INITIALIZED, IR_STATUS_OK,               false },
    { IR_STATE_INITIALIZED,    IR_EVENT_QUERY_REQUEST,         IR_STATE_INITIALIZED, IR_STATUS_OK,                  true  },

    /* ── ACTIVE ──────────────────────────────────────────────────────── */
    { IR_STATE_ACTIVE,         IR_EVENT_SUSPEND_REQUEST,       IR_STATE_SUSPENDED,   IR_STATUS_ALREADY_SUSPENDED,   false },
    { IR_STATE_ACTIVE,         IR_EVENT_RESET_REQUEST,         IR_STATE_UN_INITIALIZED, IR_STATUS_OK,               false },
    { IR_STATE_ACTIVE,         IR_EVENT_QUERY_REQUEST,         IR_STATE_ACTIVE,      IR_STATUS_OK,                  true  },
    { IR_STATE_ACTIVE,         IR_EVENT_READ_REGISTER_REQUEST, IR_STATE_ACTIVE,      IR_STATUS_OK,                  true  },
    { IR_STATE_ACTIVE,         IR_EVENT_IRQ_CALLBACK,          IR_STATE_ACTIVE,      IR_STATUS_OK,                  false },

    /* ── SUSPENDED ───────────────────────────────────────────────────── */
    { IR_STATE_SUSPENDED,      IR_EVENT_RESUME_REQUEST,        IR_STATE_ACTIVE,      IR_STATUS_OK,                  false },
    { IR_STATE_SUSPENDED,      IR_EVENT_RESET_REQUEST,         IR_STATE_UN_INITIALIZED, IR_STATUS_OK,               false },
    { IR_STATE_SUSPENDED,      IR_EVENT_QUERY_REQUEST,         IR_STATE_SUSPENDED,   IR_STATUS_OK,                  true  },

    /* ── ERROR ───────────────────────────────────────────────────────── */
    { IR_STATE_ERROR,          IR_EVENT_RESET_REQUEST,         IR_STATE_UN_INITIALIZED, IR_STATUS_OK,               false },
    { IR_STATE_ERROR,          IR_EVENT_QUERY_REQUEST,         IR_STATE_ERROR,       IR_STATUS_OK,                  true  },
    { IR_STATE_ERROR,          IR_EVENT_READ_REGISTER_REQUEST, IR_STATE_ERROR,       IR_STATUS_OK,                  true  },
};

#define K_TRANSITIONS_LEN  (sizeof(k_transitions) / sizeof(k_transitions[0]))

/* =========================================================================
 * Module-private state
 * ========================================================================= */

/** @brief Pointer to the shared IR context (owned by IRHandler). */
static IRContext *s_ctx = NULL;

/* =========================================================================
 * Internal helpers
 * ========================================================================= */

/**
 * @brief   Find the transition entry for { current_state, event }.
 *
 * @param[in] state  State to search from.
 * @param[in] event  Incoming event.
 * @return    Pointer to the matching entry, or NULL if not found.
 */
static const IRTransitionEntry *_find_entry(IRState state, IREvent event)
{
    uint32_t i;
    for (i = 0U; i < K_TRANSITIONS_LEN; i++) {
        if (k_transitions[i].from == state && k_transitions[i].event == event) {
            return &k_transitions[i];
        }
    }
    return NULL;
}

/* =========================================================================
 * Public API
 * ========================================================================= */

/**
 * @brief  Store context pointer and set initial state.
 */
IRStatus ir_sm_init(IRContext *ctx)
{
    if (ctx == NULL) { return IR_STATUS_INVALID_PARAM; }
    s_ctx                = ctx;
    s_ctx->current_state = IR_STATE_UN_INITIALIZED;
    s_ctx->retry_count   = 0U;
    s_ctx->last_error    = IR_STATUS_OK;
    return IR_STATUS_OK;
}

/**
 * @brief  Return to UN_INITIALIZED and zero the retry counter.
 */
void ir_sm_reset(void)
{
    if (s_ctx != NULL) {
        s_ctx->current_state = IR_STATE_UN_INITIALIZED;
        s_ctx->retry_count   = 0U;
        s_ctx->last_error    = IR_STATUS_OK;
    }
}

/**
 * @brief  Check whether @p event is valid from the current state.
 */
bool ir_sm_validate(IREvent event, IRStatus *status)
{
    const IRTransitionEntry *entry;

    if (s_ctx == NULL) {
        if (status) { *status = IR_STATUS_ERROR; }
        return false;
    }

    entry = _find_entry(s_ctx->current_state, event);
    if (entry == NULL) {
        /* No entry → request invalid from this state */
        if (status) { *status = IR_STATUS_INVALID_STATE; }
        return false;
    }

    /* Duplicate-request detection:
     * If the current state already equals the target state and the event
     * is a "move forward" type, it's a duplicate. */
    if (!entry->is_no_op && (s_ctx->current_state == entry->next_ok)) {
        if (status) { *status = entry->dup_status; }
        return false;
    }

    if (status) { *status = IR_STATUS_OK; }
    return true;
}

/**
 * @brief  Apply operation result to the state machine (success/retry/ERROR).
 */
IRState ir_sm_apply_result(IREvent event, IRStatus op_status)
{
    const IRTransitionEntry *entry;

    if (s_ctx == NULL) { return IR_STATE_ERROR; }

    entry = _find_entry(s_ctx->current_state, event);
    if (entry == NULL) { return s_ctx->current_state; }

    if (op_status == IR_STATUS_OK) {
        /* ── Success: advance state, reset counter ─────────────────── */
        s_ctx->retry_count   = 0U;
        s_ctx->last_error    = IR_STATUS_OK;
        s_ctx->current_state = entry->next_ok;
    } else {
        /* ── Failure: increment counter ────────────────────────────── */
        s_ctx->last_error = op_status;
        s_ctx->retry_count++;

        if (s_ctx->retry_count >= IR_SM_MAX_RETRIES) {
            /* Retry budget exhausted → ERROR */
            s_ctx->retry_count   = 0U;
            s_ctx->current_state = IR_STATE_ERROR;
        }
        /* else: stay in current state for next retry */
    }

    return s_ctx->current_state;
}

/**
 * @brief  Force a state transition (e.g. RESET → UN_INITIALIZED).
 */
void ir_sm_change_state(IRState new_state)
{
    if (s_ctx != NULL) {
        s_ctx->current_state = new_state;
        s_ctx->retry_count   = 0U;
    }
}

/**
 * @brief  Return the current state.
 */
IRState ir_sm_get_state(void)
{
    if (s_ctx == NULL) { return IR_STATE_UN_INITIALIZED; }
    return s_ctx->current_state;
}

/**
 * @brief  Return the current retry count.
 */
uint8_t ir_sm_get_retry_count(void)
{
    if (s_ctx == NULL) { return 0U; }
    return s_ctx->retry_count;
}
