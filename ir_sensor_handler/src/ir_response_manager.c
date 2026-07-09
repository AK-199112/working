/**
 * @file    ir_response_manager.c
 * @brief   Formats and dispatches all SENSOR_HANDLER_* responses to
 *          Sensor Manager via the registered callback.
 *
 * @author  IR Sensor Handler Team
 * @date    2024
 */

#include "ir_response_manager.h"
#include <string.h>

/* =========================================================================
 * Module-private state
 * ========================================================================= */

/** @brief Registered Sensor Manager response callback. */
static IRResponseCallback s_callback  = NULL;
/** @brief Opaque user data forwarded to callback. */
static void              *s_user_data = NULL;
/** @brief Pointer to the shared context for attaching state/error. */
static const IRContext   *s_ctx       = NULL;

/* =========================================================================
 * Internal helpers
 * ========================================================================= */

/**
 * @brief   Build and dispatch a response payload.
 *
 * @param[in] event      Originating event.
 * @param[in] status     Operation result.
 * @param[in] wear_state Wear state (IRQ_CALLBACK only; IR_WEAR_STATE_UNKNOWN otherwise).
 * @param[in] reg_value  Register value (READ_REGISTER_REQUEST only; 0 otherwise).
 */
static void _dispatch(IREvent event, IRStatus status,
                      IRWearState wear_state, uint8_t reg_value)
{
    IRResponsePayload payload;

    if (s_callback == NULL) { return; }

    memset(&payload, 0, sizeof(payload));
    payload.event      = event;
    payload.status     = status;
    payload.state      = (s_ctx != NULL) ? s_ctx->current_state : IR_STATE_UN_INITIALIZED;
    payload.wear_state = wear_state;
    payload.reg_value  = reg_value;

    if (s_ctx != NULL) {
        payload.bist_fault = s_ctx->last_bist_fault;
    }

    s_callback(&payload, s_user_data);
}

/* =========================================================================
 * Public API
 * ========================================================================= */

/**
 * @brief  Register the Sensor Manager callback and context pointer.
 */
IRStatus ir_response_manager_init(IRResponseCallback cb,
                                   void *user_data,
                                   const IRContext *ctx)
{
    if (cb == NULL || ctx == NULL) { return IR_STATUS_INVALID_PARAM; }
    s_callback  = cb;
    s_user_data = user_data;
    s_ctx       = ctx;
    return IR_STATUS_OK;
}

/** @brief Deregister callback. */
void ir_response_manager_deinit(void)
{
    s_callback  = NULL;
    s_user_data = NULL;
    s_ctx       = NULL;
}

/** @brief Send SENSOR_HANDLER_INIT_RESPONSE. */
void ir_response_send_init(IRStatus status)
{
    _dispatch(IR_EVENT_INIT_REQUEST, status, IR_WEAR_STATE_UNKNOWN, 0U);
}

/** @brief Send SENSOR_HANDLER_ACTIVATE_RESPONSE. */
void ir_response_send_activate(IRStatus status)
{
    _dispatch(IR_EVENT_ACTIVATE_REQUEST, status, IR_WEAR_STATE_UNKNOWN, 0U);
}

/** @brief Send SENSOR_HANDLER_SUSPEND_RESPONSE. */
void ir_response_send_suspend(IRStatus status)
{
    _dispatch(IR_EVENT_SUSPEND_REQUEST, status, IR_WEAR_STATE_UNKNOWN, 0U);
}

/** @brief Send SENSOR_HANDLER_RESUME_RESPONSE. */
void ir_response_send_resume(IRStatus status)
{
    _dispatch(IR_EVENT_RESUME_REQUEST, status, IR_WEAR_STATE_UNKNOWN, 0U);
}

/** @brief Send SENSOR_HANDLER_RESET_RESPONSE. */
void ir_response_send_reset(IRStatus status)
{
    _dispatch(IR_EVENT_RESET_REQUEST, status, IR_WEAR_STATE_UNKNOWN, 0U);
}

/** @brief Send SENSOR_HANDLER_QUERY_RESPONSE (current state + last error). */
void ir_response_send_query(IRStatus status)
{
    _dispatch(IR_EVENT_QUERY_REQUEST, status, IR_WEAR_STATE_UNKNOWN, 0U);
}

/** @brief Send SENSOR_HANDLER_READ_REGISTER_RESPONSE with the register value. */
void ir_response_send_read_register(IRStatus status, uint8_t reg_value)
{
    _dispatch(IR_EVENT_READ_REGISTER_REQUEST, status, IR_WEAR_STATE_UNKNOWN, reg_value);
}

/** @brief Send SENSOR_HANDLER_IRQ_CALLBACK with wear detection result. */
void ir_response_send_irq_callback(IRStatus status, IRWearState wear_state)
{
    _dispatch(IR_EVENT_IRQ_CALLBACK, status, wear_state, 0U);
}

/** @brief Send an asynchronous error event (SENSOR_HANDLER_ASYNC_EVENT / ERROR). */
void ir_response_send_async_error(IRStatus status)
{
    _dispatch(IR_EVENT_IRQ_CALLBACK, status, IR_WEAR_STATE_UNKNOWN, 0U);
}
