/**
 * @file    ir_handler.h
 * @brief   IR sensor handler public interface – the single entry point
 *          for Sensor Manager.
 *
 * @details IRHandler is the top-level coordinator of the IR Handler
 *          Framework. It:
 *            - Owns the IRContext, IRStateMachine, IRSensorDriver,
 *              ResponseManager, and EventDispatcher.
 *            - Exposes one function per SENSOR_HANDLER_* message type.
 *            - Implements IRQ callback processing and wear detection.
 *
 * @code
 *   // Typical integration:
 *   IRHalOps    ops;
 *   IRHandlerConfig cfg = { ... };
 *
 *   ir_hal_ab1595_get_ops(&ops);
 *   ir_hal_init(&ops);
 *   ir_handler_init(&cfg, my_response_cb, NULL);
 *
 *   // From Sensor Manager task:
 *   ir_handler_activate();
 * @endcode
 *
 * @author  IR Sensor Handler Team
 * @date    2024
 */

#ifndef IR_HANDLER_H
#define IR_HANDLER_H

#include "ir_types.h"

#ifdef __cplusplus
extern "C" {
#endif

/* =========================================================================
 * Handler configuration
 * ========================================================================= */

/**
 * @brief   Complete handler configuration supplied at init time.
 */
typedef struct {
    IRSensorConfig       sensor;    /**< Sensor hardware configuration.      */
    IRResponseCallback   response_cb;  /**< Sensor Manager response callback.*/
    void                *response_user_data; /**< Forwarded to response_cb. */
} IRHandlerConfig;

/* =========================================================================
 * Lifecycle
 * ========================================================================= */

/**
 * @brief   Initialise the IR handler framework.
 *
 * @details Initialises IRContext, IRStateMachine, ResponseManager, and
 *          registers the INTB interrupt callback. Does NOT touch hardware –
 *          call @ref ir_handler_init_sensor() (via SENSOR_HANDLER_INIT_REQUEST)
 *          to run the hardware bring-up sequence.
 *
 * @note    ir_hal_init() must have been called successfully before this.
 *
 * @param[in] cfg  Complete handler configuration. Must not be NULL.
 * @return    IR_STATUS_OK or IR_STATUS_INVALID_PARAM.
 */
IRStatus ir_handler_init(const IRHandlerConfig *cfg);

/**
 * @brief   Shut down the handler, release resources, disable INTB.
 */
void ir_handler_deinit(void);

/* =========================================================================
 * Sensor Manager request handlers
 * ========================================================================= */

/**
 * @brief   Handle SENSOR_HANDLER_INIT_REQUEST.
 *
 * @details Valid only from UN_INITIALIZED.
 *          Runs the hardware init sequence (RSTB, BIST check, register
 *          configuration).
 *          On success: → INITIALIZED, sends SENSOR_HANDLER_INIT_RESPONSE.
 *          On failure: retry ≤3; then → ERROR.
 */
void ir_handler_handle_init(void);

/**
 * @brief   Handle SENSOR_HANDLER_ACTIVATE_REQUEST.
 *
 * @details Valid only from INITIALIZED.
 *          Starts the sensing loop and enables INTB.
 *          On success: → ACTIVE, sends SENSOR_HANDLER_ACTIVATE_RESPONSE.
 */
void ir_handler_handle_activate(void);

/**
 * @brief   Handle SENSOR_HANDLER_SUSPEND_REQUEST.
 *
 * @details Valid only from ACTIVE.
 *          Pauses sensing without tearing down configuration.
 *          On success: → SUSPENDED, sends SENSOR_HANDLER_SUSPEND_RESPONSE.
 */
void ir_handler_handle_suspend(void);

/**
 * @brief   Handle SENSOR_HANDLER_RESUME_REQUEST.
 *
 * @details Valid only from SUSPENDED.
 *          Restarts sensing and re-enables INTB.
 *          On success: → ACTIVE, sends implicit resume success response.
 */
void ir_handler_handle_resume(void);

/**
 * @brief   Handle SENSOR_HANDLER_RESET_REQUEST.
 *
 * @details Valid from INITIALIZED, ACTIVE, SUSPENDED, and ERROR.
 *          Stops hardware, clears context, and returns to UN_INITIALIZED.
 *          Does NOT re-initialise – Sensor Manager must send INIT_REQUEST.
 */
void ir_handler_handle_reset(void);

/**
 * @brief   Handle SENSOR_HANDLER_QUERY_REQUEST.
 *
 * @details Valid from ALL states. Returns current state and last error via
 *          the response callback.
 */
void ir_handler_handle_query(void);

/**
 * @brief   Handle SENSOR_HANDLER_READ_REGISTER_REQUEST.
 *
 * @details Valid from ACTIVE (and ERROR for diagnostics only).
 *
 * @param[in] reg_addr  Register address to read.
 */
void ir_handler_handle_read_register(uint8_t reg_addr);

/**
 * @brief   Handle SENSOR_HANDLER_IRQ_CALLBACK (called from INTB ISR context).
 *
 * @details Valid only from ACTIVE. Reads measurement data, runs wear-in /
 *          wear-out detection with software debounce, and notifies Sensor
 *          Manager via the response callback.
 *
 * @note    This function is called from interrupt context on AB1595.
 *          Keep it short – heavy processing should be deferred.
 */
void ir_handler_handle_irq_callback(void);

/* =========================================================================
 * Accessors
 * ========================================================================= */

/**
 * @brief   Return the current handler state.
 */
IRState ir_handler_get_state(void);

/**
 * @brief   Return a read-only pointer to the last measurement data.
 */
const IRMeasurementData *ir_handler_get_measurement(void);

#ifdef __cplusplus
}
#endif

#endif /* IR_HANDLER_H */
