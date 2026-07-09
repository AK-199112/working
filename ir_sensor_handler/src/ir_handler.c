/**
 * @file    ir_handler.c
 * @brief   IR sensor handler – central coordinator implementation.
 *
 * @details Implements all SENSOR_HANDLER_* request handlers, IRQ processing,
 *          and wear-in / wear-out detection with software debounce.
 *
 * @author  IR Sensor Handler Team
 * @date    2024
 */

#include "ir_handler.h"
#include "ir_state_machine.h"
#include "ir_sensor_driver.h"
#include "ir_response_manager.h"
#include "ir_hal.h"
#include <string.h>

/* =========================================================================
 * Module-private state
 * ========================================================================= */

/** @brief Shared context – the single source of truth for handler state. */
static IRContext s_ctx;

/** @brief Flag: framework has been successfully initialised. */
static bool s_initialized = false;

/* =========================================================================
 * Internal helpers
 * ========================================================================= */

/**
 * @brief   Hardware RSTB recovery for critical (e-fuse) BIST faults.
 *
 * @details Asserts RSTB LOW for ATLXACCM2_RSTB_LOW_US, then releases HIGH
 *          and waits ATLXACCM2_I2C_READY_MS before returning. Must only be
 *          called when fault->type == IR_BIST_FAULT_CRITICAL.
 */
static void _rstb_recovery(void)
{
    ir_hal_rstb_set(false);
    ir_hal_delay_us(ATLXACCM2_RSTB_LOW_US);
    ir_hal_rstb_set(true);
    ir_hal_delay_ms(ATLXACCM2_I2C_READY_MS);
}

/**
 * @brief   Store a BIST fault in the context and send an async error.
 *
 * @param[in] fault   Decoded BIST fault.
 * @param[in] status  Corresponding IRStatus.
 */
static void _handle_bist_fault(const IRBistFault *fault, IRStatus status)
{
    ir_hal_critical_enter();
    s_ctx.last_bist_fault = *fault;
    s_ctx.last_error      = status;
    ir_hal_critical_exit();

    ir_sm_change_state(IR_STATE_ERROR);
    ir_response_send_async_error(status);
}

/**
 * @brief   Run wear-in / wear-out detection on the latest measurement.
 *
 * @details Computes signal = ONAVG − OFFAVG for Time Slot 0.
 *          Applies software debounce: increments/decrements a counter and
 *          only fires an event when the counter reaches config.debounce_count.
 *
 * @return  The determined @ref IRWearState (may be UNKNOWN if debounce
 *          has not yet been satisfied).
 */
static IRWearState _detect_wear(void)
{
    uint16_t signal_t0;
    IRWearState new_wear = IR_WEAR_STATE_UNKNOWN;

    /* Guard against underflow */
    if (s_ctx.measurement.on_avg_t0 >= s_ctx.measurement.off_avg_t0) {
        signal_t0 = s_ctx.measurement.on_avg_t0 - s_ctx.measurement.off_avg_t0;
    } else {
        signal_t0 = 0U;
    }

    if (signal_t0 >= s_ctx.config.wear_in_threshold) {
        /* Rising threshold crossed */
        if (s_ctx.wear_state != IR_WEAR_STATE_WORN) {
            s_ctx.debounce_counter++;
            if (s_ctx.debounce_counter >= s_ctx.config.debounce_count) {
                s_ctx.debounce_counter = 0U;
                s_ctx.wear_state       = IR_WEAR_STATE_WORN;
                new_wear               = IR_WEAR_STATE_WORN;
            }
        }
    } else if (signal_t0 <= s_ctx.config.wear_out_threshold) {
        /* Falling threshold crossed */
        if (s_ctx.wear_state != IR_WEAR_STATE_REMOVED) {
            s_ctx.debounce_counter++;
            if (s_ctx.debounce_counter >= s_ctx.config.debounce_count) {
                s_ctx.debounce_counter = 0U;
                s_ctx.wear_state       = IR_WEAR_STATE_REMOVED;
                new_wear               = IR_WEAR_STATE_REMOVED;
            }
        }
    } else {
        /* Signal in dead-band – reset debounce counter */
        s_ctx.debounce_counter = 0U;
    }

    return new_wear;
}

/**
 * @brief   INTB falling-edge ISR wrapper registered with the HAL.
 *
 * @details Called from the AB1595 EINT ISR. Forwards to the IRQ handler.
 *
 * @param[in] user_data  Unused; matches IRHalIntbCallback signature.
 */
static void _intb_isr(void *user_data)
{
    (void)user_data;
    ir_handler_handle_irq_callback();
}

/* =========================================================================
 * Public API – lifecycle
 * ========================================================================= */

/**
 * @brief  Initialise framework, state machine, response manager, and INTB.
 */
IRStatus ir_handler_init(const IRHandlerConfig *cfg)
{
    IRStatus status;

    if (cfg == NULL || cfg->response_cb == NULL) {
        return IR_STATUS_INVALID_PARAM;
    }

    memset(&s_ctx, 0, sizeof(s_ctx));
    s_ctx.config     = cfg->sensor;
    s_ctx.wear_state = IR_WEAR_STATE_UNKNOWN;

    /* Initialise state machine */
    status = ir_sm_init(&s_ctx);
    if (status != IR_STATUS_OK) { return status; }

    /* Initialise response manager */
    status = ir_response_manager_init(cfg->response_cb,
                                       cfg->response_user_data,
                                       &s_ctx);
    if (status != IR_STATUS_OK) { return status; }

    /* Register INTB callback – leave INTB masked until ACTIVE */
    status = ir_hal_intb_register(_intb_isr, NULL);
    if (status != IR_STATUS_OK) { return status; }

    ir_hal_intb_enable(false);

    s_initialized = true;
    return IR_STATUS_OK;
}

/**
 * @brief  Disable INTB, stop hardware, clear framework state.
 */
void ir_handler_deinit(void)
{
    ir_hal_intb_enable(false);
    ir_sensor_driver_disable();
    ir_response_manager_deinit();
    memset(&s_ctx, 0, sizeof(s_ctx));
    s_initialized = false;
}

/* =========================================================================
 * Public API – SENSOR_HANDLER_INIT_REQUEST
 * ========================================================================= */

/**
 * @brief  Handle SENSOR_HANDLER_INIT_REQUEST.
 *         Init sequence: hardware init → configure registers → send response.
 */
void ir_handler_handle_init(void)
{
    IRStatus    status;
    IRBistFault fault;
    IRState     new_state;
    IRStatus    validate_status;

    if (!s_initialized) { return; }

    memset(&fault, 0, sizeof(fault));

    /* Validate transition */
    if (!ir_sm_validate(IR_EVENT_INIT_REQUEST, &validate_status)) {
        ir_response_send_init(validate_status);
        return;
    }

    /* ── Step 1: Hardware init (RSTB + BIST check) ─────────────────── */
    status = ir_sensor_driver_init(&fault);

    if (status == IR_STATUS_BIST_CRITICAL_FAULT) {
        /* Critical fault: e-fuse error requires RSTB – store and error */
        _handle_bist_fault(&fault, status);
        ir_response_send_init(status);
        return;
    }

    if (status != IR_STATUS_OK) {
        new_state = ir_sm_apply_result(IR_EVENT_INIT_REQUEST, status);
        if (new_state == IR_STATE_ERROR) {
            ir_response_send_async_error(status);
        }
        ir_response_send_init(status);
        return;
    }

    /* ── Step 2: Configure sensor registers ───────────────────────── */
    status = ir_sensor_driver_configure(&s_ctx.config);
    if (status != IR_STATUS_OK) {
        new_state = ir_sm_apply_result(IR_EVENT_INIT_REQUEST, status);
        if (new_state == IR_STATE_ERROR) {
            ir_response_send_async_error(status);
        }
        ir_response_send_init(status);
        return;
    }

    /* ── Success ──────────────────────────────────────────────────── */
    ir_sm_apply_result(IR_EVENT_INIT_REQUEST, IR_STATUS_OK);
    ir_response_send_init(IR_STATUS_OK);
}

/* =========================================================================
 * Public API – SENSOR_HANDLER_ACTIVATE_REQUEST
 * ========================================================================= */

/**
 * @brief  Handle SENSOR_HANDLER_ACTIVATE_REQUEST.
 *         Enable sensor, enable INTB, confirm INT_ACTIVE_DONE.
 */
void ir_handler_handle_activate(void)
{
    IRStatus    status;
    IRBistFault fault;
    IRState     new_state;
    IRStatus    validate_status;

    if (!s_initialized) { return; }

    memset(&fault, 0, sizeof(fault));

    if (!ir_sm_validate(IR_EVENT_ACTIVATE_REQUEST, &validate_status)) {
        ir_response_send_activate(validate_status);
        return;
    }

    /* Enable INTB before starting sensing */
    status = ir_hal_intb_register(_intb_isr, NULL);
    if (status != IR_STATUS_OK) {
        ir_response_send_activate(IR_STATUS_ERROR);
        return;
    }
    ir_hal_intb_enable(true);

    /* Start sensing loop and wait for confirmation */
    status = ir_sensor_driver_enable(&fault);

    if (status == IR_STATUS_BIST_SAFETY_FAULT ||
        status == IR_STATUS_BIST_CRITICAL_FAULT) {
        ir_hal_intb_enable(false);
        _handle_bist_fault(&fault, status);
        ir_response_send_activate(status);
        return;
    }

    new_state = ir_sm_apply_result(IR_EVENT_ACTIVATE_REQUEST, status);
    if (new_state == IR_STATE_ERROR) {
        ir_hal_intb_enable(false);
        ir_response_send_async_error(status);
    }
    ir_response_send_activate(status);
}

/* =========================================================================
 * Public API – SENSOR_HANDLER_SUSPEND_REQUEST
 * ========================================================================= */

/**
 * @brief  Handle SENSOR_HANDLER_SUSPEND_REQUEST.
 *         Disable INTB and pause sensing.
 */
void ir_handler_handle_suspend(void)
{
    IRStatus status;
    IRState  new_state;
    IRStatus validate_status;

    if (!s_initialized) { return; }

    if (!ir_sm_validate(IR_EVENT_SUSPEND_REQUEST, &validate_status)) {
        ir_response_send_suspend(validate_status);
        return;
    }

    status = ir_sensor_driver_suspend();

    new_state = ir_sm_apply_result(IR_EVENT_SUSPEND_REQUEST, status);
    if (new_state == IR_STATE_ERROR) {
        ir_response_send_async_error(status);
    }
    ir_response_send_suspend(status);
}

/* =========================================================================
 * Public API – SENSOR_HANDLER_RESUME_REQUEST
 * ========================================================================= */

/**
 * @brief  Handle SENSOR_HANDLER_RESUME_REQUEST.
 *         Re-enable INTB and restart sensing.
 */
void ir_handler_handle_resume(void)
{
    IRStatus    status;
    IRBistFault fault;
    IRState     new_state;
    IRStatus    validate_status;

    if (!s_initialized) { return; }

    memset(&fault, 0, sizeof(fault));

    if (!ir_sm_validate(IR_EVENT_RESUME_REQUEST, &validate_status)) {
        ir_response_send_resume(validate_status);
        return;
    }

    status = ir_sensor_driver_resume(&fault);

    if (status == IR_STATUS_BIST_SAFETY_FAULT ||
        status == IR_STATUS_BIST_CRITICAL_FAULT) {
        _handle_bist_fault(&fault, status);
        ir_response_send_resume(status);
        return;
    }

    new_state = ir_sm_apply_result(IR_EVENT_RESUME_REQUEST, status);
    if (new_state == IR_STATE_ERROR) {
        ir_hal_intb_enable(false);
        ir_response_send_async_error(status);
    }
    ir_response_send_resume(status);
}

/* =========================================================================
 * Public API – SENSOR_HANDLER_RESET_REQUEST
 * ========================================================================= */

/**
 * @brief  Handle SENSOR_HANDLER_RESET_REQUEST.
 *         Valid from INITIALIZED, ACTIVE, SUSPENDED, ERROR.
 *         Always returns to UN_INITIALIZED.
 */
void ir_handler_handle_reset(void)
{
    IRStatus validate_status;

    if (!s_initialized) { return; }

    if (!ir_sm_validate(IR_EVENT_RESET_REQUEST, &validate_status)) {
        ir_response_send_reset(validate_status);
        return;
    }

    /* If arriving from ERROR with a critical fault, run RSTB recovery */
    if (s_ctx.current_state == IR_STATE_ERROR &&
        s_ctx.last_bist_fault.type == IR_BIST_FAULT_CRITICAL) {
        _rstb_recovery();
    }

    /* Stop hardware */
    ir_hal_intb_enable(false);
    ir_sensor_driver_disable();

    /* Clear fault context */
    ir_hal_critical_enter();
    memset(&s_ctx.last_bist_fault, 0, sizeof(s_ctx.last_bist_fault));
    s_ctx.last_error       = IR_STATUS_OK;
    s_ctx.wear_state       = IR_WEAR_STATE_UNKNOWN;
    s_ctx.debounce_counter = 0U;
    ir_hal_critical_exit();

    /* Transition to UN_INITIALIZED */
    ir_sm_change_state(IR_STATE_UN_INITIALIZED);

    ir_response_send_reset(IR_STATUS_OK);
}

/* =========================================================================
 * Public API – SENSOR_HANDLER_QUERY_REQUEST
 * ========================================================================= */

/**
 * @brief  Handle SENSOR_HANDLER_QUERY_REQUEST (valid from all states).
 */
void ir_handler_handle_query(void)
{
    if (!s_initialized) { return; }
    /* No state change; just respond with current state + last error */
    ir_response_send_query(s_ctx.last_error);
}

/* =========================================================================
 * Public API – SENSOR_HANDLER_READ_REGISTER_REQUEST
 * ========================================================================= */

/**
 * @brief  Handle SENSOR_HANDLER_READ_REGISTER_REQUEST.
 *         Valid from ACTIVE (and ERROR for diagnostics).
 */
void ir_handler_handle_read_register(uint8_t reg_addr)
{
    IRStatus validate_status;
    IRStatus status;
    uint8_t  value = 0U;

    if (!s_initialized) { return; }

    if (!ir_sm_validate(IR_EVENT_READ_REGISTER_REQUEST, &validate_status)) {
        ir_response_send_read_register(validate_status, 0U);
        return;
    }

    status = ir_sensor_driver_read_register(reg_addr, &value);
    ir_response_send_read_register(status, value);
}

/* =========================================================================
 * Public API – SENSOR_HANDLER_IRQ_CALLBACK
 * ========================================================================= */

/**
 * @brief  Process INTB assertion from the sensor (called from EINT ISR).
 *
 * @details Only acts when in ACTIVE state. Any other state: clears interrupt
 *          and returns silently (no wear event generated).
 */
void ir_handler_handle_irq_callback(void)
{
    IRStatus    status;
    IRBistFault fault;
    IRWearState wear;
    uint8_t     reg61 = 0U;

    if (!s_initialized) { return; }

    /* ── Guard: only process IRQ in ACTIVE state ──────────────────── */
    if (ir_sm_get_state() != IR_STATE_ACTIVE) {
        /* Clear interrupt to release INTB; do not generate wear event */
        ir_sensor_driver_clear_interrupt();
        return;
    }

    memset(&fault, 0, sizeof(fault));

    /* ── Read status register ─────────────────────────────────────── */
    status = ir_hal_reg_read(REG_ATLXACCM2_USER_INT_STATUS, &reg61);
    if (status != IR_STATUS_OK) {
        ir_sensor_driver_clear_interrupt();
        return;
    }

    /* ── BIST error during sensing? ───────────────────────────────── */
    if (reg61 & INT_ERR_MASK) {
        ir_sensor_driver_self_test(&fault);
        _handle_bist_fault(&fault, IR_STATUS_BIST_SAFETY_FAULT);
        /* Do NOT clear interrupt for critical faults */
        if (fault.type != IR_BIST_FAULT_CRITICAL) {
            ir_sensor_driver_clear_interrupt();
        }
        ir_response_send_irq_callback(IR_STATUS_BIST_SAFETY_FAULT,
                                       IR_WEAR_STATE_UNKNOWN);
        return;
    }

    /* ── Sensing complete – read ADC data ─────────────────────────── */
    if (reg61 & INT_ACTIVE_DONE_MASK) {
        status = ir_sensor_driver_read_measurement(&s_ctx.measurement);
        ir_sensor_driver_clear_interrupt();

        if (status != IR_STATUS_OK) {
            ir_response_send_irq_callback(status, IR_WEAR_STATE_UNKNOWN);
            return;
        }

        /* ── Wear detection ───────────────────────────────────────── */
        wear = _detect_wear();
        if (wear != IR_WEAR_STATE_UNKNOWN) {
            /* Only notify when state actually changes after debounce */
            ir_response_send_irq_callback(IR_STATUS_OK, wear);
        }
    } else {
        /* Spurious interrupt – clear and ignore */
        ir_sensor_driver_clear_interrupt();
    }
}

/* =========================================================================
 * Public API – Accessors
 * ========================================================================= */

/**
 * @brief  Return current handler state.
 */
IRState ir_handler_get_state(void)
{
    return ir_sm_get_state();
}

/**
 * @brief  Return pointer to the last measurement data (read-only).
 */
const IRMeasurementData *ir_handler_get_measurement(void)
{
    return &s_ctx.measurement;
}
