/**
 * @file    ir_shell_activity.c
 * @brief   Airoha AB1595 UI Shell activity implementation for the
 *          IR sensor handler.
 *
 * @details This is the glue layer between the Airoha UI Shell event bus
 *          and the platform-independent IR handler framework.
 *
 *          Responsibilities:
 *            1. Start the activity via ui_shell_start_activity() so the
 *               IR handler runs in a proper task context.
 *            2. Receive UI Shell events (from Sensor Manager and from the
 *               INTB ISR) and dispatch them to the matching
 *               ir_handler_handle_*() function.
 *            3. Post events from ISR context safely using
 *               ui_shell_send_event(from_isr = true).
 *
 *          AB1595 UI Shell event handling lifecycle:
 *          @code
 *          EVENT_GROUP_UI_SHELL_SYSTEM / EVENT_ID_SHELL_SYSTEM_ON_CREATE
 *              └─► ir_sensor_activity_proc() first entry
 *                    ├─ ir_hal_ab1595_get_ops() + ir_hal_init()
 *                    └─ ir_handler_init()
 *
 *          EVENT_GROUP_IR_SENSOR / IR_EVT_INIT_REQUEST
 *              └─► ir_handler_handle_init()
 *                    └─► IRResponseCallback → Sensor Manager
 *
 *          INTB ISR  →  ui_shell_send_event(from_isr=true, IR_EVT_IRQ_CALLBACK)
 *              └─► ir_handler_handle_irq_callback()
 *                    └─► IRResponseCallback → Sensor Manager
 *          @endcode
 *
 * @author  IR Sensor Handler Team
 * @date    2024
 */

/* ── Airoha AB1595 SDK headers ────────────────────────────────────────────── */
#include "ui_shell_activity.h"
#include "ui_shell_manager.h"
#include "ui_shell_system_event.h"  /* EVENT_GROUP_UI_SHELL_SYSTEM definitions */

/* ── Platform HAL ────────────────────────────────────────────────────────── */
#include "ir_shell_activity.h"
#include "ir_hal_ab1595.h"
#include "ir_hal.h"
#include "ir_handler.h"
#include "ir_sensor_reg.h"

#include <string.h>
#include <stddef.h>

/* =========================================================================
 * Module-private state
 * ========================================================================= */

/** @brief Whether the activity has been successfully created by the shell. */
static bool s_activity_running = false;

/* =========================================================================
 * Default sensor configuration
 * =========================================================================
 * Override by modifying before calling ir_shell_activity_start(), or by
 * defining a project-specific ir_sensor_default_config() function.
 * ========================================================================= */

/**
 * @brief   Default sensor hardware configuration used at activity creation.
 *
 * @details Values match the ATLXACCM2 header defaults plus typical wear-
 *          detection thresholds. Tune wear_in_threshold, wear_out_threshold,
 *          and debounce_count for the specific earbud acoustic cavity.
 */
static const IRSensorConfig k_default_sensor_cfg = {
    .tia_gain            = 0x00U,  /**< 1x (lowest gain; increase if signal weak) */
    .tx_dac_t0           = 0x96U,  /**< ~30 mA LED current, Time Slot 0           */
    .tx_dac_t1           = 0x96U,  /**< ~30 mA LED current, Time Slot 1           */
    .tx_pulse_num_t0     = 0x00U,  /**< 1 pulse per slot                          */
    .tx_pulse_num_t1     = 0x00U,
    .tx_iw_t0            = 0x08U,  /**< ~21 µs pulse width                        */
    .tx_iw_t1            = 0x08U,
    .slew_rate           = 0x00U,  /**< 1-step slew (fastest)                     */
    .t1_enable           = true,   /**< Dual-slot sensing enabled                  */
    .channel_swap        = false,  /**< LED_A0 = T0, LED_A1 = T1                  */
    .normalize_mode      = true,   /**< Use normalized ADC output (0x68–0x6F)      */
    .wear_in_threshold   = 1000U,  /**< ADC counts above which ear is detected    */
    .wear_out_threshold  = 300U,   /**< ADC counts below which ear is removed     */
    .debounce_count      = 3U,     /**< Consecutive confirmations required         */
};

/* =========================================================================
 * Forward declarations
 * ========================================================================= */

static void _sensor_manager_response_cb(const IRResponsePayload *payload,
                                         void *user_data);
static void _handle_ir_sensor_event(uint32_t event_id,
                                     void *extra_data,
                                     size_t data_len);

/* =========================================================================
 * Activity lifecycle helpers
 * ========================================================================= */

/**
 * @brief   One-time setup called on EVENT_ID_SHELL_SYSTEM_ON_CREATE.
 *
 * @details Initialises the AB1595 HAL, registers the INTB callback (via
 *          ir_handler_init which calls ir_hal_intb_register internally),
 *          and starts the handler framework.
 *
 * @return  true if all init steps succeeded; false on any failure.
 */
static bool _on_create(void)
{
    IRStatus       status;
    IRHalOps       ops;
    IRHandlerConfig cfg;

    /* ── 1. Populate AB1595 HAL vtable and init I2C / GPIO / EINT ── */
    ir_hal_ab1595_get_ops(&ops);

    status = ir_hal_init(&ops);
    if (status != IR_STATUS_OK) {
        return false;
    }

    /* ── 2. Build handler config and start framework ──────────────── */
    memset(&cfg, 0, sizeof(cfg));
    cfg.sensor              = k_default_sensor_cfg;
    cfg.response_cb         = _sensor_manager_response_cb;
    cfg.response_user_data  = NULL;

    status = ir_handler_init(&cfg);
    if (status != IR_STATUS_OK) {
        ir_hal_deinit();
        return false;
    }

    return true;
}

/**
 * @brief   Cleanup called on EVENT_ID_SHELL_SYSTEM_ON_DESTROY.
 */
static void _on_destroy(void)
{
    ir_handler_deinit();
    ir_hal_deinit();
    s_activity_running = false;
}

/* =========================================================================
 * Sensor Manager response callback
 * =========================================================================
 * Called from ir_handler_handle_*() after every operation. This is the
 * outbound path back to Sensor Manager – adapt to your project's IPC
 * mechanism (e.g. another ui_shell_send_event, a message queue, a direct
 * callback registration, etc.).
 * ========================================================================= */

/**
 * @brief   Forward IR handler responses to Sensor Manager.
 *
 * @details The Sensor Manager response is posted as a UI Shell event so
 *          that Sensor Manager processes it in its own task context. Adapt
 *          the event group / ID to match your project's Sensor Manager
 *          event definitions.
 *
 * @param[in] payload    Response payload from the IR handler.
 * @param[in] user_data  Unused; reserved for future use.
 */
static void _sensor_manager_response_cb(const IRResponsePayload *payload,
                                         void *user_data)
{
    (void)user_data;

    if (payload == NULL) { return; }

    /*
     * PROJECT INTEGRATION POINT
     * ─────────────────────────
     * Replace the ui_shell_send_event() call below with your project's
     * actual Sensor Manager IPC mechanism. The payload carries:
     *
     *   payload->event      – originating IREvent
     *   payload->status     – IRStatus (IR_STATUS_OK on success)
     *   payload->state      – current IRState
     *   payload->wear_state – IR_WEAR_STATE_WORN / REMOVED / UNKNOWN
     *   payload->reg_value  – register value for READ_REGISTER_REQUEST
     *   payload->bist_fault – decoded BIST fault snapshot on BIST errors
     *
     * Example using a hypothetical Sensor Manager event group:
     */
    ui_shell_send_event(
        false,                              /* not from ISR                  */
        EVENT_PRIORITY_MIDDLE,              /* deliver at normal priority    */
        EVENT_GROUP_SENSOR_MANAGER_REPORT,  /* replace with your event group */
        (uint32_t)payload->event,           /* event ID = originating event  */
        (void *)payload,                    /* payload pointer               */
        sizeof(IRResponsePayload),          /* payload size                  */
        NULL,                               /* no specific destination proc  */
        0U                                  /* no delay                      */
    );
}

/* =========================================================================
 * IR sensor event dispatcher
 * ========================================================================= */

/**
 * @brief   Dispatch an IR_EVT_* event to the matching ir_handler_handle_*().
 *
 * @details Called from the activity proc when event_group == EVENT_GROUP_IR_SENSOR.
 *          All blocking I2C and timing operations happen here, in task context,
 *          so it is safe to call the driver functions that use
 *          ir_hal_delay_ms() and ir_hal_delay_us().
 *
 * @param[in] event_id    One of the @ref IRShellEventId values.
 * @param[in] extra_data  Optional event payload (may be NULL).
 * @param[in] data_len    Byte size of @p extra_data.
 */
static void _handle_ir_sensor_event(uint32_t event_id,
                                     void *extra_data,
                                     size_t data_len)
{
    (void)data_len; /* length validated by each handler where needed */

    switch ((IRShellEventId)event_id) {

        case IR_EVT_INIT_REQUEST:
            ir_handler_handle_init();
            break;

        case IR_EVT_ACTIVATE_REQUEST:
            ir_handler_handle_activate();
            break;

        case IR_EVT_SUSPEND_REQUEST:
            ir_handler_handle_suspend();
            break;

        case IR_EVT_RESUME_REQUEST:
            ir_handler_handle_resume();
            break;

        case IR_EVT_RESET_REQUEST:
            ir_handler_handle_reset();
            break;

        case IR_EVT_QUERY_REQUEST:
            ir_handler_handle_query();
            break;

        case IR_EVT_READ_REGISTER_REQUEST:
            if (extra_data != NULL && data_len >= sizeof(IRShellReadRegPayload)) {
                const IRShellReadRegPayload *p =
                    (const IRShellReadRegPayload *)extra_data;
                ir_handler_handle_read_register(p->reg_addr);
            }
            break;

        case IR_EVT_IRQ_CALLBACK:
            /* Deferred from INTB ISR via ui_shell_send_event(from_isr=true) */
            ir_handler_handle_irq_callback();
            break;

        default:
            /* Unknown event – silently ignore */
            break;
    }
}

/* =========================================================================
 * UI Shell activity procedure
 * ========================================================================= */

/**
 * @brief   IR sensor handler UI Shell activity procedure.
 *
 * @details The Airoha shell calls this function for every event destined for
 *          this activity. The function handles two event groups:
 *
 *            - EVENT_GROUP_UI_SHELL_SYSTEM: activity lifecycle (create /
 *              destroy / pre-create).
 *            - EVENT_GROUP_IR_SENSOR: all IR sensor request events posted by
 *              Sensor Manager or deferred from the INTB ISR.
 *
 * @param[in] self        Shell-managed activity instance.
 * @param[in] event_group UI Shell event group.
 * @param[in] event_id    Event identifier within @p event_group.
 * @param[in] extra_data  Optional event payload.
 * @param[in] data_len    Size of @p extra_data in bytes.
 * @return    true if consumed; false to allow propagation to lower activities.
 */
bool ir_sensor_activity_proc(ui_shell_activity_t *self,
                               uint32_t event_group,
                               uint32_t event_id,
                               void *extra_data,
                               size_t data_len)
{
    bool consumed = false;

    (void)self;

    switch (event_group) {

        /* ── Shell system events ─────────────────────────────────────── */
        case EVENT_GROUP_UI_SHELL_SYSTEM: {
            switch (event_id) {

                case EVENT_ID_SHELL_SYSTEM_ON_CREATE:
                    /*
                     * First event delivered to a newly started activity.
                     * Perform all one-time hardware and framework init here.
                     */
                    s_activity_running = _on_create();
                    consumed = true;
                    break;

                case EVENT_ID_SHELL_SYSTEM_ON_DESTROY:
                    /*
                     * Activity is being torn down – clean up hardware and
                     * release all resources.
                     */
                    _on_destroy();
                    consumed = true;
                    break;

                case EVENT_ID_SHELL_SYSTEM_ON_RESUME:
                    /* Activity regains focus – no action needed. */
                    consumed = false;
                    break;

                case EVENT_ID_SHELL_SYSTEM_ON_PAUSE:
                    /* Activity loses focus – no action needed. */
                    consumed = false;
                    break;

                default:
                    break;
            }
            break;
        }

        /* ── IR sensor handler events ────────────────────────────────── */
        case EVENT_GROUP_IR_SENSOR: {
            if (s_activity_running) {
                _handle_ir_sensor_event(event_id, extra_data, data_len);
            }
            consumed = true;
            break;
        }

        default:
            break;
    }

    return consumed;
}

/* =========================================================================
 * Public: activity start / stop
 * ========================================================================= */

/**
 * @brief   Start the IR sensor activity in the UI Shell.
 *
 * @details The shell will call @ref ir_sensor_activity_proc() with
 *          EVENT_ID_SHELL_SYSTEM_ON_CREATE as the first event, which
 *          triggers HAL and handler initialisation.
 */
void ir_shell_activity_start(void)
{
    ui_shell_start_activity(NULL,                           /* no parent      */
                             ir_sensor_activity_proc,       /* activity proc  */
                             ACTIVITY_PRIORITY_IDLE_BACKGROUND, /* priority   */
                             NULL,                          /* no init params */
                             0U);                           /* params size    */
}

/**
 * @brief   Stop the IR sensor activity.
 */
void ir_shell_activity_stop(void)
{
    ui_shell_finish_activity(NULL, ir_sensor_activity_proc);
}

/* =========================================================================
 * Public: event posting helpers
 * ========================================================================= */

/**
 * @brief   Post an IR sensor event from task context.
 */
void ir_shell_send_event(IRShellEventId event_id,
                          void *data, uint32_t data_len)
{
    ui_shell_send_event(false,                       /* not from ISR     */
                         EVENT_PRIORITY_MIDDLE,
                         EVENT_GROUP_IR_SENSOR,
                         (uint32_t)event_id,
                         data,
                         data_len,
                         ir_sensor_activity_proc,    /* destination proc */
                         0U);                        /* no delay         */
}

/**
 * @brief   Post an IR sensor event from ISR context (INTB ISR).
 *
 * @details Uses the ISR-safe path of ui_shell_send_event() (from_isr=true).
 *          The data pointer must remain valid until the shell has dispatched
 *          the event; for single-byte events pass NULL and encode in event_id.
 */
void ir_shell_send_event_from_isr(IRShellEventId event_id,
                                   void *data, uint32_t data_len)
{
    ui_shell_send_event(true,                        /* from ISR – use ISR queue */
                         EVENT_PRIORITY_MIDDLE,
                         EVENT_GROUP_IR_SENSOR,
                         (uint32_t)event_id,
                         data,
                         data_len,
                         ir_sensor_activity_proc,
                         0U);
}
