/**
 * @file    ir_shell_activity.h
 * @brief   Airoha UI Shell activity interface for the IR sensor handler.
 *
 * @details In the Airoha AB1595 framework all processing that originates
 *          from an ISR (e.g. INTB falling edge) must be deferred to a task
 *          context via @c ui_shell_send_event(). This module:
 *
 *            -  Defines the UI Shell event group and event IDs used by the
 *               IR sensor handler.
 *            -  Declares @ref ir_sensor_activity_proc(), the activity
 *               procedure registered with
 *               @code
 *                 ui_shell_start_activity(NULL,
 *                                        ir_sensor_activity_proc,
 *                                        ACTIVITY_PRIORITY_IDLE_BACKGROUND,
 *                                        NULL, 0);
 *               @endcode
 *            -  Declares helper functions for posting events to the activity
 *               from both task and ISR contexts.
 *
 *          Message flow:
 *          @code
 *          Sensor Manager task
 *                │  ui_shell_send_event(IR_EVENT_GROUP, IR_EVT_INIT_REQUEST)
 *                ▼
 *          ir_sensor_activity_proc()  ←─── INTB ISR (ui_shell_send_event, from_isr=true)
 *                │
 *                ▼
 *          ir_handler_handle_*()
 *                │
 *                ▼
 *          IRResponseCallback  → Sensor Manager
 *          @endcode
 *
 * @note    Only this file and ir_hal_ab1595.c include Airoha SDK headers.
 *          All logic above ir_handler.h is platform-independent.
 *
 * @author  IR Sensor Handler Team
 * @date    2024
 */

#ifndef IR_SHELL_ACTIVITY_H
#define IR_SHELL_ACTIVITY_H

/* ── Airoha UI Shell SDK ──────────────────────────────────────────────────── */
#include "ui_shell_activity.h"
#include "ui_shell_manager.h"

/* ── IR handler framework ────────────────────────────────────────────────── */
#include "ir_types.h"
#include "ir_handler.h"

#include <stdint.h>
#include <stdbool.h>

#ifdef __cplusplus
extern "C" {
#endif

/* =========================================================================
 * UI Shell event group
 * =========================================================================
 * Event groups must be unique across the application. Align with the
 * project's central event-group registry (typically in apps_events.h).
 * ========================================================================= */

/**
 * @brief   UI Shell event group for all IR sensor handler events.
 *
 * @note    Update this value to match the project's event-group allocation.
 *          Typical Airoha range for application events: 0x20 – 0x3F.
 */
#ifndef EVENT_GROUP_IR_SENSOR
#define EVENT_GROUP_IR_SENSOR           (0x28U)
#endif

/* =========================================================================
 * Event IDs within EVENT_GROUP_IR_SENSOR
 * =========================================================================
 * These map 1-to-1 with the SENSOR_HANDLER_* messages so the activity proc
 * can dispatch directly to the matching ir_handler_handle_*() function.
 * ========================================================================= */

/**
 * @brief   UI Shell event IDs for the IR sensor activity.
 */
typedef enum {
    IR_EVT_INIT_REQUEST          = 0x00U, /**< SENSOR_HANDLER_INIT_REQUEST.           */
    IR_EVT_ACTIVATE_REQUEST      = 0x01U, /**< SENSOR_HANDLER_ACTIVATE_REQUEST.       */
    IR_EVT_SUSPEND_REQUEST       = 0x02U, /**< SENSOR_HANDLER_SUSPEND_REQUEST.        */
    IR_EVT_RESUME_REQUEST        = 0x03U, /**< SENSOR_HANDLER_RESUME_REQUEST.         */
    IR_EVT_RESET_REQUEST         = 0x04U, /**< SENSOR_HANDLER_RESET_REQUEST.          */
    IR_EVT_QUERY_REQUEST         = 0x05U, /**< SENSOR_HANDLER_QUERY_REQUEST.          */
    IR_EVT_READ_REGISTER_REQUEST = 0x06U, /**< SENSOR_HANDLER_READ_REGISTER_REQUEST.  */
    IR_EVT_IRQ_CALLBACK          = 0x07U, /**< SENSOR_HANDLER_IRQ_CALLBACK (from ISR).*/
} IRShellEventId;

/* =========================================================================
 * Event data payloads
 * =========================================================================
 * Passed as the @c extra_data / @c data_len arguments to ui_shell_send_event.
 * ========================================================================= */

/**
 * @brief   Payload for IR_EVT_READ_REGISTER_REQUEST.
 */
typedef struct {
    uint8_t reg_addr;   /**< Register address to read. */
} IRShellReadRegPayload;

/* =========================================================================
 * Activity start / stop
 * ========================================================================= */

/**
 * @brief   Start the IR sensor UI Shell activity.
 *
 * @details Calls:
 *          @code
 *          ui_shell_start_activity(NULL,
 *                                  ir_sensor_activity_proc,
 *                                  ACTIVITY_PRIORITY_IDLE_BACKGROUND,
 *                                  NULL, 0);
 *          @endcode
 *
 *          Must be called from an existing UI Shell activity context
 *          (e.g. the main application activity) after ir_hal_init() and
 *          ir_handler_init() have completed.
 */
void ir_shell_activity_start(void);

/**
 * @brief   Stop the IR sensor UI Shell activity and free resources.
 */
void ir_shell_activity_stop(void);

/* =========================================================================
 * Event posting helpers
 * =========================================================================
 * Use these instead of calling ui_shell_send_event() directly to keep the
 * event group / ID pairing in one place.
 * ========================================================================= */

/**
 * @brief   Post an IR sensor event from task context.
 *
 * @param[in] event_id    One of the @ref IRShellEventId values.
 * @param[in] data        Optional payload pointer (may be NULL).
 * @param[in] data_len    Byte size of @p data (0 if data is NULL).
 */
void ir_shell_send_event(IRShellEventId event_id,
                          void *data, uint32_t data_len);

/**
 * @brief   Post an IR sensor event from ISR context.
 *
 * @details Sets @c from_isr = true in ui_shell_send_event() so the shell
 *          uses its ISR-safe queue path. Must only be called from INTB ISR
 *          or equivalent interrupt context.
 *
 * @param[in] event_id    One of the @ref IRShellEventId values.
 * @param[in] data        Optional payload pointer (may be NULL).
 * @param[in] data_len    Byte size of @p data (0 if data is NULL).
 */
void ir_shell_send_event_from_isr(IRShellEventId event_id,
                                   void *data, uint32_t data_len);

/* =========================================================================
 * Activity procedure
 * =========================================================================
 * Registered as the proc argument to ui_shell_start_activity().
 * Not intended to be called directly.
 * ========================================================================= */

/**
 * @brief   IR sensor UI Shell activity procedure.
 *
 * @details Handles the following UI Shell event groups:
 *            - EVENT_GROUP_UI_SHELL_SYSTEM: init / deinit lifecycle.
 *            - EVENT_GROUP_IR_SENSOR:       all IR sensor request events.
 *
 * @param[in] self        Activity instance provided by the shell.
 * @param[in] event_group UI Shell event group identifier.
 * @param[in] event_id    Event identifier within @p event_group.
 * @param[in] extra_data  Optional event payload.
 * @param[in] data_len    Byte size of @p extra_data.
 * @return    true if the event was consumed; false to let it propagate.
 */
bool ir_sensor_activity_proc(ui_shell_activity_t *self,
                               uint32_t event_group,
                               uint32_t event_id,
                               void *extra_data,
                               size_t data_len);

#ifdef __cplusplus
}
#endif

#endif /* IR_SHELL_ACTIVITY_H */
