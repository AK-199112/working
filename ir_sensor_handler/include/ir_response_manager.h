/**
 * @file    ir_response_manager.h
 * @brief   Response manager – formats and dispatches all
 *          SENSOR_HANDLER_* responses to Sensor Manager.
 *
 * @author  IR Sensor Handler Team
 * @date    2024
 */

#ifndef IR_RESPONSE_MANAGER_H
#define IR_RESPONSE_MANAGER_H

#include "ir_types.h"

#ifdef __cplusplus
extern "C" {
#endif

/**
 * @brief   Initialise the response manager.
 *
 * @param[in] cb         Sensor Manager response callback.
 * @param[in] user_data  Forwarded to @p cb on each dispatch.
 * @param[in] ctx        Shared IRContext for attaching state/error info.
 * @return    IR_STATUS_OK or IR_STATUS_INVALID_PARAM.
 */
IRStatus ir_response_manager_init(IRResponseCallback cb, void *user_data,
                                   const IRContext *ctx);

/** @brief Release callback registration. */
void ir_response_manager_deinit(void);

/** @brief Send SENSOR_HANDLER_INIT_RESPONSE. */
void ir_response_send_init(IRStatus status);
/** @brief Send SENSOR_HANDLER_ACTIVATE_RESPONSE. */
void ir_response_send_activate(IRStatus status);
/** @brief Send SENSOR_HANDLER_SUSPEND_RESPONSE. */
void ir_response_send_suspend(IRStatus status);
/** @brief Send SENSOR_HANDLER_RESUME_RESPONSE. */
void ir_response_send_resume(IRStatus status);
/** @brief Send SENSOR_HANDLER_RESET_RESPONSE. */
void ir_response_send_reset(IRStatus status);
/** @brief Send SENSOR_HANDLER_QUERY_RESPONSE. */
void ir_response_send_query(IRStatus status);
/** @brief Send SENSOR_HANDLER_READ_REGISTER_RESPONSE. */
void ir_response_send_read_register(IRStatus status, uint8_t reg_value);
/** @brief Send SENSOR_HANDLER_IRQ_CALLBACK with wear detection result. */
void ir_response_send_irq_callback(IRStatus status, IRWearState wear_state);
/** @brief Send async error event (SENSOR_HANDLER_ASYNC_EVENT / ERROR). */
void ir_response_send_async_error(IRStatus status);

#ifdef __cplusplus
}
#endif

#endif /* IR_RESPONSE_MANAGER_H */
