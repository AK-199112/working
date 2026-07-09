/**
 * @file    ir_hal.c
 * @brief   Platform-independent HAL core – forwards calls through the
 *          registered @ref IRHalOps vtable.
 *
 * @details This translation unit owns the global vtable pointer and
 *          implements the thin wrapper functions declared in ir_hal.h.
 *          It contains no platform-specific code.
 *
 * @author  IR Sensor Handler Team
 * @date    2024
 */

#include "ir_hal.h"
#include "ir_sensor_reg.h"
#include <stddef.h>

/* =========================================================================
 * Module-private state
 * ========================================================================= */

/** @brief Pointer to the active platform vtable (set by ir_hal_init). */
static const IRHalOps *s_ops = NULL;

/* =========================================================================
 * Public API
 * ========================================================================= */

/**
 * @brief  Validate and store the platform vtable.
 */
IRStatus ir_hal_init(const IRHalOps *ops)
{
    if (ops == NULL)                        { return IR_STATUS_INVALID_PARAM; }
    if (ops->i2c_write               == NULL) { return IR_STATUS_INVALID_PARAM; }
    if (ops->i2c_read                == NULL) { return IR_STATUS_INVALID_PARAM; }
    if (ops->rstb_set                == NULL) { return IR_STATUS_INVALID_PARAM; }
    if (ops->intb_register_callback  == NULL) { return IR_STATUS_INVALID_PARAM; }
    if (ops->intb_enable             == NULL) { return IR_STATUS_INVALID_PARAM; }
    if (ops->delay_ms                == NULL) { return IR_STATUS_INVALID_PARAM; }
    if (ops->delay_us                == NULL) { return IR_STATUS_INVALID_PARAM; }
    if (ops->critical_enter          == NULL) { return IR_STATUS_INVALID_PARAM; }
    if (ops->critical_exit           == NULL) { return IR_STATUS_INVALID_PARAM; }

    s_ops = ops;
    return IR_STATUS_OK;
}

/**
 * @brief  Clear the vtable pointer.
 */
void ir_hal_deinit(void)
{
    s_ops = NULL;
}

/**
 * @brief  Write a single register: sends [reg_addr, value] over I2C.
 */
IRStatus ir_hal_reg_write(uint8_t reg_addr, uint8_t value)
{
    uint8_t buf[2] = { reg_addr, value };
    if (s_ops == NULL) { return IR_STATUS_ERROR; }
    return s_ops->i2c_write(ATLXACCM2_I2C_SLAVE_ADDR, buf, 2U);
}

/**
 * @brief  Read a single register via send-to-receive I2C transaction.
 */
IRStatus ir_hal_reg_read(uint8_t reg_addr, uint8_t *value)
{
    if (s_ops == NULL || value == NULL) { return IR_STATUS_INVALID_PARAM; }
    return s_ops->i2c_read(ATLXACCM2_I2C_SLAVE_ADDR, reg_addr, value, 1U);
}

/**
 * @brief  Write a register then read it back and compare (masked).
 */
IRStatus ir_hal_reg_write_verify(uint8_t reg_addr, uint8_t value, uint8_t mask)
{
    IRStatus status;
    uint8_t  readback = 0U;

    status = ir_hal_reg_write(reg_addr, value);
    if (status != IR_STATUS_OK) { return status; }

    status = ir_hal_reg_read(reg_addr, &readback);
    if (status != IR_STATUS_OK) { return status; }

    if ((readback & mask) != (value & mask)) { return IR_STATUS_ERROR; }

    return IR_STATUS_OK;
}

/** @brief Drive RSTB pin. */
void ir_hal_rstb_set(bool high)
{
    if (s_ops != NULL) { s_ops->rstb_set(high); }
}

/** @brief Register INTB callback. */
IRStatus ir_hal_intb_register(IRHalIntbCallback callback, void *user_data)
{
    if (s_ops == NULL) { return IR_STATUS_ERROR; }
    return s_ops->intb_register_callback(callback, user_data);
}

/** @brief Enable or disable INTB. */
void ir_hal_intb_enable(bool enable)
{
    if (s_ops != NULL) { s_ops->intb_enable(enable); }
}

/** @brief Millisecond delay. */
void ir_hal_delay_ms(uint32_t ms)
{
    if (s_ops != NULL) { s_ops->delay_ms(ms); }
}

/** @brief Microsecond delay. */
void ir_hal_delay_us(uint32_t us)
{
    if (s_ops != NULL) { s_ops->delay_us(us); }
}

/** @brief Enter critical section. */
void ir_hal_critical_enter(void)
{
    if (s_ops != NULL) { s_ops->critical_enter(); }
}

/** @brief Exit critical section. */
void ir_hal_critical_exit(void)
{
    if (s_ops != NULL) { s_ops->critical_exit(); }
}
