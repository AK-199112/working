/**
 * @file    ir_hal.h
 * @brief   Platform-independent Hardware Abstraction Layer (HAL) interface
 *          for the IR sensor handler.
 *
 * @details Defines the minimal set of primitives the IR sensor driver
 *          requires from the underlying platform:
 *            - I2C read / write
 *            - RSTB GPIO control
 *            - INTB interrupt registration
 *            - Blocking delay
 *
 *          Platform-specific implementations (e.g. ir_hal_ab1595.c) must
 *          populate an @ref IRHalOps structure and call @ref ir_hal_init()
 *          before any driver operation.
 *
 * @author  IR Sensor Handler Team
 * @date    2024
 */

#ifndef IR_HAL_H
#define IR_HAL_H

#include <stdint.h>
#include <stdbool.h>
#include "ir_types.h"

#ifdef __cplusplus
extern "C" {
#endif

/* =========================================================================
 * INTB interrupt callback
 * ========================================================================= */

/**
 * @brief   Prototype for the INTB (interrupt-B) falling-edge callback.
 *
 * @details The HAL calls this from its EINT ISR or deferred task context
 *          when INTB asserts (active-low). The implementation must be ISR-
 *          safe or explicitly documented if it may not be.
 *
 * @param[in] user_data  Opaque pointer supplied at registration time.
 */
typedef void (*IRHalIntbCallback)(void *user_data);

/* =========================================================================
 * HAL operations vtable
 * ========================================================================= */

/**
 * @brief   Collection of function pointers that a platform HAL must supply.
 *
 * @details The driver calls through this vtable exclusively – no platform
 *          headers are included above the HAL boundary.
 *
 * @note    All fields are mandatory. Passing NULL for any function pointer
 *          causes @ref ir_hal_init() to return @ref IR_STATUS_INVALID_PARAM.
 */
typedef struct {
    /**
     * @brief Write @p length bytes to the I2C slave device.
     *
     * @param[in] slave_addr  7-bit I2C slave address (e.g. 0x39).
     * @param[in] data        Byte buffer: data[0] = register address,
     *                        data[1..] = values to write.
     * @param[in] length      Total number of bytes in @p data.
     * @return    IR_STATUS_OK on success, IR_STATUS_I2C_ERROR otherwise.
     */
    IRStatus (*i2c_write)(uint8_t slave_addr, const uint8_t *data, uint8_t length);

    /**
     * @brief Read @p length bytes from the I2C slave device.
     *
     * @details Issues a register-address write followed by a repeated-start
     *          read (standard I2C register read sequence).
     *
     * @param[in]  slave_addr  7-bit I2C slave address.
     * @param[in]  reg_addr    Register address to read from.
     * @param[out] buffer      Caller-supplied receive buffer.
     * @param[in]  length      Number of bytes to read.
     * @return     IR_STATUS_OK on success, IR_STATUS_I2C_ERROR otherwise.
     */
    IRStatus (*i2c_read)(uint8_t slave_addr, uint8_t reg_addr,
                         uint8_t *buffer, uint8_t length);

    /**
     * @brief Drive the RSTB GPIO pin.
     *
     * @param[in] high  true = logic HIGH (release reset),
     *                  false = logic LOW (assert reset).
     */
    void (*rstb_set)(bool high);

    /**
     * @brief Register a falling-edge callback on the INTB GPIO / EINT pin.
     *
     * @param[in] callback   Function to invoke on INTB falling edge.
     * @param[in] user_data  Forwarded to @p callback on each invocation.
     * @return    IR_STATUS_OK on success, IR_STATUS_ERROR otherwise.
     */
    IRStatus (*intb_register_callback)(IRHalIntbCallback callback,
                                       void *user_data);

    /**
     * @brief Enable / disable the INTB external interrupt.
     *
     * @param[in] enable  true = enable, false = disable.
     */
    void (*intb_enable)(bool enable);

    /**
     * @brief Block for at least @p ms milliseconds.
     *
     * @param[in] ms  Delay duration in milliseconds.
     */
    void (*delay_ms)(uint32_t ms);

    /**
     * @brief Block for at least @p us microseconds.
     *
     * @param[in] us  Delay duration in microseconds.
     */
    void (*delay_us)(uint32_t us);

    /**
     * @brief Enter a critical section (disable interrupts or take a mutex).
     *
     * @details Called before modifying IRContext fields that may also be
     *          touched from an ISR context.
     */
    void (*critical_enter)(void);

    /**
     * @brief Exit the critical section.
     */
    void (*critical_exit)(void);
} IRHalOps;

/* =========================================================================
 * Public API
 * ========================================================================= */

/**
 * @brief   Initialise the HAL layer with the supplied operation vtable.
 *
 * @details Must be called once before any other IR handler function.
 *          The caller retains ownership of @p ops; the HAL keeps a pointer
 *          to it, so it must remain valid for the lifetime of the driver.
 *
 * @param[in] ops  Pointer to a fully-populated @ref IRHalOps structure.
 * @return    IR_STATUS_OK if all function pointers are non-NULL and the
 *            platform setup succeeded.
 *            IR_STATUS_INVALID_PARAM if @p ops is NULL or contains NULL
 *            function pointers.
 */
IRStatus ir_hal_init(const IRHalOps *ops);

/**
 * @brief   Release HAL resources and clear the internal vtable pointer.
 */
void ir_hal_deinit(void);

/**
 * @brief   Write a single register via I2C.
 *
 * @param[in] reg_addr  8-bit register address.
 * @param[in] value     Byte value to write.
 * @return    IR_STATUS_OK or IR_STATUS_I2C_ERROR.
 */
IRStatus ir_hal_reg_write(uint8_t reg_addr, uint8_t value);

/**
 * @brief   Read a single register via I2C.
 *
 * @param[in]  reg_addr  8-bit register address.
 * @param[out] value     Pointer to receive the byte value.
 * @return     IR_STATUS_OK or IR_STATUS_I2C_ERROR.
 */
IRStatus ir_hal_reg_read(uint8_t reg_addr, uint8_t *value);

/**
 * @brief   Write then immediately read back a register and compare.
 *
 * @details Returns IR_STATUS_ERROR if the read-back does not match
 *          (masked by @p mask). Use for critical configuration registers.
 *
 * @param[in] reg_addr  Register address.
 * @param[in] value     Value to write.
 * @param[in] mask      Bit mask applied to both values before compare.
 * @return    IR_STATUS_OK, IR_STATUS_I2C_ERROR, or IR_STATUS_ERROR.
 */
IRStatus ir_hal_reg_write_verify(uint8_t reg_addr, uint8_t value, uint8_t mask);

/**
 * @brief   Set the RSTB GPIO pin.
 *
 * @param[in] high  true = release (logic HIGH), false = assert (logic LOW).
 */
void ir_hal_rstb_set(bool high);

/**
 * @brief   Register INTB falling-edge callback.
 *
 * @param[in] callback   Callback function.
 * @param[in] user_data  Forwarded to callback on each invocation.
 * @return    IR_STATUS_OK or IR_STATUS_ERROR.
 */
IRStatus ir_hal_intb_register(IRHalIntbCallback callback, void *user_data);

/**
 * @brief   Enable or disable the INTB external interrupt.
 *
 * @param[in] enable  true = enable, false = disable.
 */
void ir_hal_intb_enable(bool enable);

/**
 * @brief   Millisecond delay.
 *
 * @param[in] ms  Duration in milliseconds.
 */
void ir_hal_delay_ms(uint32_t ms);

/**
 * @brief   Microsecond delay.
 *
 * @param[in] us  Duration in microseconds.
 */
void ir_hal_delay_us(uint32_t us);

/**
 * @brief   Enter critical section.
 */
void ir_hal_critical_enter(void);

/**
 * @brief   Exit critical section.
 */
void ir_hal_critical_exit(void);

#ifdef __cplusplus
}
#endif

#endif /* IR_HAL_H */
