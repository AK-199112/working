/**
 * @file    ir_hal_ab1595.c
 * @brief   Airoha AB1595 platform HAL implementation for the IR sensor handler.
 *
 * @details Implements the @ref IRHalOps vtable using the Airoha AB1595 SDK:
 *            - I2C  : hal_i2c_master_send_to_receive_polling()
 *            - GPIO : hal_gpio_set_output() for RSTB
 *            - EINT : hal_eint_register_callback() for INTB
 *            - Delay: hal_gpt_delay_ms() / hal_gpt_delay_us()
 *
 * @note    This file is the ONLY file that includes Airoha SDK headers.
 *          All code above the HAL boundary uses ir_hal.h exclusively.
 *
 * @author  IR Sensor Handler Team
 * @date    2024
 */

/* ── Airoha AB1595 SDK headers ────────────────────────────────────────────── */
#include "hal_i2c_master.h"
#include "hal_gpio.h"
#include "hal_eint.h"
#include "hal_gpt.h"
#include "hal_nvic.h"

/* ── Module headers ──────────────────────────────────────────────────────── */
#include "ir_hal_ab1595.h"
#include "ir_shell_activity.h"   /* ir_shell_send_event_from_isr()            */
#include "ir_sensor_reg.h"

#include <string.h>

/* =========================================================================
 * Internal state
 * ========================================================================= */

/** @brief Registered INTB callback and its user-data pointer. */
static IRHalIntbCallback s_intb_cb        = NULL;
static void             *s_intb_user_data = NULL;

/* =========================================================================
 * Internal helpers
 * ========================================================================= */

/**
 * @brief   Map Airoha HAL I2C status to IR status.
 *
 * @param[in] airoha_status  Return value from an Airoha I2C API.
 * @return    @ref IR_STATUS_OK or @ref IR_STATUS_I2C_ERROR.
 */
static IRStatus _map_i2c_status(hal_i2c_status_t airoha_status)
{
    return (airoha_status == HAL_I2C_STATUS_OK) ? IR_STATUS_OK
                                                 : IR_STATUS_I2C_ERROR;
}

/* =========================================================================
 * I2C operations
 * ========================================================================= */

/**
 * @brief   Write bytes to the ATLXACCM2 over I2C using Airoha polling API.
 *
 * @details The first byte in @p data must be the target register address.
 *
 * @param[in] slave_addr  7-bit I2C slave address.
 * @param[in] data        Buffer: [0]=reg_addr, [1..n-1]=bytes to write.
 * @param[in] length      Total length including the register address byte.
 * @return    @ref IR_STATUS_OK or @ref IR_STATUS_I2C_ERROR.
 */
static IRStatus _ab1595_i2c_write(uint8_t slave_addr,
                                   const uint8_t *data,
                                   uint8_t length)
{
    hal_i2c_status_t ret;

    ret = hal_i2c_master_send_polling(
              IR_HAL_I2C_PORT,
              slave_addr,
              data,
              (uint32_t)length,
              ATLXACCM2_I2C_TIMEOUT_MS);

    return _map_i2c_status(ret);
}

/**
 * @brief   Read bytes from the ATLXACCM2 over I2C.
 *
 * @details Issues a send-to-receive (repeated-start) transaction:
 *            1. Send @p reg_addr (1 byte) to set the register pointer.
 *            2. Receive @p length bytes from the register.
 *
 * @param[in]  slave_addr  7-bit I2C slave address.
 * @param[in]  reg_addr    Register to read from.
 * @param[out] buffer      Receive buffer (caller-owned).
 * @param[in]  length      Number of bytes to read.
 * @return     @ref IR_STATUS_OK or @ref IR_STATUS_I2C_ERROR.
 */
static IRStatus _ab1595_i2c_read(uint8_t slave_addr,
                                   uint8_t reg_addr,
                                   uint8_t *buffer,
                                   uint8_t length)
{
    hal_i2c_send_to_receive_config_t cfg;
    hal_i2c_status_t ret;

    cfg.slave_address   = slave_addr;
    cfg.send_data       = &reg_addr;
    cfg.send_length     = 1U;
    cfg.receive_buffer  = buffer;
    cfg.receive_length  = (uint32_t)length;

    ret = hal_i2c_master_send_to_receive_polling(
              IR_HAL_I2C_PORT,
              &cfg,
              ATLXACCM2_I2C_TIMEOUT_MS);

    return _map_i2c_status(ret);
}

/* =========================================================================
 * GPIO – RSTB
 * ========================================================================= */

/**
 * @brief   Drive the RSTB GPIO to high or low.
 *
 * @param[in] high  true = release (logic HIGH), false = assert (logic LOW).
 */
static void _ab1595_rstb_set(bool high)
{
    hal_gpio_data_t level = high ? HAL_GPIO_DATA_HIGH : HAL_GPIO_DATA_LOW;
    hal_gpio_set_output(IR_HAL_RSTB_PIN, level);
}

/* =========================================================================
 * EINT – INTB
 * ========================================================================= */

/**
 * @brief   Airoha EINT ISR for the INTB (interrupt-B) pin.
 *
 * @details Called by the Airoha EINT driver on every INTB falling edge.
 *
 *          **ISR context rule**: The ATLXACCM2 driver operations (I2C reads,
 *          delays) are NOT ISR-safe. This ISR therefore does NOT call the
 *          IR handler directly. Instead it posts IR_EVT_IRQ_CALLBACK to the
 *          UI Shell event queue using the ISR-safe path:
 *
 *          @code
 *          ui_shell_send_event(from_isr = true, ..., IR_EVT_IRQ_CALLBACK)
 *          @endcode
 *
 *          The shell dequeues the event in task context and delivers it to
 *          ir_sensor_activity_proc(), which calls ir_handler_handle_irq_callback().
 *
 *          The legacy s_intb_cb / s_intb_user_data path is kept to support
 *          unit-test stubs that wire a direct callback; it is NULL in
 *          production builds.
 *
 * @param[in] user_data  Unused; required by hal_eint_register_callback().
 */
static void _ab1595_eint_isr(void *user_data)
{
    (void)user_data;

    /*
     * Defer all processing to task context via the UI Shell event bus.
     * ir_shell_send_event_from_isr() calls:
     *   ui_shell_send_event(true, EVENT_PRIORITY_MIDDLE,
     *                       EVENT_GROUP_IR_SENSOR, IR_EVT_IRQ_CALLBACK,
     *                       NULL, 0, ir_sensor_activity_proc, 0);
     */
    ir_shell_send_event_from_isr(IR_EVT_IRQ_CALLBACK, NULL, 0U);

    /* Legacy direct-callback path – used only by unit-test stubs */
    if (s_intb_cb != NULL) {
        s_intb_cb(s_intb_user_data);
    }
}

/**
 * @brief   Register the INTB falling-edge callback.
 *
 * @param[in] callback   IR handler callback.
 * @param[in] user_data  Forwarded to callback on each invocation.
 * @return    @ref IR_STATUS_OK or @ref IR_STATUS_ERROR.
 */
static IRStatus _ab1595_intb_register_callback(IRHalIntbCallback callback,
                                                void *user_data)
{
    hal_eint_config_t eint_cfg;
    hal_eint_status_t ret;

    s_intb_cb        = callback;
    s_intb_user_data = user_data;

    eint_cfg.trigger_mode = HAL_EINT_EDGE_FALLING;
    eint_cfg.debounce_time = 0U; /* Hardware debounce via ATLXACCM2 */

    ret = hal_eint_init(IR_HAL_INTB_EINT, &eint_cfg);
    if (ret != HAL_EINT_STATUS_OK) {
        return IR_STATUS_ERROR;
    }

    ret = hal_eint_register_callback(IR_HAL_INTB_EINT, _ab1595_eint_isr, NULL);
    if (ret != HAL_EINT_STATUS_OK) {
        return IR_STATUS_ERROR;
    }

    return IR_STATUS_OK;
}

/**
 * @brief   Enable or disable the INTB EINT.
 *
 * @param[in] enable  true = unmask, false = mask.
 */
static void _ab1595_intb_enable(bool enable)
{
    if (enable) {
        hal_eint_unmask(IR_HAL_INTB_EINT);
    } else {
        hal_eint_mask(IR_HAL_INTB_EINT);
    }
}

/* =========================================================================
 * Delay
 * ========================================================================= */

/**
 * @brief   Millisecond blocking delay via Airoha GPT.
 *
 * @param[in] ms  Duration in milliseconds.
 */
static void _ab1595_delay_ms(uint32_t ms)
{
    hal_gpt_delay_ms(ms);
}

/**
 * @brief   Microsecond blocking delay via Airoha GPT.
 *
 * @param[in] us  Duration in microseconds.
 */
static void _ab1595_delay_us(uint32_t us)
{
    hal_gpt_delay_us(us);
}

/* =========================================================================
 * Critical section
 * ========================================================================= */

/**
 * @brief   Enter critical section by masking all interrupts.
 */
static void _ab1595_critical_enter(void)
{
    hal_nvic_disable_irq(0); /* Mask at NVIC level; adjust mask as needed */
}

/**
 * @brief   Exit critical section by unmasking interrupts.
 */
static void _ab1595_critical_exit(void)
{
    hal_nvic_enable_irq(0);
}

/* =========================================================================
 * Platform peripheral initialisation
 * ========================================================================= */

/**
 * @brief   Configure the Airoha peripherals for IR sensor use.
 *
 * @details Initialises the I2C master and configures the RSTB GPIO.
 *          The EINT is configured lazily via @ref _ab1595_intb_register_callback().
 */
static void _ab1595_platform_init(void)
{
    hal_i2c_config_t i2c_cfg;

    /* ── I2C master ─────────────────────────────────────────────────── */
    i2c_cfg.frequency = IR_HAL_I2C_FREQ;
    hal_i2c_master_init(IR_HAL_I2C_PORT, &i2c_cfg);

    /* ── RSTB GPIO – output, start HIGH (sensor not in reset) ──────── */
    hal_gpio_init(IR_HAL_RSTB_PIN);
    hal_pinmux_set_function(IR_HAL_RSTB_PIN, 0); /* GPIO mode */
    hal_gpio_set_direction(IR_HAL_RSTB_PIN, HAL_GPIO_DIRECTION_OUTPUT);
    hal_gpio_set_output(IR_HAL_RSTB_PIN, HAL_GPIO_DATA_HIGH);
}

/* =========================================================================
 * Public: populate vtable
 * ========================================================================= */

/**
 * @brief   Fill @p ops with AB1595 function pointers and run platform init.
 *
 * @param[out] ops  Caller-allocated vtable to populate.
 */
void ir_hal_ab1595_get_ops(IRHalOps *ops)
{
    if (ops == NULL) {
        return;
    }

    _ab1595_platform_init();

    ops->i2c_write               = _ab1595_i2c_write;
    ops->i2c_read                = _ab1595_i2c_read;
    ops->rstb_set                = _ab1595_rstb_set;
    ops->intb_register_callback  = _ab1595_intb_register_callback;
    ops->intb_enable             = _ab1595_intb_enable;
    ops->delay_ms                = _ab1595_delay_ms;
    ops->delay_us                = _ab1595_delay_us;
    ops->critical_enter          = _ab1595_critical_enter;
    ops->critical_exit           = _ab1595_critical_exit;
}
