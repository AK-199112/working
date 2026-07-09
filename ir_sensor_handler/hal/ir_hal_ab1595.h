/**
 * @file    ir_hal_ab1595.h
 * @brief   Airoha AB1595 platform-specific HAL declarations for the
 *          IR sensor handler.
 *
 * @details Provides the one public function needed to wire the AB1595 SDK
 *          into the generic @ref IRHalOps vtable. All other symbols in this
 *          file are internal to ir_hal_ab1595.c.
 *
 * @note    Platform configuration:
 *            - I2C port     : HAL_I2C_MASTER_0
 *            - RSTB GPIO    : HAL_GPIO_8  (active low, open-drain)
 *            - INTB EINT    : HAL_EINT_NUMBER_0 (falling-edge trigger)
 *            These defaults may be overridden by defining the macros below
 *            in the project's CMakeLists or Makefile before including this
 *            header.
 *
 * @author  IR Sensor Handler Team
 * @date    2024
 */

#ifndef IR_HAL_AB1595_H
#define IR_HAL_AB1595_H

#include "ir_hal.h"

#ifdef __cplusplus
extern "C" {
#endif

/* =========================================================================
 * Platform pin / port configuration (override via project build system)
 * ========================================================================= */

#ifndef IR_HAL_I2C_PORT
/** @brief Airoha I2C master port used to communicate with ATLXACCM2. */
#define IR_HAL_I2C_PORT         HAL_I2C_MASTER_0
#endif

#ifndef IR_HAL_I2C_FREQ
/** @brief I2C clock frequency in kHz (400 = Fast Mode). */
#define IR_HAL_I2C_FREQ         HAL_I2C_FREQUENCY_400K
#endif

#ifndef IR_HAL_RSTB_PIN
/** @brief GPIO pin connected to sensor RSTB (active-low, open-drain). */
#define IR_HAL_RSTB_PIN         HAL_GPIO_8
#endif

#ifndef IR_HAL_INTB_EINT
/** @brief EINT number connected to sensor INTB (falling-edge). */
#define IR_HAL_INTB_EINT        HAL_EINT_NUMBER_0
#endif

/* =========================================================================
 * Public initialisation function
 * ========================================================================= */

/**
 * @brief   Populate @p ops with AB1595 SDK function pointers and configure
 *          the I2C master, RSTB GPIO, and INTB EINT peripheral.
 *
 * @details Call this once before @ref ir_hal_init() to bind the AB1595
 *          platform to the generic HAL vtable.
 *
 * @code
 *     IRHalOps ops;
 *     ir_hal_ab1595_get_ops(&ops);
 *     ir_hal_init(&ops);
 * @endcode
 *
 * @param[out] ops  Caller-allocated @ref IRHalOps to fill. Must not be NULL.
 */
void ir_hal_ab1595_get_ops(IRHalOps *ops);

#ifdef __cplusplus
}
#endif

#endif /* IR_HAL_AB1595_H */
