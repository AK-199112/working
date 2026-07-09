/**
 * @file    ir_sensor_driver.h
 * @brief   ATLX-AI-CM1 / ATLXACCM2 sensor driver interface.
 *
 * @details Provides hardware control and measurement functions used by
 *          the IR sensor handler. Sits between the IRHandler and the HAL:
 *
 * @code
 *   IRHandler  ──►  IRSensorDriver  ──►  ir_hal  ──►  Platform HAL
 * @endcode
 *
 *          All sensor-register operations are concentrated here; no other
 *          module writes to hardware registers directly.
 *
 * @author  IR Sensor Handler Team
 * @date    2024
 */

#ifndef IR_SENSOR_DRIVER_H
#define IR_SENSOR_DRIVER_H

#include "ir_types.h"
#include "ir_sensor_reg.h"

#ifdef __cplusplus
extern "C" {
#endif

/* =========================================================================
 * Public API
 * ========================================================================= */

/**
 * @brief   Perform the full power-on and BIST initialization sequence.
 *
 * @details Steps executed:
 *            1. Assert RSTB LOW for ATLXACCM2_RSTB_LOW_US.
 *            2. Release RSTB HIGH.
 *            3. Wait ATLXACCM2_I2C_READY_MS for BIST to complete.
 *            4. Read status register 0x61.
 *            5. If INT_ERR is set, decode fault registers and populate
 *               @p fault; return the appropriate error status.
 *            6. Write INT_CLR (0x60, bit[0]) to clear interrupt.
 *
 * @param[out] fault  If non-NULL and a BIST error is detected, populated
 *                    with the raw register values and fault type.
 *
 * @return    IR_STATUS_OK on success.
 *            IR_STATUS_BIST_CRITICAL_FAULT / SAFETY / HIGH on BIST errors.
 *            IR_STATUS_I2C_ERROR on communication failure.
 */
IRStatus ir_sensor_driver_init(IRBistFault *fault);

/**
 * @brief   Write all configuration registers from @p cfg.
 *
 * @details Writes TIA gain, TX DAC, pulse count, pulse width and channel
 *          configuration registers, verifying each write by read-back.
 *
 * @param[in] cfg  Pointer to the sensor configuration struct.
 *
 * @return    IR_STATUS_OK if all writes verify.
 *            IR_STATUS_INVALID_PARAM if @p cfg is NULL or a value exceeds
 *            the allowed range (e.g. tx_dac > ATLXACCM2_TXDAC_MAX_1V8).
 *            IR_STATUS_I2C_ERROR on communication failure.
 */
IRStatus ir_sensor_driver_configure(const IRSensorConfig *cfg);

/**
 * @brief   Start the sensing loop (write LOOP_START).
 *
 * @details Writes 0x41 bit[7] = 1 (auto-clears).  Blocks for
 *          ATLXACCM2_SENSING_PERIOD_MS, then reads 0x61 to confirm
 *          INT_ACTIVE_DONE = 1 and INT_ERR = 0.
 *
 * @param[out] fault  Populated if INT_ERR is set after the sensing period.
 *
 * @return    IR_STATUS_OK on success.
 *            IR_STATUS_BIST_* on BIST error detected post-sensing.
 *            IR_STATUS_I2C_ERROR on communication failure.
 */
IRStatus ir_sensor_driver_enable(IRBistFault *fault);

/**
 * @brief   Pause sensing without tearing down configuration.
 *
 * @details Disables INTB and stops asserting LOOP_START.
 *
 * @return    IR_STATUS_OK or IR_STATUS_I2C_ERROR.
 */
IRStatus ir_sensor_driver_suspend(void);

/**
 * @brief   Resume sensing after a suspend.
 *
 * @details Re-asserts LOOP_START and re-enables INTB. Confirms activation
 *          by checking INT_ACTIVE_DONE within ATLXACCM2_SENSING_PERIOD_MS.
 *
 * @param[out] fault  Populated if INT_ERR fires on resume.
 *
 * @return    IR_STATUS_OK on success, appropriate error otherwise.
 */
IRStatus ir_sensor_driver_resume(IRBistFault *fault);

/**
 * @brief   Stop sensing, assert RSTB, and disable INTB.
 *
 * @details Full shutdown. After this call the sensor must be re-initialised
 *          via @ref ir_sensor_driver_init() before it can be used again.
 */
void ir_sensor_driver_disable(void);

/**
 * @brief   Read the latest ONAVG / OFFAVG measurement data.
 *
 * @details Reads eight register pairs from the normalized output block
 *          (0x68–0x6F) or raw block (0x70–0x79) depending on the
 *          normalize_mode flag in the active configuration.
 *          Assembles 16-bit values from MSB/LSB pairs.
 *
 * @param[out] data  Destination for the assembled measurement values.
 *
 * @return    IR_STATUS_OK or IR_STATUS_I2C_ERROR.
 */
IRStatus ir_sensor_driver_read_measurement(IRMeasurementData *data);

/**
 * @brief   Read a single sensor register (generic diagnostic access).
 *
 * @param[in]  reg_addr  8-bit register address.
 * @param[out] value     Pointer to receive the byte value.
 *
 * @return    IR_STATUS_OK or IR_STATUS_I2C_ERROR.
 */
IRStatus ir_sensor_driver_read_register(uint8_t reg_addr, uint8_t *value);

/**
 * @brief   Read all four BIST error registers and classify the fault.
 *
 * @details Reads 0x62, 0x64, 0x65, 0x67 and populates @p fault with raw
 *          register values and the highest severity tier found.
 *
 * @param[out] fault  Destination for the decoded fault snapshot.
 *
 * @return    IR_STATUS_OK on read success (check fault->type for severity).
 *            IR_STATUS_I2C_ERROR if the register reads themselves fail.
 */
IRStatus ir_sensor_driver_self_test(IRBistFault *fault);

/**
 * @brief   Clear all clearable interrupt flags via REG_ATLXACCM2_USER_INT_CTRL.
 *
 * @note    Does NOT clear RG_INT_EFUSE_LOAD_ERR – that requires RSTB toggle.
 *
 * @return  IR_STATUS_OK or IR_STATUS_I2C_ERROR.
 */
IRStatus ir_sensor_driver_clear_interrupt(void);

#ifdef __cplusplus
}
#endif

#endif /* IR_SENSOR_DRIVER_H */
