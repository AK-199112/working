/**
 * @file    ir_sensor_driver.c
 * @brief   ATLX-AI-CM1 / ATLXACCM2 sensor driver implementation.
 *
 * @author  IR Sensor Handler Team
 * @date    2024
 */

#include "ir_sensor_driver.h"
#include "ir_hal.h"
#include <string.h>

/* =========================================================================
 * Module-private state
 * ========================================================================= */

/** @brief Normalize-mode flag cached from the last configure() call. */
static bool s_normalize_mode = false;

/* =========================================================================
 * Internal helpers
 * ========================================================================= */

/**
 * @brief   Read all four BIST error registers into a raw snapshot.
 *
 * @param[out] r62  Contents of register 0x62.
 * @param[out] r64  Contents of register 0x64.
 * @param[out] r65  Contents of register 0x65.
 * @param[out] r67  Contents of register 0x67.
 * @return    IR_STATUS_OK or IR_STATUS_I2C_ERROR.
 */
static IRStatus _read_bist_regs(uint8_t *r62, uint8_t *r64,
                                  uint8_t *r65, uint8_t *r67)
{
    IRStatus s;

    s = ir_hal_reg_read(REG_ATLXACCM2_ERROR_FLAGS,        r62); if (s != IR_STATUS_OK) return s;
    s = ir_hal_reg_read(REG_ATLXACCM2_USER_INT_ERR3,      r64); if (s != IR_STATUS_OK) return s;
    s = ir_hal_reg_read(REG_ATLXACCM2_USER_INT_ERR4,      r65); if (s != IR_STATUS_OK) return s;
    s = ir_hal_reg_read(REG_ATLXACCM2_USER_INT_ERR6,      r67);

    return s;
}

/**
 * @brief   Classify fault severity from raw BIST register values.
 *
 * @details Priority: CRITICAL > SAFETY > HIGH > NONE.
 *
 * @param[in]  r62   Register 0x62 value.
 * @param[in]  r64   Register 0x64 value.
 * @param[in]  r65   Register 0x65 value.
 * @param[in]  r67   Register 0x67 value.
 * @return     The highest-severity @ref IRBistFaultType detected.
 */
static IRBistFaultType _classify_fault(uint8_t r62, uint8_t r64,
                                        uint8_t r65, uint8_t r67)
{
    if (r62 & INT_EFUSE_LOAD_ERR_MASK) {
        return IR_BIST_FAULT_CRITICAL;
    }
    if ((r62 & BIST_SAFETY_MASK_REG62) ||
        (r64 & BIST_SAFETY_MASK_REG64) ||
        (r65 & BIST_SAFETY_MASK_REG65) ||
        (r67 & BIST_SAFETY_MASK_REG67)) {
        return IR_BIST_FAULT_SAFETY;
    }
    if (r62 & BIST_HIGH_MASK_REG62) {
        return IR_BIST_FAULT_HIGH;
    }
    return IR_BIST_FAULT_NONE;
}

/**
 * @brief   Map @ref IRBistFaultType to the appropriate @ref IRStatus.
 */
static IRStatus _fault_type_to_status(IRBistFaultType type)
{
    switch (type) {
        case IR_BIST_FAULT_CRITICAL: return IR_STATUS_BIST_CRITICAL_FAULT;
        case IR_BIST_FAULT_SAFETY:   return IR_STATUS_BIST_SAFETY_FAULT;
        case IR_BIST_FAULT_HIGH:     return IR_STATUS_BIST_HIGH_FAULT;
        default:                     return IR_STATUS_OK;
    }
}

/**
 * @brief   Read the interrupt status register and check for errors.
 *
 * @details If INT_ERR (bit[7]) is set, reads all BIST registers, populates
 *          @p fault, and returns the matching error status.
 *          If INT_ACTIVE_DONE (bit[4]) is NOT set, returns IR_STATUS_TIMEOUT.
 *
 * @param[out] status_reg  Raw value of 0x61 (caller may pass NULL).
 * @param[out] fault       Fault snapshot (may be NULL if caller doesn't need it).
 * @return     IR_STATUS_OK if sensing is complete with no error.
 */
static IRStatus _check_status(uint8_t *status_reg, IRBistFault *fault)
{
    IRStatus status;
    uint8_t  reg61 = 0U;

    status = ir_hal_reg_read(REG_ATLXACCM2_USER_INT_STATUS, &reg61);
    if (status != IR_STATUS_OK) { return IR_STATUS_I2C_ERROR; }

    if (status_reg != NULL) { *status_reg = reg61; }

    /* ── BIST error path ─────────────────────────────────────────────── */
    if (reg61 & INT_ERR_MASK) {
        if (fault != NULL) {
            IRStatus s = ir_sensor_driver_self_test(fault);
            if (s != IR_STATUS_OK) { return IR_STATUS_I2C_ERROR; }
        }
        if (fault != NULL) {
            return _fault_type_to_status(fault->type);
        }
        return IR_STATUS_BIST_HIGH_FAULT; /* Unknown tier */
    }

    /* ── Active-done check ───────────────────────────────────────────── */
    if (!(reg61 & INT_ACTIVE_DONE_MASK)) {
        return IR_STATUS_TIMEOUT;
    }

    return IR_STATUS_OK;
}

/* =========================================================================
 * Public implementation
 * ========================================================================= */

/**
 * @brief  Full power-on init: RSTB, BIST wait, status check, INT clear.
 */
IRStatus ir_sensor_driver_init(IRBistFault *fault)
{
    IRStatus status;
    uint8_t  reg61 = 0U;

    /* 1. Assert RSTB LOW to reset the chip */
    ir_hal_rstb_set(false);
    ir_hal_delay_us(ATLXACCM2_RSTB_LOW_US);

    /* 2. Release RSTB HIGH */
    ir_hal_rstb_set(true);

    /* 3. Wait for BIST to complete */
    ir_hal_delay_ms(ATLXACCM2_I2C_READY_MS);

    /* 4. Read status register */
    status = ir_hal_reg_read(REG_ATLXACCM2_USER_INT_STATUS, &reg61);
    if (status != IR_STATUS_OK) { return IR_STATUS_I2C_ERROR; }

    /* 5. Check for BIST errors – decode BEFORE clearing */
    if (reg61 & INT_ERR_MASK) {
        IRBistFault local_fault;
        IRStatus    bist_status;

        bist_status = ir_sensor_driver_self_test(&local_fault);
        if (bist_status != IR_STATUS_OK) { return IR_STATUS_I2C_ERROR; }

        if (fault != NULL) { *fault = local_fault; }

        /* Critical faults must NOT be cleared by INT_CLR */
        if (local_fault.type == IR_BIST_FAULT_CRITICAL) {
            return IR_STATUS_BIST_CRITICAL_FAULT;
        }
        return _fault_type_to_status(local_fault.type);
    }

    /* 6. No error – clear the interrupt to release INTB */
    status = ir_sensor_driver_clear_interrupt();
    if (status != IR_STATUS_OK) { return status; }

    return IR_STATUS_OK;
}

/**
 * @brief  Write and verify all configuration registers.
 */
IRStatus ir_sensor_driver_configure(const IRSensorConfig *cfg)
{
    IRStatus status;
    uint8_t  trig_reg = 0U;

    if (cfg == NULL) { return IR_STATUS_INVALID_PARAM; }

    /* Validate TX DAC values */
    if (cfg->tx_dac_t0 > ATLXACCM2_TXDAC_MAX_1V8 ||
        cfg->tx_dac_t1 > ATLXACCM2_TXDAC_MAX_1V8) {
        return IR_STATUS_INVALID_PARAM;
    }

    /* ── TIA gain (0x59) ─────────────────────────────────────────────── */
    status = ir_hal_reg_write_verify(REG_ATLXACCM2_USER_ACTIVE_TIA1,
                                     cfg->tia_gain & (uint8_t)TIA_GAIN_MASK,
                                     (uint8_t)TIA_GAIN_MASK);
    if (status != IR_STATUS_OK) { return status; }

    /* ── Pulse count T0 + slew rate (0x44) ───────────────────────────── */
    {
        uint8_t val = (uint8_t)((cfg->slew_rate << TX_PUL_ON_SLEW_SHIFT) & TX_PUL_ON_SLEW_MASK) |
                      (uint8_t)(cfg->tx_pulse_num_t0 & TX_PUL_NUM_T0_MASK);
        status = ir_hal_reg_write_verify(REG_ATLXACCM2_USER_ACTIVE_PULNUM0,
                                         val, (uint8_t)(TX_PUL_ON_SLEW_MASK | TX_PUL_NUM_T0_MASK));
        if (status != IR_STATUS_OK) { return status; }
    }

    /* ── Pulse count T1 (0x45) ───────────────────────────────────────── */
    status = ir_hal_reg_write_verify(REG_ATLXACCM2_USER_ACTIVE_PULNUM1,
                                     cfg->tx_pulse_num_t1 & (uint8_t)TX_PUL_NUM_T1_MASK,
                                     (uint8_t)TX_PUL_NUM_T1_MASK);
    if (status != IR_STATUS_OK) { return status; }

    /* ── TX DAC T0 (0x46), T1 (0x47) ────────────────────────────────── */
    status = ir_hal_reg_write_verify(REG_ATLXACCM2_USER_ACTIVE_TXDAC0, cfg->tx_dac_t0, 0xFFU);
    if (status != IR_STATUS_OK) { return status; }

    status = ir_hal_reg_write_verify(REG_ATLXACCM2_USER_ACTIVE_TXDAC1, cfg->tx_dac_t1, 0xFFU);
    if (status != IR_STATUS_OK) { return status; }

    /* ── Pulse width T0 (0x48), T1 (0x49) ───────────────────────────── */
    status = ir_hal_reg_write_verify(REG_ATLXACCM2_USER_ACTIVE_TXIW0,
                                     cfg->tx_iw_t0 & (uint8_t)TXIW_SET0_MASK,
                                     (uint8_t)TXIW_SET0_MASK);
    if (status != IR_STATUS_OK) { return status; }

    status = ir_hal_reg_write_verify(REG_ATLXACCM2_USER_ACTIVE_TXIW1,
                                     cfg->tx_iw_t1 & (uint8_t)TXIW_SET1_MASK,
                                     (uint8_t)TXIW_SET1_MASK);
    if (status != IR_STATUS_OK) { return status; }

    /* ── Trigger / channel configuration (0x41) ─────────────────────── */
    trig_reg = 0U;
    if (cfg->channel_swap)    { trig_reg |= (uint8_t)T0_TX_SEL_MASK; }
    if (cfg->t1_enable)       { trig_reg |= (uint8_t)T1_TX_SEL_MASK; }
    if (cfg->normalize_mode)  { trig_reg |= (uint8_t)ADC_NORM_GAIN_EN_MASK; }

    status = ir_hal_reg_write(REG_ATLXACCM2_USER_ACTIVE_TRIG, trig_reg);
    if (status != IR_STATUS_OK) { return status; }

    s_normalize_mode = cfg->normalize_mode;
    return IR_STATUS_OK;
}

/**
 * @brief  Start sensing and wait for INT_ACTIVE_DONE.
 */
IRStatus ir_sensor_driver_enable(IRBistFault *fault)
{
    IRStatus status;

    /* Trigger sensing loop */
    status = ir_hal_reg_write(REG_ATLXACCM2_USER_ACTIVE_TRIG, (uint8_t)LOOP_START_MASK);
    if (status != IR_STATUS_OK) { return IR_STATUS_I2C_ERROR; }

    /* Wait minimum sensing period */
    ir_hal_delay_ms(ATLXACCM2_SENSING_PERIOD_MS);

    /* Check completion and BIST status */
    status = _check_status(NULL, fault);

    /* Clear interrupt regardless (unless critical fault) */
    if (fault == NULL || fault->type != IR_BIST_FAULT_CRITICAL) {
        ir_sensor_driver_clear_interrupt();
    }

    return status;
}

/**
 * @brief  Suspend: disable INTB and stop the sensing trigger loop.
 */
IRStatus ir_sensor_driver_suspend(void)
{
    ir_hal_intb_enable(false);
    return IR_STATUS_OK;
}

/**
 * @brief  Resume: re-enable INTB and restart sensing.
 */
IRStatus ir_sensor_driver_resume(IRBistFault *fault)
{
    IRStatus status;

    ir_hal_intb_enable(true);

    status = ir_hal_reg_write(REG_ATLXACCM2_USER_ACTIVE_TRIG, (uint8_t)LOOP_START_MASK);
    if (status != IR_STATUS_OK) { return IR_STATUS_I2C_ERROR; }

    ir_hal_delay_ms(ATLXACCM2_SENSING_PERIOD_MS);

    status = _check_status(NULL, fault);

    if (fault == NULL || fault->type != IR_BIST_FAULT_CRITICAL) {
        ir_sensor_driver_clear_interrupt();
    }

    return status;
}

/**
 * @brief  Full shutdown: RSTB assert, INTB disable.
 */
void ir_sensor_driver_disable(void)
{
    ir_hal_intb_enable(false);
    ir_hal_rstb_set(false);
}

/**
 * @brief  Read normalized or raw ONAVG/OFFAVG measurement registers.
 */
IRStatus ir_sensor_driver_read_measurement(IRMeasurementData *data)
{
    IRStatus status;
    uint8_t  msb = 0U, lsb = 0U;

    if (data == NULL) { return IR_STATUS_INVALID_PARAM; }

    if (s_normalize_mode) {
        /* ── Normalized block (0x68 – 0x6F) ───────────────────────── */
        status = ir_hal_reg_read(REG_ATLXACCM2_RG_ADC_OFF_T0_MSB, &msb); if (status != IR_STATUS_OK) return status;
        status = ir_hal_reg_read(REG_ATLXACCM2_RG_ADC_OFF_T0_LSB, &lsb); if (status != IR_STATUS_OK) return status;
        data->off_avg_t0 = ((uint16_t)msb << 8U) | (uint16_t)lsb;

        status = ir_hal_reg_read(REG_ATLXACCM2_RG_ADC_ON_T0_MSB, &msb); if (status != IR_STATUS_OK) return status;
        status = ir_hal_reg_read(REG_ATLXACCM2_RG_ADC_ON_T0_LSB, &lsb); if (status != IR_STATUS_OK) return status;
        data->on_avg_t0  = ((uint16_t)msb << 8U) | (uint16_t)lsb;

        status = ir_hal_reg_read(REG_ATLXACCM2_RG_ADC_OFF_T1_MSB, &msb); if (status != IR_STATUS_OK) return status;
        status = ir_hal_reg_read(REG_ATLXACCM2_RG_ADC_OFF_T1_LSB, &lsb); if (status != IR_STATUS_OK) return status;
        data->off_avg_t1 = ((uint16_t)msb << 8U) | (uint16_t)lsb;

        status = ir_hal_reg_read(REG_ATLXACCM2_RG_ADC_ON_T1_MSB, &msb); if (status != IR_STATUS_OK) return status;
        status = ir_hal_reg_read(REG_ATLXACCM2_RG_ADC_ON_T1_LSB, &lsb); if (status != IR_STATUS_OK) return status;
        data->on_avg_t1  = ((uint16_t)msb << 8U) | (uint16_t)lsb;
    } else {
        /* ── Raw block (0x70 – 0x79) ────────────────────────────────── */
        status = ir_hal_reg_read(ATLXACCM2_USER_T0_RESULT1_REG, &msb); if (status != IR_STATUS_OK) return status;
        status = ir_hal_reg_read(ATLXACCM2_USER_T0_RESULT2_REG, &lsb); if (status != IR_STATUS_OK) return status;
        data->off_avg_t0 = ((uint16_t)msb << 8U) | (uint16_t)lsb;

        status = ir_hal_reg_read(ATLXACCM2_USER_T0_RESULT3_REG, &msb); if (status != IR_STATUS_OK) return status;
        status = ir_hal_reg_read(ATLXACCM2_USER_T0_RESULT4_REG, &lsb); if (status != IR_STATUS_OK) return status;
        data->on_avg_t0  = ((uint16_t)msb << 8U) | (uint16_t)lsb;

        status = ir_hal_reg_read(ATLXACCM2_USER_T1_RESULT1_REG, &msb); if (status != IR_STATUS_OK) return status;
        status = ir_hal_reg_read(ATLXACCM2_USER_T1_RESULT2_REG, &lsb); if (status != IR_STATUS_OK) return status;
        data->off_avg_t1 = ((uint16_t)msb << 8U) | (uint16_t)lsb;

        status = ir_hal_reg_read(ATLXACCM2_USER_T1_RESULT3_REG, &msb); if (status != IR_STATUS_OK) return status;
        status = ir_hal_reg_read(ATLXACCM2_USER_T1_RESULT4_REG, &lsb); if (status != IR_STATUS_OK) return status;
        data->on_avg_t1  = ((uint16_t)msb << 8U) | (uint16_t)lsb;
    }

    return IR_STATUS_OK;
}

/**
 * @brief  Generic single-register read.
 */
IRStatus ir_sensor_driver_read_register(uint8_t reg_addr, uint8_t *value)
{
    if (value == NULL) { return IR_STATUS_INVALID_PARAM; }
    return ir_hal_reg_read(reg_addr, value);
}

/**
 * @brief  Read BIST registers, classify, and populate the fault snapshot.
 */
IRStatus ir_sensor_driver_self_test(IRBistFault *fault)
{
    IRStatus status;
    uint8_t  r62 = 0U, r64 = 0U, r65 = 0U, r67 = 0U;

    if (fault == NULL) { return IR_STATUS_INVALID_PARAM; }

    status = _read_bist_regs(&r62, &r64, &r65, &r67);
    if (status != IR_STATUS_OK) { return IR_STATUS_I2C_ERROR; }

    fault->reg62 = r62;
    fault->reg64 = r64;
    fault->reg65 = r65;
    fault->reg67 = r67;
    fault->type  = _classify_fault(r62, r64, r65, r67);

    return IR_STATUS_OK;
}

/**
 * @brief  Write INT_CLR to clear all clearable interrupt flags.
 */
IRStatus ir_sensor_driver_clear_interrupt(void)
{
    return ir_hal_reg_write(REG_ATLXACCM2_USER_INT_CTRL, INT_CLEAR_DATA);
}
