/**
 * @file    ir_sensor_reg.h
 * @brief   ATLX-AI-CM1 / ATLXACCM2 register map and bit-field definitions.
 *
 * @details All register addresses, bit masks, and default values for the
 *          Artilux ATLXACCM2 multi-spectrum SWIR bio-sensor. Register map
 *          based on ATLX-AI-CM1 Datasheet REV 1.0 and ATLXACCM2 driver
 *          header.
 *
 * @note    I2C slave address: 0x39 (7-bit).
 *
 * @author  IR Sensor Handler Team
 * @date    2024
 */

#ifndef IR_SENSOR_REG_H
#define IR_SENSOR_REG_H

#ifdef __cplusplus
extern "C" {
#endif

/* =========================================================================
 * Utility macros
 * ========================================================================= */

/** @brief Create a single-bit mask at position x. */
#define IR_BIT(x)           ((uint32_t)(1UL << (uint32_t)(x)))

/** @brief Create a contiguous bit-field mask from bit @p start to @p end. */
#define IR_BITS(start, end) \
    ((uint32_t)((0xFFFFFFFFUL << (start)) & (0xFFFFFFFFUL >> (31U - (uint32_t)(end)))))

/* =========================================================================
 * I2C slave address
 * ========================================================================= */

/** @brief 7-bit I2C slave address of the ATLXACCM2 sensor. */
#define ATLXACCM2_I2C_SLAVE_ADDR        (0x39U)

/* =========================================================================
 * Active / sensing trigger register  (0x41)
 * =========================================================================
 * Register: REG_ATLXACCM2_USER_ACTIVE_TRIG
 * ========================================================================= */

/** @brief Address: sensing trigger and channel configuration. */
#define REG_ATLXACCM2_USER_ACTIVE_TRIG         (0x41U)

#define LOOP_START_SHIFT                        (7U)
/** @brief Bit mask: write 1 to start sensing loop (auto-clears). */
#define LOOP_START_MASK                         IR_BIT(7U)

#define LOOP_MODE_SHIFT                         (6U)
/** @brief Bit mask: 0 = single shot, 1 = continuous loop. */
#define LOOP_MODE_MASK                          IR_BIT(6U)

#define T0_TX_SEL_SHIFT                         (5U)
/** @brief Bit mask: Time Slot 0 TX channel select (0=LED_A0, 1=LED_A1). */
#define T0_TX_SEL_MASK                          IR_BIT(5U)

#define T0_RX_SEL_SHIFT                         (4U)
/** @brief Bit mask: Time Slot 0 RX channel select. */
#define T0_RX_SEL_MASK                          IR_BIT(4U)

#define JUMP_2_SLOT_EN_SHIFT                    (3U)
/** @brief Bit mask: enable Time Slot 1 jump. */
#define JUMP_2_SLOT_EN_MASK                     IR_BIT(3U)

#define T1_TX_SEL_SHIFT                         (2U)
/** @brief Bit mask: Time Slot 1 TX channel select. */
#define T1_TX_SEL_MASK                          IR_BIT(2U)

#define T1_RX_SEL_SHIFT                         (1U)
/** @brief Bit mask: Time Slot 1 RX channel select. */
#define T1_RX_SEL_MASK                          IR_BIT(1U)

#define ADC_NORM_GAIN_EN_SHIFT                  (0U)
/** @brief Bit mask: ADC normalized gain enable (0=RAW, 1=NORMALIZED). */
#define ADC_NORM_GAIN_EN_MASK                   IR_BIT(0U)

/* =========================================================================
 * Idle time registers  (0x42, 0x43)
 * ========================================================================= */

/** @brief Address: idle control register 1. */
#define REG_ATLXACCM2_USER_ACTIVE_IDLE1        (0x42U)

/** @brief Bit mask: SET0 all-RX-on control. */
#define SET0_RX_ALL_ON_MASK                     IR_BIT(7U)
/** @brief Bit mask: SET1 all-RX-on control. */
#define SET1_RX_ALL_ON_MASK                     IR_BIT(6U)
/** @brief Bit mask: disable temperature measurement during active mode. */
#define ACTIVE_TEMP_OFF_MASK                    IR_BIT(5U)
/** @brief Bit mask: temperature source select. */
#define TEMP_SRC_SEL_MASK                       IR_BIT(4U)
/** @brief Bit mask: idle time upper 4 bits [11:8]. */
#define IDLE_TIME_11_8_MASK                     IR_BITS(0U, 3U)

/** @brief Address: idle control register 2 – idle time lower byte [7:0]. */
#define REG_ATLXACCM2_USER_ACTIVE_IDLE2        (0x43U)

/* =========================================================================
 * Pulse number / slew rate register  (0x44, 0x45)
 * ========================================================================= */

/** @brief Address: TX pulse configuration, Time Slot 0. */
#define REG_ATLXACCM2_USER_ACTIVE_PULNUM0      (0x44U)

#define TX_PUL_ON_SLEW_SHIFT                    (6U)
/** @brief Bit mask: LED IDAC slew rate control [7:6] (1-4 steps). */
#define TX_PUL_ON_SLEW_MASK                     IR_BITS(6U, 7U)

#define TX_PUL_NUM_T0_SHIFT                     (0U)
/** @brief Bit mask: LED pulse count Time Slot 0 [5:0] (value+1 = actual pulses). */
#define TX_PUL_NUM_T0_MASK                      IR_BITS(0U, 5U)

/** @brief Address: TX pulse configuration, Time Slot 1. */
#define REG_ATLXACCM2_USER_ACTIVE_PULNUM1      (0x45U)

#define TX_PUL_NUM_T1_SHIFT                     (0U)
/** @brief Bit mask: LED pulse count Time Slot 1 [5:0]. */
#define TX_PUL_NUM_T1_MASK                      IR_BITS(0U, 5U)

/* =========================================================================
 * TX DAC (LED current) registers  (0x46, 0x47)
 * =========================================================================
 * Range: 0x00–0xBF at 1.8V VDDTX (max 38mA, 200µA/step).
 * Default recommended: 0x96 (~30mA).
 * ========================================================================= */

/** @brief Address: LED driver output current, Time Slot 0. */
#define REG_ATLXACCM2_USER_ACTIVE_TXDAC0       (0x46U)
/** @brief Address: LED driver output current, Time Slot 1. */
#define REG_ATLXACCM2_USER_ACTIVE_TXDAC1       (0x47U)

/** @brief Maximum safe TX DAC value at 1.8V VDDTX. */
#define ATLXACCM2_TXDAC_MAX_1V8                (0xBFU)
/** @brief Default TX DAC value (~30mA at 1.8V). */
#define ATLXACCM2_TXDAC_DEFAULT                (0x96U)

/* =========================================================================
 * TX pulse width registers  (0x48, 0x49)
 * =========================================================================
 * Range: 11.84µs–51.52µs in 1.28µs steps (0x00–0x1F).
 * ========================================================================= */

/** @brief Address: LED output width, Time Slot 0. */
#define REG_ATLXACCM2_USER_ACTIVE_TXIW0        (0x48U)
/** @brief Bit mask: pulse width field [4:0]. */
#define TXIW_SET0_MASK                          IR_BITS(0U, 4U)

/** @brief Address: LED output width, Time Slot 1. */
#define REG_ATLXACCM2_USER_ACTIVE_TXIW1        (0x49U)
/** @brief Bit mask: pulse width field [4:0]. */
#define TXIW_SET1_MASK                          IR_BITS(0U, 4U)

/** @brief Default pulse width register value (~21µs). */
#define ATLXACCM2_TXIW_DEFAULT                 (0x08U)

/* =========================================================================
 * Fly-mode registers  (0x4D – 0x56)
 * ========================================================================= */

/** @brief Address: fly-mode control register. */
#define REG_ATLXACCM2_USER_ACTIVE_FLYCTRL      (0x4DU)
#define FLY_PWR_SAVE_EN_MASK                    IR_BIT(7U)
#define FLY_SKIN_EN_MASK                        IR_BIT(6U)
#define FLY_SW_SEL_MASK                         IR_BIT(5U)
#define ADC_SEL_HR_SPO2_TURN_MASK               IR_BIT(1U)
#define ADC_SEL_PROX_TURN_MASK                  IR_BIT(0U)

/** @brief Address: fly-mode hysteresis – enter threshold (consecutive events). */
#define REG_ATLXACCM2_USER_ACTIVE_HYST1        (0x4EU)
#define FLY_HYST_ENTER_MASK                     IR_BITS(0U, 3U)

/** @brief Address: fly-mode hysteresis – exit threshold. */
#define REG_ATLXACCM2_USER_ACTIVE_HYST2        (0x4FU)
#define FLY_HYST_EXIT_MASK                      IR_BITS(0U, 3U)

/** @brief Address: fly-mode idle time (20.48ms/step). */
#define REG_ATLXACCM2_USER_ACTIVE_FLYIDLE      (0x50U)
/** @brief Address: fly-mode entry ratio threshold. */
#define REG_ATLXACCM2_USER_ACTIVE_FLYRT1       (0x51U)
/** @brief Address: fly-mode exit ratio threshold. */
#define REG_ATLXACCM2_USER_ACTIVE_FLYRT2       (0x52U)
/** @brief Address: fly-mode high threshold switch upper byte. */
#define REG_ATLXACCM2_USER_ACTIVE_FLY_TH1      (0x53U)
/** @brief Address: fly-mode high threshold switch lower byte. */
#define REG_ATLXACCM2_USER_ACTIVE_FLY_TH2      (0x54U)
/** @brief Address: fly-mode low threshold switch upper byte. */
#define REG_ATLXACCM2_USER_ACTIVE_FLY_TH3      (0x55U)
/** @brief Address: fly-mode low threshold switch lower byte. */
#define REG_ATLXACCM2_USER_ACTIVE_FLY_TH4      (0x56U)

/* =========================================================================
 * TIA gain register  (0x59)
 * =========================================================================
 * Values: 0x0=1x, 0x1=2x, 0x2=4x, 0x3=8x, 0x4=16x, 0x5=32x.
 * Default for most configurations: 0x00 (1x).
 * ========================================================================= */

/** @brief Address: TIA receiver gain. */
#define REG_ATLXACCM2_USER_ACTIVE_TIA1         (0x59U)
/** @brief Bit mask: TIA gain field [2:0]. */
#define TIA_GAIN_MASK                           IR_BITS(0U, 2U)

/* =========================================================================
 * Interrupt control register  (0x60)
 * ========================================================================= */

/** @brief Address: interrupt control – write INT_CLR to release INTB. */
#define REG_ATLXACCM2_USER_INT_CTRL            (0x60U)

/** @brief Bit mask: block I2C write during sensing. */
#define I2C_WRITE_BLOCK_MASK                    IR_BIT(7U)
/** @brief Bit mask: mask ACTIVE_DONE interrupt from asserting INTB. */
#define INT_ACTIVE_DONE_SEL_MASK_BIT            IR_BIT(6U)
/** @brief Bit mask: mask BIST2 done interrupt. */
#define INT_BIST2_DONE_MASK_BIT                 IR_BIT(5U)
/** @brief Bit mask: clear all clearable interrupt flags (W/C). */
#define INT_CLR_MASK                            IR_BIT(0U)

/** @brief Value to write to INT_CTRL to clear all clearable interrupts. */
#define INT_CLEAR_DATA                          (0x01U)

/* =========================================================================
 * Interrupt status register  (0x61)   [read-only]
 * ========================================================================= */

/** @brief Address: interrupt / event status flags. */
#define REG_ATLXACCM2_USER_INT_STATUS          (0x61U)

#define INT_ERR_SHIFT                           (7U)
/** @brief Bit mask: summary BIST error flag. Decode 0x62/0x64/0x65/0x67. */
#define INT_ERR_MASK                            IR_BIT(7U)

#define INT_BIST1_DONE_SHIFT                    (6U)
/** @brief Bit mask: BIST phase 1 complete. */
#define INT_BIST1_DONE_MASK                     IR_BIT(6U)

#define INT_BIST2_DONE_SHIFT                    (5U)
/** @brief Bit mask: BIST phase 2 complete. */
#define INT_BIST2_DONE_MASK                     IR_BIT(5U)

#define INT_ACTIVE_DONE_SHIFT                   (4U)
/** @brief Bit mask: sensing loop complete – data ready to read. */
#define INT_ACTIVE_DONE_MASK                    IR_BIT(4U)

/** @brief Bit mask: fly-mode skin detection event end. */
#define INT_FLY_SKIN_END_DET_MASK               IR_BIT(3U)
/** @brief Bit mask: fly-mode object detection event end. */
#define INT_FLY_OBJ_END_DET_MASK                IR_BIT(2U)
/** @brief Bit mask: software reset detected. */
#define INT_SW_RST_DET_MASK                     IR_BIT(1U)
/** @brief Bit mask: fly-mode low detect on Time Slot 1. */
#define FLY_L_DET_T1_MASK                       IR_BIT(0U)

/* =========================================================================
 * BIST error flag registers  (0x62, 0x64, 0x65, 0x67)
 * ========================================================================= */

/** @brief Address: BIST error flags – group 1. */
#define REG_ATLXACCM2_ERROR_FLAGS              (0x62U)

/** @brief [7] E-fuse checksum error. Clear by RSTB toggle ONLY. */
#define INT_EFUSE_LOAD_ERR_MASK                 IR_BIT(7U)
/** @brief [6] System clock test error. Clear via INT_CLR. */
#define INT_MCLK_ERR_MASK                       IR_BIT(6U)
/** @brief [5] Register checksum error. Clear via INT_CLR. */
#define INT_RG_CHKSUM_ERR_MASK                  IR_BIT(5U)
/** @brief [4] TX current amplitude error – Time Slot 0. Safety tier. */
#define INT_IDAC_TH_H_T0_CHK_ERR_MASK          IR_BIT(4U)
/** @brief [3] TX pulse width error – Time Slot 0. Safety tier. */
#define INT_IW_TH_H_T0_CHK_ERR_MASK            IR_BIT(3U)
/** @brief [2] TX current amplitude error – Time Slot 1. Safety tier. */
#define INT_IDAC_TH_H_T1_CHK_ERR_MASK          IR_BIT(2U)
/** @brief [1] TX pulse width error – Time Slot 1. Safety tier. */
#define INT_IW_TH_H_T1_CHK_ERR_MASK            IR_BIT(1U)
/** @brief [0] Band-gap reference error. Clear via INT_CLR. */
#define INT_BGOK_ERR_MASK                       IR_BIT(0U)

/** @brief Address: TX monitor test errors. */
#define REG_ATLXACCM2_USER_INT_ERR2            (0x63U)
/** @brief Address: TX monitor continuation errors. */
#define REG_ATLXACCM2_USER_INT_ERR3            (0x64U)
/** @brief [3] TX monitor error 1. Safety tier. */
#define INT_TX_MON_ERR1_MASK                    IR_BIT(3U)
/** @brief [2] TX monitor error 2. Safety tier. */
#define INT_TX_MON_ERR2_MASK                    IR_BIT(2U)
/** @brief [1] TX monitor error 3. Safety tier. */
#define INT_TX_MON_ERR3_MASK                    IR_BIT(1U)

/** @brief Address: TX channel connection errors. */
#define REG_ATLXACCM2_USER_INT_ERR4            (0x65U)
/** @brief Bit mask: TX CH0 connection error group [7:4]. Safety tier. */
#define INT_TXCH0_CONN_ERR_MASK                 IR_BITS(4U, 7U)
/** @brief Bit mask: TX CH1 connection error group [3:0]. Safety tier. */
#define INT_TXCH1_CONN_ERR_MASK                 IR_BITS(0U, 3U)

/** @brief Address: TX amplitude/width runtime monitoring errors. */
#define REG_ATLXACCM2_USER_INT_ERR5            (0x66U)
/** @brief Address: TX amplitude/width threshold errors. */
#define REG_ATLXACCM2_USER_INT_ERR6            (0x67U)
/** @brief [7] TX IDAC test: amplitude exceeds threshold. Safety tier. */
#define INT_TX_AMP_ERR_MASK                     IR_BIT(7U)
/** @brief [6] TX IW test: pulse width exceeds upper threshold. Safety tier. */
#define INT_TX_WID_H_ERR_MASK                   IR_BIT(6U)
/** @brief [5] TX IW test: pulse width below lower threshold. Safety tier. */
#define INT_TX_WID_L_ERR_MASK                   IR_BIT(5U)

/* =========================================================================
 * Normalized ADC output registers  (0x68 – 0x6F)
 * =========================================================================
 * Use when ADC_NORM_GAIN_EN = 1. 16-bit values split across two 8-bit regs.
 * ========================================================================= */

/** @brief Address: normalized OFFAVG Time Slot 0, bits [15:8]. */
#define REG_ATLXACCM2_RG_ADC_OFF_T0_MSB       (0x68U)
/** @brief Address: normalized OFFAVG Time Slot 0, bits [7:0]. */
#define REG_ATLXACCM2_RG_ADC_OFF_T0_LSB       (0x69U)
/** @brief Address: normalized ONAVG Time Slot 0, bits [15:8]. */
#define REG_ATLXACCM2_RG_ADC_ON_T0_MSB        (0x6AU)
/** @brief Address: normalized ONAVG Time Slot 0, bits [7:0]. */
#define REG_ATLXACCM2_RG_ADC_ON_T0_LSB        (0x6BU)
/** @brief Address: normalized OFFAVG Time Slot 1, bits [15:8]. */
#define REG_ATLXACCM2_RG_ADC_OFF_T1_MSB       (0x6CU)
/** @brief Address: normalized OFFAVG Time Slot 1, bits [7:0]. */
#define REG_ATLXACCM2_RG_ADC_OFF_T1_LSB       (0x6DU)
/** @brief Address: normalized ONAVG Time Slot 1, bits [15:8]. */
#define REG_ATLXACCM2_RG_ADC_ON_T1_MSB        (0x6EU)
/** @brief Address: normalized ONAVG Time Slot 1, bits [7:0]. */
#define REG_ATLXACCM2_RG_ADC_ON_T1_LSB        (0x6FU)

/* =========================================================================
 * Raw ADC result registers  (0x70 – 0x79)
 * =========================================================================
 * Use when ADC_NORM_GAIN_EN = 0. 16-bit values split across two 8-bit regs.
 * ========================================================================= */

/** @brief Address: raw OFFAVG Time Slot 0, bits [15:8]. */
#define ATLXACCM2_USER_T0_RESULT1_REG          (0x70U)
/** @brief Address: raw OFFAVG Time Slot 0, bits [7:0]. */
#define ATLXACCM2_USER_T0_RESULT2_REG          (0x71U)
/** @brief Address: raw ONAVG Time Slot 0, bits [15:8]. */
#define ATLXACCM2_USER_T0_RESULT3_REG          (0x72U)
/** @brief Address: raw ONAVG Time Slot 0, bits [7:0]. */
#define ATLXACCM2_USER_T0_RESULT4_REG          (0x73U)
/** @brief Address: extra result register Time Slot 0. */
#define ATLXACCM2_USER_T0_RESULT5_REG          (0x74U)
/** @brief Address: temperature result Time Slot 0, bits [5:0]. */
#define ATLXACCM2_USER_T0_RESULT6_REG          (0x75U)
/** @brief Address: raw OFFAVG Time Slot 1, bits [15:8]. */
#define ATLXACCM2_USER_T1_RESULT1_REG          (0x76U)
/** @brief Address: raw OFFAVG Time Slot 1, bits [7:0]. */
#define ATLXACCM2_USER_T1_RESULT2_REG          (0x77U)
/** @brief Address: raw ONAVG Time Slot 1, bits [15:8]. */
#define ATLXACCM2_USER_T1_RESULT3_REG          (0x78U)
/** @brief Address: raw ONAVG Time Slot 1, bits [7:0]. */
#define ATLXACCM2_USER_T1_RESULT4_REG          (0x79U)

/* =========================================================================
 * Composite masks for BIST fault classification
 * ========================================================================= */

/** @brief All safety-tier faults in register 0x62. */
#define BIST_SAFETY_MASK_REG62 \
    (INT_IDAC_TH_H_T0_CHK_ERR_MASK | INT_IW_TH_H_T0_CHK_ERR_MASK | \
     INT_IDAC_TH_H_T1_CHK_ERR_MASK | INT_IW_TH_H_T1_CHK_ERR_MASK)

/** @brief All high-severity (non-safety) faults in register 0x62. */
#define BIST_HIGH_MASK_REG62 \
    (INT_MCLK_ERR_MASK | INT_RG_CHKSUM_ERR_MASK | INT_BGOK_ERR_MASK)

/** @brief All TX monitor safety faults in register 0x64. */
#define BIST_SAFETY_MASK_REG64 \
    (INT_TX_MON_ERR1_MASK | INT_TX_MON_ERR2_MASK | INT_TX_MON_ERR3_MASK)

/** @brief All TX connection safety faults in register 0x65. */
#define BIST_SAFETY_MASK_REG65 \
    (INT_TXCH0_CONN_ERR_MASK | INT_TXCH1_CONN_ERR_MASK)

/** @brief All TX amplitude/width safety faults in register 0x67. */
#define BIST_SAFETY_MASK_REG67 \
    (INT_TX_AMP_ERR_MASK | INT_TX_WID_H_ERR_MASK | INT_TX_WID_L_ERR_MASK)

/* =========================================================================
 * Timing constants
 * ========================================================================= */

/** @brief Minimum RSTB pulse low duration in microseconds. */
#define ATLXACCM2_RSTB_LOW_US                  (100U)

/** @brief I2C ready wait after RSTB release in milliseconds (4.5ms + margin). */
#define ATLXACCM2_I2C_READY_MS                 (7U)

/** @brief Minimum sensing period in milliseconds (datasheet: 10ms). */
#define ATLXACCM2_SENSING_PERIOD_MS            (11U)

/** @brief Maximum I2C retry timeout in milliseconds. */
#define ATLXACCM2_I2C_TIMEOUT_MS               (50U)

#ifdef __cplusplus
}
#endif

#endif /* IR_SENSOR_REG_H */
