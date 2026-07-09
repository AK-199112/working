/**
 * @file    ir_types.h
 * @brief   Type definitions, enumerations, and data structures for the
 *          IR sensor handler.
 *
 * @details Centralises all shared types so every module can include a
 *          single header without circular dependencies.
 *
 * @author  IR Sensor Handler Team
 * @date    2024
 */

#ifndef IR_TYPES_H
#define IR_TYPES_H

#include <stdint.h>
#include <stdbool.h>
#include <stddef.h>

#ifdef __cplusplus
extern "C" {
#endif

/* =========================================================================
 * Return / status codes
 * ========================================================================= */

/**
 * @brief   Unified status codes returned by all IR handler APIs.
 */
typedef enum {
    IR_STATUS_OK                    = 0,    /**< Operation succeeded.                     */
    IR_STATUS_ERROR                 = 1,    /**< Generic unrecoverable error.              */
    IR_STATUS_BUSY                  = 2,    /**< Resource busy – try again later.          */
    IR_STATUS_INVALID_PARAM         = 3,    /**< NULL pointer or out-of-range argument.    */
    IR_STATUS_INVALID_STATE         = 4,    /**< Request invalid in current state.         */
    IR_STATUS_ALREADY_INITIALIZED   = 5,    /**< Duplicate INIT_REQUEST.                  */
    IR_STATUS_ALREADY_ACTIVE        = 6,    /**< Duplicate ACTIVATE_REQUEST.              */
    IR_STATUS_ALREADY_SUSPENDED     = 7,    /**< Duplicate SUSPEND_REQUEST.               */
    IR_STATUS_TIMEOUT               = 8,    /**< I2C or hardware operation timed out.     */
    IR_STATUS_I2C_ERROR             = 9,    /**< I2C communication failure.               */
    IR_STATUS_BIST_SAFETY_FAULT     = 10,   /**< Safety-tier BIST error – LED is off.     */
    IR_STATUS_BIST_HIGH_FAULT       = 11,   /**< High-severity BIST error.                */
    IR_STATUS_BIST_CRITICAL_FAULT   = 12,   /**< Critical BIST error (e-fuse) – needs RSTB. */
} IRStatus;

/* =========================================================================
 * State machine – states
 * ========================================================================= */

/**
 * @brief   Operational states of the IR sensor handler.
 *
 * @details State transitions are enforced by IRStateMachine. Only the
 *          transitions listed in the transition table are permitted.
 */
typedef enum {
    IR_STATE_UN_INITIALIZED = 0,    /**< Power-on default. No hardware contact yet. */
    IR_STATE_INITIALIZED    = 1,    /**< BIST passed, registers configured, ready.  */
    IR_STATE_ACTIVE         = 2,    /**< Sensing loop running, IRQ enabled.         */
    IR_STATE_SUSPENDED      = 3,    /**< Sensing paused; config intact.             */
    IR_STATE_ERROR          = 4,    /**< Unrecoverable fault. Awaits RESET_REQUEST. */
    IR_STATE_COUNT          = 5,    /**< Number of valid states (sentinel).         */
} IRState;

/* =========================================================================
 * State machine – events (maps to Sensor Manager messages)
 * ========================================================================= */

/**
 * @brief   Events dispatched to the state machine.
 *
 * @details Each event corresponds directly to a SENSOR_HANDLER_* message
 *          received from Sensor Manager, or to an internal hardware event
 *          (IRQ_CALLBACK).
 */
typedef enum {
    IR_EVENT_INIT_REQUEST           = 0,    /**< SENSOR_HANDLER_INIT_REQUEST.            */
    IR_EVENT_ACTIVATE_REQUEST       = 1,    /**< SENSOR_HANDLER_ACTIVATE_REQUEST.        */
    IR_EVENT_SUSPEND_REQUEST        = 2,    /**< SENSOR_HANDLER_SUSPEND_REQUEST.         */
    IR_EVENT_RESUME_REQUEST         = 3,    /**< SENSOR_HANDLER_RESUME_REQUEST.          */
    IR_EVENT_RESET_REQUEST          = 4,    /**< SENSOR_HANDLER_RESET_REQUEST.           */
    IR_EVENT_QUERY_REQUEST          = 5,    /**< SENSOR_HANDLER_QUERY_REQUEST.           */
    IR_EVENT_READ_REGISTER_REQUEST  = 6,    /**< SENSOR_HANDLER_READ_REGISTER_REQUEST.   */
    IR_EVENT_IRQ_CALLBACK           = 7,    /**< SENSOR_HANDLER_IRQ_CALLBACK (HW IRQ).  */
    IR_EVENT_COUNT                  = 8,    /**< Number of events (sentinel).            */
} IREvent;

/* =========================================================================
 * BIST fault classification
 * ========================================================================= */

/**
 * @brief   Severity tiers for BIST faults.
 *
 * @details Each tier maps to a distinct recovery path:
 *          - NONE     : No fault; normal operation.
 *          - HIGH     : Software retry ≤3; escalate to ERROR.
 *          - SAFETY   : LED off; do not auto-resume; require RESET_REQUEST.
 *          - CRITICAL : Hardware RSTB toggle required before any recovery.
 */
typedef enum {
    IR_BIST_FAULT_NONE      = 0,    /**< No BIST fault detected.                          */
    IR_BIST_FAULT_HIGH      = 1,    /**< Clock/checksum/bandgap error – high severity.     */
    IR_BIST_FAULT_SAFETY    = 2,    /**< TX/LED amplitude, width, or connection error.     */
    IR_BIST_FAULT_CRITICAL  = 3,    /**< E-fuse checksum error – hardware reset mandatory. */
} IRBistFaultType;

/**
 * @brief   Decoded BIST fault snapshot captured at point of detection.
 */
typedef struct {
    IRBistFaultType type;           /**< Fault tier classification.                */
    uint8_t         reg62;          /**< Raw value of error register 0x62.         */
    uint8_t         reg64;          /**< Raw value of error register 0x64.         */
    uint8_t         reg65;          /**< Raw value of error register 0x65.         */
    uint8_t         reg67;          /**< Raw value of error register 0x67.         */
} IRBistFault;

/* =========================================================================
 * Wear detection state
 * ========================================================================= */

/**
 * @brief   Wear detection result reported via IRQ callback.
 */
typedef enum {
    IR_WEAR_STATE_UNKNOWN   = 0,    /**< Initial / undetermined.               */
    IR_WEAR_STATE_WORN      = 1,    /**< In-Ear detected (wear-in confirmed).  */
    IR_WEAR_STATE_REMOVED   = 2,    /**< Out-of-Ear detected (wear-out).       */
} IRWearState;

/* =========================================================================
 * Measurement data
 * ========================================================================= */

/**
 * @brief   Averaged ADC values for a completed sensing cycle.
 *
 * @details Populated after INT_ACTIVE_DONE fires. Values are 16-bit,
 *          assembled from the two-byte MSB/LSB register pairs.
 */
typedef struct {
    uint16_t on_avg_t0;     /**< ONAVG – LED on,  Time Slot 0.  */
    uint16_t off_avg_t0;    /**< OFFAVG – LED off, Time Slot 0. */
    uint16_t on_avg_t1;     /**< ONAVG – LED on,  Time Slot 1.  */
    uint16_t off_avg_t1;    /**< OFFAVG – LED off, Time Slot 1. */
} IRMeasurementData;

/* =========================================================================
 * Sensor configuration
 * ========================================================================= */

/**
 * @brief   User-supplied sensor configuration written during init.
 *
 * @details Fields map directly to the configuration registers in
 *          ir_sensor_reg.h. All values are validated before writing.
 */
typedef struct {
    uint8_t  tia_gain;          /**< TIA gain [2:0] – 0=1x … 5=32x (reg 0x59).     */
    uint8_t  tx_dac_t0;         /**< LED current Time Slot 0, max 0xBF (reg 0x46).  */
    uint8_t  tx_dac_t1;         /**< LED current Time Slot 1, max 0xBF (reg 0x47).  */
    uint8_t  tx_pulse_num_t0;   /**< Pulse count T0 [5:0] (actual = val+1, reg 0x44). */
    uint8_t  tx_pulse_num_t1;   /**< Pulse count T1 [5:0] (actual = val+1, reg 0x45). */
    uint8_t  tx_iw_t0;          /**< Pulse width T0 [4:0] (reg 0x48).               */
    uint8_t  tx_iw_t1;          /**< Pulse width T1 [4:0] (reg 0x49).               */
    uint8_t  slew_rate;         /**< IDAC slew rate [1:0] (reg 0x44 bits [7:6]).    */
    bool     t1_enable;         /**< Enable Time Slot 1 sensing.                    */
    bool     channel_swap;      /**< Swap LED_A0/LED_A1 channels.                   */
    bool     normalize_mode;    /**< true = normalized output (0x68–0x6F).          */
    uint16_t wear_in_threshold; /**< ONAVG−OFFAVG threshold to declare wear-in.     */
    uint16_t wear_out_threshold;/**< ONAVG−OFFAVG threshold to declare wear-out.    */
    uint8_t  debounce_count;    /**< Consecutive confirmations before event fires.  */
} IRSensorConfig;

/* =========================================================================
 * Handler context (shared state bag)
 * ========================================================================= */

/**
 * @brief   Runtime context shared across all handler modules.
 *
 * @details All mutable handler state lives here. Modules receive a pointer
 *          to this struct; they must not store copies of individual fields.
 */
typedef struct {
    volatile IRState    current_state;      /**< Current state machine state.            */
    uint8_t             retry_count;        /**< Consecutive operation failure count.    */
    IRStatus            last_error;         /**< Last error code.                        */
    IRBistFault         last_bist_fault;    /**< Last decoded BIST fault snapshot.       */
    IRMeasurementData   measurement;        /**< Most recent ADC measurement.            */
    IRSensorConfig      config;             /**< Active sensor configuration.            */
    IRWearState         wear_state;         /**< Current wear detection state.           */
    uint8_t             debounce_counter;   /**< Running software debounce counter.      */
    bool                t1_enabled;         /**< Whether Time Slot 1 is in use.         */
} IRContext;

/* =========================================================================
 * Callback / response types
 * ========================================================================= */

/**
 * @brief   Payload carried in every response to Sensor Manager.
 */
typedef struct {
    IREvent     event;          /**< Originating event.                                */
    IRStatus    status;         /**< Result of the operation.                          */
    IRState     state;          /**< Handler state at time of response.                */
    uint8_t     reg_value;      /**< Register value (READ_REGISTER_REQUEST only).     */
    IRWearState wear_state;     /**< Wear state (IRQ_CALLBACK only).                  */
    IRBistFault bist_fault;     /**< Fault details when status is a BIST error.       */
} IRResponsePayload;

/**
 * @brief   Function pointer type for Sensor Manager response callbacks.
 *
 * @param[in] payload   Pointer to the response payload.
 * @param[in] user_data Opaque pointer registered by the caller.
 */
typedef void (*IRResponseCallback)(const IRResponsePayload *payload, void *user_data);

/**
 * @brief   Argument block passed to the handler with READ_REGISTER_REQUEST.
 */
typedef struct {
    uint8_t reg_addr;           /**< Target register address.    */
    uint8_t *value_out;         /**< Caller-owned output buffer. */
} IRReadRegisterArg;

#ifdef __cplusplus
}
#endif

#endif /* IR_TYPES_H */
