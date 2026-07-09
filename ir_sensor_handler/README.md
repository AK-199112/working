# IR Sensor Handler

Platform-independent C driver for the **Artilux ATLX-AI-CM1 / ATLXACCM2**
SWIR bio-sensor, implementing the full Sensor Manager message interface for
use on Airoha AB1595 (primary target) with clean portability to any platform.

---

## Directory structure

```
ir_sensor_handler/
├── include/
│   ├── ir_sensor_reg.h        Register map and bit-field definitions
│   ├── ir_types.h             All enums, structs, callback types
│   ├── ir_hal.h               Platform-independent HAL interface
│   ├── ir_sensor_driver.h     Sensor driver interface
│   ├── ir_state_machine.h     State machine interface
│   ├── ir_response_manager.h  Response dispatch interface
│   └── ir_handler.h           Top-level handler interface
├── src/
│   ├── ir_hal.c               HAL core (vtable wrapper)
│   ├── ir_sensor_driver.c     ATLXACCM2 register-level driver
│   ├── ir_state_machine.c     State machine + transition table
│   ├── ir_response_manager.c  Response formatting and dispatch
│   └── ir_handler.c           Central coordinator
└── hal/
    ├── ir_hal_ab1595.h        AB1595 HAL declarations
    ├── ir_hal_ab1595.c        AB1595 SDK implementation (I2C / GPIO / EINT)
    ├── ir_shell_activity.h    Airoha UI Shell activity interface
    └── ir_shell_activity.c    ui_shell_start_activity + event dispatch
```

---

## Architecture

```
Sensor Manager task
      │
      │  ui_shell_send_event(EVENT_GROUP_IR_SENSOR, IR_EVT_INIT_REQUEST, ...)
      ▼
ir_sensor_activity_proc()        ← hal/ir_shell_activity.c
      │  ui_shell_start_activity(NULL, ir_sensor_activity_proc,
      │                          ACTIVITY_PRIORITY_IDLE_BACKGROUND, NULL, 0)
      │
      ▼
  IRHandler                      ← ir_handler.h / ir_handler.c
   ├── IRContext                  ← ir_types.h  (shared state bag)
   ├── IRStateMachine             ← ir_state_machine.h / .c
   ├── ResponseManager            ← ir_response_manager.h / .c
   └── IRSensorDriver             ← ir_sensor_driver.h / .c
            │
           HAL                    ← ir_hal.h / ir_hal.c  (vtable)
            │
     Platform-specific            ← hal/ir_hal_ab1595.c
     (AB1595 I2C / GPIO / EINT)
            │
     INTB ISR ──► ui_shell_send_event(from_isr=true, IR_EVT_IRQ_CALLBACK)
                        │
                        └──► ir_sensor_activity_proc() [task context]
                                  └──► ir_handler_handle_irq_callback()
```

### Why the UI Shell activity is required

The INTB GPIO fires in **ISR context**. The IR handler's I2C operations and
`hal_gpt_delay_*()` calls are not ISR-safe on AB1595. The UI Shell activity
solves this by:

1. Receiving `ir_shell_send_event_from_isr(IR_EVT_IRQ_CALLBACK)` in the EINT ISR
   (a single, ISR-safe `ui_shell_send_event(from_isr=true, ...)` call).
2. Delivering the event to `ir_sensor_activity_proc()` in **task context**, where
   blocking I2C reads and delays are safe.

All Sensor Manager → Handler requests follow the same path via task-context
`ui_shell_send_event(from_isr=false, ...)` for consistency.

---

## States and transitions

| From state      | Event                    | To state (success) | Retry ≤3 | Error path |
|---|---|---|---|---|
| UN_INITIALIZED  | INIT_REQUEST             | INITIALIZED        | yes      | → ERROR    |
| INITIALIZED     | ACTIVATE_REQUEST         | ACTIVE             | yes      | → ERROR    |
| INITIALIZED     | RESET_REQUEST            | UN_INITIALIZED     | —        | —          |
| ACTIVE          | SUSPEND_REQUEST          | SUSPENDED          | yes      | → ERROR    |
| ACTIVE          | RESET_REQUEST            | UN_INITIALIZED     | —        | —          |
| ACTIVE          | IRQ_CALLBACK             | ACTIVE (wear event)| —        | → ERROR    |
| SUSPENDED       | RESUME_REQUEST           | ACTIVE             | yes      | → ERROR    |
| SUSPENDED       | RESET_REQUEST            | UN_INITIALIZED     | —        | —          |
| ERROR           | RESET_REQUEST            | UN_INITIALIZED     | —        | —          |
| ALL             | QUERY_REQUEST            | (no change)        | —        | —          |
| ACTIVE / ERROR  | READ_REGISTER_REQUEST    | (no change)        | —        | —          |

---

## BIST fault tiers

| Tier       | Registers / bits                                  | Recovery                          |
|---|---|---|
| CRITICAL   | 0x62 bit[7] EFUSE_LOAD_ERR                       | RSTB hardware toggle only         |
| SAFETY     | 0x62[4:1], 0x64[3:1], 0x65[7:0], 0x67[7:5]      | RESET_REQUEST; no auto-resume     |
| HIGH       | 0x62 bits[6][5][0] (MCLK, CHKSUM, BGOK)          | Retry ≤3; then ERROR              |

---

## Integration

### 1. Start the activity (one call from your app's main activity)

```c
#include "ir_shell_activity.h"

/* Call from your app activity's ON_CREATE handler or equivalent */
ir_shell_activity_start();

/*
 * Internally this calls:
 *   ui_shell_start_activity(NULL,
 *                           ir_sensor_activity_proc,
 *                           ACTIVITY_PRIORITY_IDLE_BACKGROUND,
 *                           NULL, 0);
 *
 * The shell delivers EVENT_ID_SHELL_SYSTEM_ON_CREATE to
 * ir_sensor_activity_proc(), which runs ir_hal_ab1595_get_ops(),
 * ir_hal_init(), and ir_handler_init() automatically.
 */
```

### 2. Send requests from Sensor Manager

```c
#include "ir_shell_activity.h"

/* Request sensor init */
ir_shell_send_event(IR_EVT_INIT_REQUEST, NULL, 0);

/* Request activation */
ir_shell_send_event(IR_EVT_ACTIVATE_REQUEST, NULL, 0);

/* Read a specific register */
IRShellReadRegPayload payload = { .reg_addr = REG_ATLXACCM2_USER_INT_STATUS };
ir_shell_send_event(IR_EVT_READ_REGISTER_REQUEST,
                    &payload, sizeof(payload));
```

### 3. Handle responses in Sensor Manager

```c
/*
 * ir_shell_activity.c posts responses as:
 *   ui_shell_send_event(false, ..., EVENT_GROUP_SENSOR_MANAGER_REPORT, ...)
 *
 * Your Sensor Manager activity proc handles them:
 */
bool sensor_manager_proc(ui_shell_activity_t *self,
                          uint32_t event_group,
                          uint32_t event_id,
                          void *extra_data, size_t data_len)
{
    if (event_group == EVENT_GROUP_SENSOR_MANAGER_REPORT) {
        const IRResponsePayload *p = (const IRResponsePayload *)extra_data;

        if (p->wear_state == IR_WEAR_STATE_WORN) {
            /* In-ear confirmed after debounce */
        }
        if (p->status == IR_STATUS_BIST_SAFETY_FAULT) {
            /* Safety fault – LED is off, RESET_REQUEST required */
        }
    }
    return false;
}
```

### 4. Port to a new platform

1. Copy `hal/ir_hal_ab1595.c` → `hal/ir_hal_<platform>.c`.
2. Copy `hal/ir_shell_activity.c` → replace UI Shell calls with your RTOS
   equivalents (FreeRTOS queue, ThreadX event flags, etc.).
3. Replace Airoha SDK headers with platform headers.
4. No files in `src/` or `include/` need to change.

---

## Build (CMake example)

```cmake
add_library(ir_sensor_handler STATIC
    src/ir_hal.c
    src/ir_sensor_driver.c
    src/ir_state_machine.c
    src/ir_response_manager.c
    src/ir_handler.c
    hal/ir_hal_ab1595.c         # platform HAL  – swap for your target
    hal/ir_shell_activity.c     # UI Shell glue – swap for your RTOS if not AB1595
)

target_include_directories(ir_sensor_handler PUBLIC include hal)
target_link_libraries(ir_sensor_handler airoha_ab1595_sdk)
```

---

## Doxygen

```sh
doxygen Doxyfile   # generates HTML docs in doc/html/
```

---

## License

Internal – IR Sensor Handler Team 2024.
