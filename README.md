# working
@startuml
skinparam classAttributeIconSize 0
skinparam shadowing false
skinparam monochrome false

package "Sensor Manager" {
class SensorManager {
    +InitSensor()
    +ActivateSensor()
    +SuspendSensor()
    +ResumeSensor()
    +ResetSensor()
    +QueryStatus()
    +ReadRegister()
    +ReceiveResponse()
}
}

package "IR Handler Framework" {

class IRHandler {
    -state : IRState
    -retryCount : uint8_t
    -sensorDriver : IRSensorDriver
    -stateMachine : IRStateMachine
    -context : IRContext

    +Init()
    +Activate()
    +Suspend()
    +Resume()
    +Reset()
    +Query()
    +ReadRegister()
    +IRQCallback()
    +ProcessEvent()
    +SendResponse()
}

class IRStateMachine {
    +HandleEvent()
    +ChangeState()
    +GetCurrentState()
    +ValidateTransition()
}

class IRContext {
    +currentState
    +retryCount
    +lastError
    +measurementData
    +runtimeConfig
}

class EventDispatcher {
    +Dispatch()
}

class ResponseManager {
    +SendInitResponse()
    +SendActivateResponse()
    +SendSuspendResponse()
    +SendResumeResponse()
    +SendResetResponse()
    +SendQueryResponse()
    +SendReadRegisterResponse()
    +SendErrorResponse()
}

}

package "Sensor Driver" {

class IRSensorDriver {
    +Initialize()
    +Configure()
    +Enable()
    +Disable()
    +Suspend()
    +Resume()
    +ReadMeasurement()
    +ReadRegister()
    +SelfTest()
}

class HAL {
    +I2CRead()
    +I2CWrite()
    +GPIOConfig()
    +EnableIRQ()
    +DisableIRQ()
}

}

enum IRState {
UN_INITIALIZED
INITIALIZED
ACTIVE
SUSPENDED
ERROR
}

enum IREvent {
INIT_REQUEST
ACTIVATE_REQUEST
SUSPEND_REQUEST
RESUME_REQUEST
RESET_REQUEST
QUERY_REQUEST
READ_REGISTER_REQUEST
IRQ_CALLBACK
}

SensorManager --> IRHandler : Request

IRHandler --> EventDispatcher
EventDispatcher --> IRStateMachine

IRHandler *-- IRContext
IRHandler *-- IRSensorDriver
IRHandler *-- ResponseManager
IRHandler --> HAL

IRStateMachine --> IRState

IRSensorDriver --> HAL

IRStateMachine ..> IREvent
IRStateMachine ..> IRState

IRHandler --> SensorManager : Responses
@enduml
