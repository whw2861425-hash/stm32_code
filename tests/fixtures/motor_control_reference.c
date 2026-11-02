/* Exact source saved before the 2026-10-08 code optimization. Compile with
   renamed public functions so both implementations consume the same inputs.
   The fixture uses the current layout; added conversion-cache bytes are not
   read by the original implementation and are excluded from comparison. */
#define MotorControl_Init MotorReference_Init
#define MotorControl_Stop MotorReference_Stop
#define MotorControl_ClearFaults MotorReference_ClearFaults
#define MotorControl_SetTargets MotorReference_SetTargets
#define MotorControl_SetTarget MotorReference_SetTarget
#define MotorControl_SetOpen MotorReference_SetOpen
#define MotorControl_KeepAlive MotorReference_KeepAlive
#define MotorControl_Configure MotorReference_Configure
#define MotorControl_Tick MotorReference_Tick
/* Preserve the archived speed policy locally; production no longer defines a cap. */
#define MOTOR_MAX_RPM 390.0f
#include "pre_optimization_motor_control.c"
