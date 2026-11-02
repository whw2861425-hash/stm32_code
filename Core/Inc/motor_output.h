#ifndef MOTOR_OUTPUT_H
#define MOTOR_OUTPUT_H
#include <stdint.h>
void MotorOutput_Init(void);
/* Logical duty: positive = chassis forward. C/D electrical output is inverted. */
void MotorOutput_Apply(uint8_t motor, int16_t duty);
void MotorOutput_StopAll(void);
#endif
