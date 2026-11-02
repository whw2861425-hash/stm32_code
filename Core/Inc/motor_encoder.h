#ifndef MOTOR_ENCODER_H
#define MOTOR_ENCODER_H
#include "motor_control.h"
void MotorEncoder_Init(void);
void MotorEncoder_Read(uint16_t counts[MOTOR_COUNT]);
#endif
