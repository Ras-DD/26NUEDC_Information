#ifndef __ZDT_MOTOR_H
#define __ZDT_MOTOR_H

#include <stdint.h>
#include <stdbool.h>
#include "Emm_V5.h"

#define ZDT_DEFAULT_ADDR       1
#define ZDT_LEFT_ADDR          1
#define ZDT_RIGHT_ADDR         2
#define ZDT_MAX_INPUT          20000
#define ZDT_MAX_RPM            1000
#define ZDT_DEFAULT_ACC        10
#define ZDT_DEFAULT_POS_RPM    300
#define ZDT_LEFT_DIR_INVERT    0
#define ZDT_RIGHT_DIR_INVERT   0

void ZDT_Motor_ResetZero(uint8_t addr);
void ZDT_Motor_SetPosition(uint8_t addr, int32_t position, uint16_t rpm, uint8_t acc);
void ZDT_Motor_SetRelativePosition(uint8_t addr, int32_t distance, uint16_t rpm, uint8_t acc);
void ZDT_Motor_SetSpeed(uint8_t addr, uint8_t dir, uint16_t rpm, uint8_t acc);
void ZDT_Motor_Stop(uint8_t addr);
void ZDT_Motor_SetPwmLike(uint8_t addr, int pwm, uint8_t invert);
void ZDT_Motor_SetTwoPwmLike(int left_pwm, int right_pwm);

#endif
