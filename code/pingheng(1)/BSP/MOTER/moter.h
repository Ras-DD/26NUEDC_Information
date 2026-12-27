#ifndef __MOTER_H__
#define __MOTER_H__
#include "ti_msp_dl_config.h"
#include "board.h"


#define ZUO_IN1_ON   DL_GPIO_setPins(MOTOR_ZUO_IN1_PORT, MOTOR_ZUO_IN1_PIN);
#define ZUO_IN1_OFF  DL_GPIO_clearPins(MOTOR_ZUO_IN1_PORT, MOTOR_ZUO_IN1_PIN);
#define ZUO_IN2_ON   DL_GPIO_setPins(MOTOR_ZUO_IN2_PORT, MOTOR_ZUO_IN2_PIN);
#define ZUO_IN2_OFF  DL_GPIO_clearPins(MOTOR_ZUO_IN2_PORT, MOTOR_ZUO_IN2_PIN);
#define YOU_IN1_ON   DL_GPIO_setPins(MOTOR_YOU_IN1_PORT, MOTOR_YOU_IN1_PIN);
#define YOU_IN1_OFF  DL_GPIO_clearPins(MOTOR_YOU_IN1_PORT, MOTOR_YOU_IN1_PIN);
#define YOU_IN2_ON   DL_GPIO_setPins(MOTOR_YOU_IN2_PORT, MOTOR_YOU_IN2_PIN);
#define YOU_IN2_OFF  DL_GPIO_clearPins(MOTOR_YOU_IN2_PORT, MOTOR_YOU_IN2_PIN);


void Set_Pwm(int a,int b);
#endif
