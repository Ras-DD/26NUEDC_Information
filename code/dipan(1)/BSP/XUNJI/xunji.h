#ifndef XUNJI_H_
#define XUNJI_H_

#include "../../ti_msp_dl_config.h"

// º¯ÊýÉùÃ÷
void xunji_shua_xin(void);
uint8_t my_GPIO_readPin(GPIO_Regs *gpio, uint32_t pins);
int xunji_biao_zhi(void);
void Check_Crossroad(void);
void Turn_angle(unsigned char *Angle);
void Wudibaolong(void);
void Set_Just_Exit_Turn(void);
extern volatile uint8_t is_lost;
extern volatile uint8_t last_turn_direction;
#endif