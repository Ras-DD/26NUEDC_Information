#ifndef __KEY_H__
#define __KEY_H__


#include "ti_msp_dl_config.h"
#define key0 DL_GPIO_readPins(KEY_SW1_PORT, KEY_SW1_PIN )
#define key1 DL_GPIO_readPins(KEY_SW2_PORT, KEY_SW2_PIN )
#define key2 DL_GPIO_readPins(KEY_SW3_PORT, KEY_SW3_PIN )

#define BEEP_ON  DL_GPIO_setPins(BEEP_PORT,BEEP_PINA_14_PIN);
#define BEEP_OFF DL_GPIO_clearPins(BEEP_PORT,BEEP_PINA_14_PIN);
void Buzzer_ON();
void Buzzer_OFF();
void Buzzer_Check();
uint8_t Get_Key_Value(void);
#endif
