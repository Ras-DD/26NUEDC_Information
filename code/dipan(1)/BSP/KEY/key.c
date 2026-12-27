#include "key.h"
#include "ti_msp_dl_config.h"
#include "board.h"
extern __IO uint32_t uwTick;

// 按键按下判断（按下为0）
#define KEY1_PRESSED (DL_GPIO_readPins(KEY_SW1_PORT, KEY_SW1_PIN) == 0)
#define KEY2_PRESSED (DL_GPIO_readPins(KEY_SW2_PORT, KEY_SW2_PIN) == 0)
#define KEY3_PRESSED (DL_GPIO_readPins(KEY_SW3_PORT, KEY_SW3_PIN) == 0)
void Buzzer_ON()
{
      DL_GPIO_clearPins(BUZZER_RLY_PORT, BUZZER_RLY_PIN );
	    DL_GPIO_setPins(BUZZER_Buzzer_PORT,BUZZER_Buzzer_PIN );
}
void Buzzer_OFF()
{
      DL_GPIO_setPins(BUZZER_RLY_PORT, BUZZER_RLY_PIN );
	    DL_GPIO_clearPins(BUZZER_Buzzer_PORT,BUZZER_Buzzer_PIN );
}
void Buzzer_Check()
{
Buzzer_ON();
	delay_ms(200);
	Buzzer_OFF();
}
uint8_t Get_Key_Value(void)
{
    static uint32_t last_key_time = 0;
    
    if(KEY1_PRESSED && (uwTick - last_key_time) >= 20)
    {
        last_key_time = uwTick;
        return 1;
    }
    
    if(KEY2_PRESSED && (uwTick - last_key_time) >= 20)
    {
        last_key_time = uwTick;
        return 2;
    }
		if(KEY3_PRESSED && (uwTick - last_key_time) >=20)
    {
        last_key_time = uwTick;
        return 3;
    }
    
    return 0;
}