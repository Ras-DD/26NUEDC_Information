#include "uasrt1.h"
#include "stdarg.h"	 	 
#include "stdio.h"	 	 
#include "string.h"	
#include "ti_msp_dl_config.h" 
#include "board.h"
uint8_t USART1_TX_BUF[USART1_MAX_SEND_LEN];

void u1_printf(char* fmt, ...)  
{  
    uint16_t i, j; 
    va_list ap; 
    va_start(ap, fmt);
    vsprintf((char*)USART1_TX_BUF, fmt, ap);
    va_end(ap);
    i = strlen((const char*)USART1_TX_BUF);
    for(j = 0; j < i; j++) {
        uart0_send_char(USART1_TX_BUF[j]);  // 复用 board.c 中的函数
    } 
}
