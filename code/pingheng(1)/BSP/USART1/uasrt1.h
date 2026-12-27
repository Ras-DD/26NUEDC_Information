#ifndef UASRT1_H
#define UASRT1_H

#include <stdint.h>
#include "ti_msp_dl_config.h"
#include "fifo.h"

#define USART1_MAX_SEND_LEN    128

extern __IO uint8_t rxCmd[FIFO_SIZE];
extern __IO uint8_t rxCount;

void u1_printf(char* fmt, ...);
void usart_getCmd(void);
void usart_SendCmd(__IO uint8_t *cmd, uint8_t len);
void usart_SendByte(uint16_t data);

#endif