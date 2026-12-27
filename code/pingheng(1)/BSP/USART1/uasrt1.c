#include "uasrt1.h"
#include "stdarg.h"	 	 
#include "stdio.h"	 	 
#include "string.h"	
#include "ti_msp_dl_config.h" 
#include "board.h"
uint8_t USART1_TX_BUF[USART1_MAX_SEND_LEN];
__IO uint8_t rxCmd[FIFO_SIZE] = {0};
__IO uint8_t rxCount = 0;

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

void usart_getCmd(void)
{
    __IO uint16_t i = 0;

    rxCount = fifo_queueLength();
    for (i = 0; i < rxCount; i++) {
        rxCmd[i] = fifo_deQueue();
    }
}

void usart_SendCmd(__IO uint8_t *cmd, uint8_t len)
{
    __IO uint8_t i = 0;

    for (i = 0; i < len; i++) {
        usart_SendByte(cmd[i]);
    }
}

void usart_SendByte(uint16_t data)
{
    __IO uint16_t timeout = 0;

    while (DL_UART_isBusy(UART_2_INST) == true) {
        ++timeout;
        if (timeout > 8000) {
            return;
        }
    }

    DL_UART_Main_transmitData(UART_2_INST, data);
}

void UART_2_INST_IRQHandler(void)
{
    switch (DL_UART_getPendingInterrupt(UART_2_INST)) {
        case DL_UART_IIDX_RX:
            while (!DL_UART_isRXFIFOEmpty(UART_2_INST)) {
                fifo_enQueue((uint8_t)DL_UART_Main_receiveData(UART_2_INST));
            }
            break;

        default:
            break;
    }

    DL_UART_clearInterruptStatus(UART_2_INST, DL_UART_MAIN_INTERRUPT_RX);
}