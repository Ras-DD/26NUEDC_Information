/*
 * ������������Ӳ�������������չ����Ӳ�����Ϲ���ȫ�����?
 * �����������www.lckfb.com
 * ����֧�ֳ�פ��̳���κμ������⻶ӭ��ʱ����ѧϰ
 * ������̳��https://oshwhub.com/forum
 * ��עbilibili�˺ţ������������塿���������ǵ����¶�̬��
 * ��������׬Ǯ���������й�����ʦΪ����
 * Change Logs:
 * Date           Author       Notes
 * 2024-06-26     LCKFB     first version
 */
#include "board.h"
#include "stdio.h"
#include "ti_msp_dl_config.h"
#include "fifo.h"
#define RE_0_BUFF_LEN_MAX	128

volatile uint8_t  recv0_buff[RE_0_BUFF_LEN_MAX] = {0};
volatile uint16_t recv0_length = 0;
volatile uint8_t  recv0_flag = 0;

volatile unsigned char uart_data = 0;

 





void board_init(void)
{
	// SYSCFG��ʼ��
	SYSCFG_DL_init();
	fifo_initQueue();
	//��������жϱ��?
	NVIC_ClearPendingIRQ(UART_0_INST_INT_IRQN);
	//ʹ�ܴ����ж�
	NVIC_EnableIRQ(UART_0_INST_INT_IRQN);
	NVIC_ClearPendingIRQ(UART_2_INST_INT_IRQN);
	NVIC_EnableIRQ(UART_2_INST_INT_IRQN);
	
//	printf("Board Init [[ ** LCKFB ** ]]\r\n");
}

//����δ�ʱ��ʵ�ֵľ�ȷus��ʱ
void delay_us(unsigned long __us) 
{
    uint32_t ticks;
    uint32_t told, tnow, tcnt = 38;

    // ������Ҫ��ʱ���� = �ӳ�΢���� * ÿ΢���ʱ����?
    ticks = __us * (32000000 / 1000000);

    // ��ȡ��ǰ��SysTickֵ
    told = SysTick->VAL;

    while (1)
    {
        // �ظ�ˢ�»�ȡ��ǰ��SysTickֵ
        tnow = SysTick->VAL;

        if (tnow != told)
        {
            if (tnow < told)
                tcnt += told - tnow;
            else
                tcnt += SysTick->LOAD - tnow + told;

            told = tnow;

            // ����ﵽ����Ҫ��ʱ���������˳�ѭ��?
            if (tcnt >= ticks)
                break;
        }
    }
}
//����δ�ʱ��ʵ�ֵľ�ȷms��ʱ
void delay_ms(unsigned long ms) 
{
	delay_us( ms * 1000 );
}

void delay_1us(unsigned long __us){ delay_us(__us); }
void delay_1ms(unsigned long ms){ delay_ms(ms); }

//���ڷ��͵����ַ�
void uart0_send_char(char ch) {
    uint32_t timeout = 100000;  // �ʵ�ֵ
    while(DL_UART_isBusy(UART_0_INST) == true) {
        if(--timeout == 0) break;   // ��ʱ���˳���������
    }
    DL_UART_Main_transmitData(UART_0_INST, ch);
}
//���ڷ����ַ���
void uart0_send_string(char* str)
{
	//��ǰ�ַ�����ַ���ڽ�β ���� �ַ����׵�ַ��Ϊ��
	while(*str!=0&&str!=0)
	{
		//�����ַ����׵�ַ�е��ַ��������ڷ������֮���׵�ַ����?
		uart0_send_char(*str++);
	}
}
void send_str(char* s) 
{ 
    uart0_send_string(s); 
}

void send_int(int16_t num)
{
    if (num < 0) {
        uart0_send_char('-');
        num = -num;
    }
    if (num >= 10000) uart0_send_char('0' + num/10000);
    if (num >= 1000) uart0_send_char('0' + (num%10000)/1000);
    if (num >= 100) uart0_send_char('0' + (num%1000)/100);
    if (num >= 10) uart0_send_char('0' + (num%100)/10);
    uart0_send_char('0' + num%10);
}

void send_float(float num)
{
    int16_t integer;
    uint16_t fractional;
    
    if (num < 0) {
        uart0_send_char('-');
        num = -num;
    }
    
    integer = (int16_t)num;
    fractional = (uint16_t)((num - integer) * 100 + 0.5f);
    
    if (integer >= 100) uart0_send_char('0' + integer / 100);
    if (integer >= 10) uart0_send_char('0' + (integer % 100) / 10);
    uart0_send_char('0' + integer % 10);
    
    uart0_send_char('.');
    uart0_send_char('0' + fractional / 10);
    uart0_send_char('0' + fractional % 10);
}

#if !defined(__MICROLIB)
//��ʹ��΢��Ļ�����Ҫ��������ĺ���
#if (__ARMCLIB_VERSION <= 6000000)
//�����������AC5  �Ͷ�����������ṹ��?
struct __FILE
{
	int handle;
};
#endif

FILE __stdout;

//����_sys_exit()�Ա���ʹ�ð�����ģʽ
void _sys_exit(int x)
{
	x = x;
}
#endif


//printf�����ض���
int fputc(int ch, FILE *stream)
{
	//������0æ��ʱ��ȴ�����æ��ʱ���ٷ��ʹ��������ַ�?
	while( DL_UART_isBusy(UART_0_INST) == true );
	
	DL_UART_Main_transmitData(UART_0_INST, ch);
	
	return ch;
}

//���ڵ��жϷ�����
void UART_0_INST_IRQHandler2(void)//�����Ŀǰ�ò��ţ�������û��?
{
	uint8_t receivedData = 0;
   
   uint8_t Res;
   
   
   
	
	//��������˴����ж�?
	switch( DL_UART_getPendingInterrupt(UART_0_INST) )
	{
		case DL_UART_IIDX_RX://����ǽ����ж�?
         
   
			
			// ���շ��͹��������ݱ���
			Res = DL_UART_Main_receiveData(UART_0_INST);
      		if((USART_RX_STA&0x8000)==0)//����δ���?
			{
			if(USART_RX_STA&0x4000)//���յ���0x0d
				{
                 
				if(Res!=0x0a)USART_RX_STA=0;//���մ���,���¿�ʼ
               
				else USART_RX_STA|=0x8000;//���������?
				}
			else //��û�յ�0X0D
				{	
				if(Res==0x0d)USART_RX_STA|=0x4000;
				else
					{
					USART_RX_BUF[USART_RX_STA&0X3FFF]=Res ;
					USART_RX_STA++;
					if(USART_RX_STA>(USART_REC_LEN-1))USART_RX_STA=0;//�������ݴ���,���¿�ʼ����	  
					}		 
				}
			} 

//			// ��黺�����Ƿ�����?
//			if (recv0_length < RE_0_BUFF_LEN_MAX - 1)
//			{
//				recv0_buff[recv0_length++] = receivedData;

//				// ������������ٷ��ͳ�ȥ������ش�����ע�͵�
//				uart0_send_char(receivedData);
//			}
//			else
//			{
//				recv0_length = 0;
//			}

//			// ��ǽ��ձ��?
//			recv0_flag = 1;
		
			break;
		
		default://�����Ĵ����ж�
			break;
	}
   
   
//   //��������˴����ж�?
//    switch( DL_UART_getPendingInterrupt(UART_0_INST) )
//    {
//        case DL_UART_IIDX_RX://����ǽ����ж�?
//            //�ӷ��͹��������ݱ����ڱ�����
//            uart_data = DL_UART_Main_receiveData(UART_0_INST);
//            //������������ٷ��ͳ��?
//            uart0_send_char(uart_data);
//            break;

//        default://�����Ĵ����ж�
//            break;
//    }
//   
   
   
}
