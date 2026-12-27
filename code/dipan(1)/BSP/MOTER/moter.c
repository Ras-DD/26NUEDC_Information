#include "board.h"
#include "moter.h"
#include "ti_msp_dl_config.h"


/**************************************************************************
*  �������ܣ�����ֵ����
*  ��ڲ�����int
*  ����  ֵ��unsigned int
**************************************************************************/
static uint16_t myabs(int16_t a)
{ 		   
	int16_t temp;
	if(a<0)  temp=-a;  
	else temp=a;
	return temp;
}

void PWM_Xianfu(int max,int *PWM)
{
	if(*PWM>max)  *PWM = max;
	if(*PWM<-max) *PWM =-max;
}

/**************************************************************************
�������ܣ���ֵ��PWM�Ĵ���
��ڲ���������pwm������pwm
����  ֵ����
**************************************************************************/
void Set_Pwm(int a,int b)//zuo_in1-> PA18,in2-> PB18,you_in1 -> PB19,in2 ->PA21
{
//  a=100-a; b=100-b;
  uint32_t PWMA,PWMB; 
	//��������

    if(a < 0)  // ����
    { 
        ZUO_IN1_ON;
        ZUO_IN2_OFF;
    }
    else if (a > 0)  // ǰ��
    {    
        ZUO_IN1_OFF;
        ZUO_IN2_ON;
    }
    PWMA = myabs(a);
//�ҵ������
 if(b < 0)  // ����
    {  
        YOU_IN1_ON;
        YOU_IN2_OFF;
    }
    else if (b > 0) // ǰ��
    {    
        YOU_IN1_OFF;
        YOU_IN2_ON;
    }
    PWMB = myabs(b);
	if(a == 0)
	{
	    ZUO_IN1_ON;
      ZUO_IN2_ON; 		
	}
  if(b == 0)
	{
	   YOU_IN1_ON;
		 YOU_IN2_ON;
		
	}
    DL_Timer_setCaptureCompareValue(PWM_A0_INST, PWMA, GPIO_PWM_A0_C1_IDX);//zuo
    DL_Timer_setCaptureCompareValue(PWM_A0_INST, PWMB, GPIO_PWM_A0_C2_IDX);//you
}	      
   
   
     

       

   



//     TA0CCR1 = PWMA; // PWM1�Ĺ�������
//     TA0CCR2 = PWMB; // PWM2�Ĺ�������   
//     TA0CCR3 = PWMC; // PWM3�Ĺ�������
//     TA0CCR4 = PWMD; // PWM4�Ĺ������� 
//         OLED_ShowSNum(16,6,PWMB,2);
//         OLED_ShowSNum(24,6,PWMC,2);
//         OLED_ShowSNum(32,6,PWMD,2);
//         OLED_ShowSNum(40,6,R2,2);
//         OLED_ShowSNum(48,6,R3,2);

















