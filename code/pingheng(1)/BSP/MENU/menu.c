#include "menu.h"
#include "key.h"
#include "oled.h"
#include "board.h"
#include <stdio.h>
#include "moter.h"
#include <math.h>
int i1 = 0;
int i2 = 0;

extern __IO uint32_t uwTick;
extern __IO uint32_t oled_Tick;
uint32_t key_Tick = 0;

extern volatile int jb;

int beep = 0;
int beep_last = 0;
//uint8_t t = 0;
//    uint8_t len = 0;  
    
//     float r, p, y;
/**********************************************************

                     以下为一级菜单

**********************************************************/

   //工程中的主频默认是32MHz，如果有修改请使用修改后的主频
int menu1()           
{
//	int flag=1; 
//   //记录你的选择
//      OLED_ShowString(12,0,(uint8_t *)"1.mode1",16,1);
//      OLED_ShowString(12,16,(uint8_t *)"2.mode2",16,1);
//      OLED_ShowString(12,32,(uint8_t *)"3.mode3",16,1);
//      OLED_ShowString(12,48,(uint8_t *)"4.mode4",16,1);
//           OLED_Refresh();

//	while(1)
//	{
//		if(key0==0)       //***下一项***
//		{	
//        if(uwTick - key_Tick>=10)   //无阻塞防抖
//           { 
//              key_Tick = uwTick; 
//            while(key0==0); //按下后不松手，则停在这
//            delay_ms(10);	  //防抖
//            flag++;
//            if(flag==5) flag=1;
//           }              
//		}
//		
//		if(key1==0)       //***确认***
//		{
//        if(uwTick - key_Tick>=10)   //无阻塞防抖
//           { 
//              
//           key_Tick = uwTick;     
//			while(key1==0); //按下后不松手，则停在这
//              
//            delay_ms(10);              
//			OLED_Clear();   //清屏
//			return(flag);   //返回你的选择
//           }
//         
//	   }
//         if(uwTick - oled_Tick >800)  //无阻塞形式，每200ms更新一次屏幕
//         {
//            oled_Tick = uwTick;
//            switch(flag)      //光标移动
//            {
//               case 1:
//               {
//                  OLED_ShowString(0,16,(uint8_t *)" ",16,1);
//                  OLED_ShowString(0,32,(uint8_t *)" ",16,1);
//                  OLED_ShowString(0,48,(uint8_t *)" ",16,1);
//                  OLED_ShowString(0,0,(uint8_t *)"*",16,1);
//                   OLED_Refresh();

//               }break;
//               case 2:
//               {
//                  OLED_ShowString(0,0,(uint8_t *)" ",16,1);
//                  OLED_ShowString(0,32,(uint8_t *)" ",16,1);
//                  OLED_ShowString(0,48,(uint8_t *)" ",16,1);
//                  OLED_ShowString(0,16,(uint8_t *)"*",16,1);
//                   OLED_Refresh();

//               }break;
//               case 3:
//               {
//                  OLED_ShowString(0,0,(uint8_t *)" ",16,1);
//                  OLED_ShowString(0,16,(uint8_t *)" ",16,1);
//                  OLED_ShowString(0,48,(uint8_t *)" ",16,1);
//                  OLED_ShowString(0,32,(uint8_t *)"*",16,1);	
//                   OLED_Refresh();

//                  
//               }break;
//               case 4:
//               {
//                  OLED_ShowString(0,0,(uint8_t *)" ",16,1);
//                  OLED_ShowString(0,16,(uint8_t *)" ",16,1);
//                  OLED_ShowString(0,32,(uint8_t *)" ",16,1);
//                  OLED_ShowString(0,48,(uint8_t *)"*",16,1);		
//                     OLED_Refresh();
//                  
//               }break;
//            }		
//         }
//	}
//}

///**********************************************************

//                     以下为二级菜单

//**********************************************************/
//int menu2()
//{
////   int i=0;
////   int i1 = 0;
//   OLED_ShowString(0,0,(uint8_t *)"mode1",16,1);
//      OLED_Refresh();
//   
//   	while(1)
//	{
//     
////   
////      sprintf((uint8_t*)display_buf,"  i=%d ",i);
////      OLED_ShowString(10,4,"display_buf",8);
//      
////       OLED_ShowSNum(10,6,key0,2);
////       OLED_ShowSNum(20,6,key1,2);
//            if( key1==0) 
//        { 
//              if(uwTick - key_Tick>=10)   //无阻塞消抖
//                 { 
//                    
//                 key_Tick = uwTick;     
//      //     OLED_ShowSNum(10,6,key1,2);
//                    while( key1==0) ;
//                     delay_ms(5);//消抖
//                    i1=!i1;
//                 }
//        }

//          if(i1==1) 
//        {
//            if(uwTick - oled_Tick>500){//500ms刷新一次屏幕
//            oled_Tick = uwTick;
//            OLED_ShowString(0,16,(uint8_t *)"start",16,1);
//            OLED_Refresh();  }
//            
//            
//            
//            
//           
//        }
//        else if(i1==0)
//        {
//            if(uwTick - oled_Tick>500){//500ms刷新一次屏幕
//               oled_Tick = uwTick;
//                  OLED_ShowString(0,16,(uint8_t *)"stop  ",16,1);
//                  OLED_Refresh();}
//           
//                 jb = 0;Set_Pwm(0,0);   

//        }    
//        
//            if(key2 == 0)//***返回***
//            {
//              if(uwTick - key_Tick>=10)   //无阻塞消抖
//                 { 
//                    
//                 key_Tick = uwTick; 
//               while(key2 == 0); //按下后不松手，则停在这
//               OLED_Clear();
//               return 0;
//                    
//                 }
//            }


//   }
//}



//int menu3()
//{
////   uint8_t i=0;
////     OLED_ShowString(10,0,"mode2",2);
//         if(uwTick - oled_Tick>500){//500ms刷新一次屏幕
//         oled_Tick = uwTick;
//   OLED_ShowString(0,0,(uint8_t *)"mode2",16,1);
//   OLED_Refresh();}

//   	while(1)
//	{
//            if( key1 == 0) 
//        {
//        if(uwTick - key_Tick>=10)   //无阻塞消抖
//           { 
//              
//           key_Tick = uwTick; 
//           while( key1 == 0) ;
//               delay_ms(5);//消抖
//           i2=!i2;
//           }
//        }
//          if(i2==1) 
//        {
//           
//          if(uwTick - oled_Tick>500){//500ms刷新一次屏幕
//         oled_Tick = uwTick;
//            OLED_ShowString(0,16,(uint8_t *)"start",16,1);
//           OLED_Refresh();}

//        }
//        else 
//        {
//       if(uwTick - oled_Tick>500){//500ms刷新一次屏幕
//         oled_Tick = uwTick; 
//          OLED_ShowString(0,16,(uint8_t *)"stop  ",16,1);
//          
//           OLED_Refresh();}
//                           
//           jb = 0;Set_Pwm(0,0);   
//        }    
//   
//		if(key2 == 0)//***返回***
//		{
//        if(uwTick - key_Tick>=10)   //无阻塞消抖
//           { 
//              
//           key_Tick = uwTick; 
//			while(key2 == 0); //按下后不松手，则停在这
//			OLED_Clear();
//			return 0;
//           }
//		}

//   }
//}

//int menu4()
//{
//   uint8_t i=0;
////   OLED_ShowString(10,0,"mode3",2);
//            if(uwTick - oled_Tick>500){//500ms刷新一次屏幕
//         oled_Tick = uwTick;
//      OLED_ShowString(0,0,(uint8_t *)"mode3",16,1);
//   OLED_Refresh();}

//   	while(1)
//	{
//       if( key1 == 0) 
//        {
//        if(uwTick - key_Tick>=10)   //无阻塞消抖
//           { 
//              
//           key_Tick = uwTick; 
//           while( key1 == 0) ;
//               delay_ms(5);//消抖
//           i=!i;
//           }
//           
//        }
//          if(i==1) 
//        {
//          if(uwTick - oled_Tick>500){//500ms刷新一次屏幕
//         oled_Tick = uwTick;
//           OLED_ShowString(0,16,(uint8_t *)"start",16,1);
//           OLED_Refresh();}
//          
//           
//           
//        }
//        else 
//        {
//        if(uwTick - oled_Tick>1000){//500ms刷新一次屏幕
//         oled_Tick = uwTick;
//           OLED_ShowString(0,16,(uint8_t *)"stop  ",16,1);
//           OLED_Refresh();}
//        
//           jb = 0; Set_Pwm(0,0);   


//        }   
//   
//		if(key2 == 0)//***返回***
//		{
//        if(uwTick - key_Tick>=10)   //无阻塞消抖
//           { 
//              
//           key_Tick = uwTick; 
//			while(key2 == 0); //按下后不松手，则停在这
//			OLED_Clear();
//			return 0;
//           }
//		}


//   }
//}
//   unsigned char sbuff[10];
//int menu5()
//{
//   uint8_t i=0;
//               if(uwTick - oled_Tick>500){//500ms刷新一次屏幕
//         oled_Tick = uwTick;
//      OLED_ShowString(0,0,(uint8_t *)"mode4",16,1);
//      OLED_Refresh();}
//   
////      OLED_ShowString(10,0,"mode4",2);
//   	while(1)
//	{
//     
//       if( key1 == 0) 
//        {
//        if(uwTick - key_Tick>=10)   //无阻塞消抖
//           { 
//              
//           key_Tick = uwTick; 
//           while( key1 == 0) ;
//               delay_ms(5);//消抖
//           i=!i;
//           }
//        }
//          if(i==1) 
//        {         
//           OLED_ShowString(0,16,(uint8_t *)"start",16,1);
//           OLED_Refresh();     

//           
//        }
//        else 
//        {
//            OLED_ShowString(0,16,(uint8_t *)"stop  ",16,1);
//            OLED_Refresh();
//              jb = 0;Set_Pwm(0,0);  
////       OLED_ShowString(10,2,"stop ",2);
//       //  Set_Pwm1(0,0);
////            Motor_L_PWM(0);  Motor_R_PWM(0);
//        }   
//      
//		if(key2==0)//***返回***
//		{
//        if(uwTick - key_Tick>=10)   //无阻塞消抖
//           { 
//              
//           key_Tick = uwTick; 
//			while(key2 == 0); //按下后不松手，则停在这
//			OLED_Clear();
//			return 0;
//           }
//		}


//   }
}