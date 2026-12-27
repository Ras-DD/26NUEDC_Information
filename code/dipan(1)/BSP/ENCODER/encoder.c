#include "encoder.h"
#include "board.h"
#include <stdio.h>
#include "ti_msp_dl_config.h"
#include "key.h"
// 定义了两个编码器的计数器，用于计算编码器的旋转圈数
 volatile int _encoder_l_count = 0, _encoder_r_count = 0;
 int i=0;

static void encoder_function2(void)
{
 //处理左编码器A相中断,A相上升沿
	if (DL_GPIO_getEnabledInterruptStatus(ENCODER_Left_A_PORT , ENCODER_Left_A_PIN))
	{
			 if(DL_GPIO_readPins(ENCODER_Left_A_PORT ,ENCODER_Left_B_PIN)==0)  //B逻辑低
			 {
						 
						_encoder_l_count--; //计数增
			 }
			 else                                                                       //B逻辑高
			 {
						 _encoder_l_count++; //计数减
			 }
			// 清除A相的中断状态
			DL_GPIO_clearInterruptStatus(ENCODER_Left_A_PORT , ENCODER_Left_A_PIN);
	}  

//处理左编码器B相中断,B相下降沿
//    if (DL_GPIO_getEnabledInterruptStatus(ENCODER_Left_B_PORT, ENCODER_Left_B_PIN))
//    {
//         if(DL_GPIO_readPins(ENCODER_Left_B_PORT,ENCODER_Left_A_PIN)==0)  //A逻辑低
//         {
//               
//              _encoder_l_count--; //计数增
//         }
//         else                                                                     
//         {
//               _encoder_l_count++; //计数减
//         }
//        // 清除B相的中断状态
//        DL_GPIO_clearInterruptStatus(ENCODER_Left_B_PORT, ENCODER_Left_B_PIN);
//    }
    
    
   
     //处理右编码器A相中断,A相上升沿
    if (DL_GPIO_getEnabledInterruptStatus(ENCODER_Right_A_PORT , ENCODER_Right_A_PIN))
    {
         if(DL_GPIO_readPins(ENCODER_Right_B_PORT ,ENCODER_Right_B_PIN)==0)  //B逻辑低
         {
               
              _encoder_r_count++; //计数增
         }
         else                                                                       //B逻辑高
         {
               _encoder_r_count--; //计数减
         }
        // 清除A相的中断状态
        DL_GPIO_clearInterruptStatus(ENCODER_Right_A_PORT , ENCODER_Right_A_PIN);
    }  

////处理右编码器B相中断,B相下降沿
//    if (DL_GPIO_getEnabledInterruptStatus(ENCODER_Right_B_PORT, ENCODER_Right_B_PIN))
//    {
//         if(DL_GPIO_readPins(ENCODER_Right_B_PORT,ENCODER_Right_A_PIN)==0)  //A逻辑低
//         {
//               
//              _encoder_r_count++; //计数增
//         }
//         else                                                                     
//         {
//               _encoder_r_count--; //计数减
//         }
//        // 清除B相的中断状态
//        DL_GPIO_clearInterruptStatus(ENCODER_Right_B_PORT, ENCODER_Right_B_PIN);
//    }
}

/**
 * @brief 处理中断组1的中断服务函数
 *
 * 该函数用于处理中断组1中的中断。根据中断组1中待处理的中断，确定中断源，并执行相应的处理函数。
 * 不接受任何参数，也不返回任何值。
 */
void GROUP1_IRQHandler(void)
{
  
     
    // 确定中断源并进行相应的处理
    switch (DL_Interrupt_getPendingGroup(DL_INTERRUPT_GROUP_1))
    {
    case DL_INTERRUPT_GROUP1_IIDX_GPIOA: // 当中断源为编码器中断时
    {
        // 调用编码器中断处理函数
        encoder_function2();
    }
    break;
		
//    case GPIO_MPU_INT_IIDX: // 当中断源为GPIO或MPU中断时
//    {
//        // 从MPU获取姿态数据
////        mpu_dmp_get_data(&pitch, &roll, &yaw);
////        MPU_Get_Gyroscope(&gx, &gy, &gz);
//    }
//    break;
    default: // 对于其他中断源，不进行处理
        break;
    }
}