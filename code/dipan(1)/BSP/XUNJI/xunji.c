#include "xunji.h"
#include "ti_msp_dl_config.h"
#include "board.h"
#include "pid.h"
#include "moter.h"
#include "key.h"
#include "math.h"
#include "key.h"
#include "imu.h"
volatile float xun = 0;
extern __IO uint32_t uwTick;
extern float angle_last_err;             /* 上次误差 */
extern float angle_err_sum;              /* 误差累计 */

 volatile float last_xun = 3;
extern volatile float purpose;
extern volatile int turn_active;         /* 转弯控制标志 */
extern volatile int jb;
    extern volatile int mode;
int entered_state0 = 0;                  /* 标志位：0=未执行进入动作，1=已执�?*/

//extern volatile int mp;

/* 找到最低位1的位�?*/
static uint16_t find_set_bit(uint32_t num)
{
    uint8_t bit_position = 0;
    while (!(num & 1)) {
        num >>= 1;
        bit_position++;
    }
    return bit_position;
}

uint8_t my_GPIO_readPin(GPIO_Regs *gpio, uint32_t pins)
{
    uint16_t bit_position;
    uint32_t read_32;
    bit_position = find_set_bit(pins);
    read_32 = DL_GPIO_readPins(gpio, pins);
    return ((read_32 >> bit_position) & 1);
}

/* 8路灰�? L4→PA14, L3→PA12, L2→PB13, L1→PA13, R1→PB3, R2→PB6, R3→PB14, R4→PB15 */
void xunji_shua_xin()
{

     float z = 0;
    uint8_t l4 = 0, l3 = 0, l2 = 0, l1 = 0, r1 = 0, r2 = 0, r3 = 0, r4 = 0;

//    /* 读取传感�?*/
//      if(0 < my_GPIO_readPin(GPIO_XUNJI_L4_PORT, GPIO_XUNJI_L4_PIN)) {l4 = 1; z++;} else {l4 = 0;}
//      if(0 < my_GPIO_readPin(GPIO_XUNJI_L3_PORT, GPIO_XUNJI_L3_PIN)) {l3 = 1; z++;} else {l3 = 0;}
//    if(0 < my_GPIO_readPin(GPIO_XUNJI_L2_PORT, GPIO_XUNJI_L2_PIN)) {l2 = 1; z++;} else {l2 = 0;}
//    if(0 < my_GPIO_readPin(GPIO_XUNJI_L1_PORT, GPIO_XUNJI_L1_PIN)) {l1 = 1; z++;} else {l1 = 0;}
//    if(0 < my_GPIO_readPin(GPIO_XUNJI_R1_PORT, GPIO_XUNJI_R1_PIN)) {r1 = 1; z++;} else {r1 = 0;}
//    if(0 < my_GPIO_readPin(GPIO_XUNJI_R2_PORT, GPIO_XUNJI_R2_PIN)) {r2 = 1; z++;} else {r2 = 0;}
//    if(0 < my_GPIO_readPin(GPIO_XUNJI_R3_PORT, GPIO_XUNJI_R3_PIN)) {r3 = 1; z++;} else {r3 = 0;}
//    if(0 < my_GPIO_readPin(GPIO_XUNJI_R4_PORT, GPIO_XUNJI_R4_PIN)) {r4 = 1; z++;} else {r4 = 0;}
		 if(0 < my_GPIO_readPin(GPIO_XUNJI_L4_PORT, GPIO_XUNJI_L4_PIN)) {l4 = 0; } else {l4 = 1;z++;}
      if(0 < my_GPIO_readPin(GPIO_XUNJI_L3_PORT, GPIO_XUNJI_L3_PIN)) {l3 = 0;} else {l3 = 1;z++;}
    if(0 < my_GPIO_readPin(GPIO_XUNJI_L2_PORT, GPIO_XUNJI_L2_PIN)) {l2 = 0;} else {l2 = 1;z++;}
    if(0 < my_GPIO_readPin(GPIO_XUNJI_L1_PORT, GPIO_XUNJI_L1_PIN)) {l1 = 0; } else {l1 = 1;z++;}
    if(0 < my_GPIO_readPin(GPIO_XUNJI_R1_PORT, GPIO_XUNJI_R1_PIN)) {r1 =0; } else {r1 = 1;z++;}
    if(0 < my_GPIO_readPin(GPIO_XUNJI_R2_PORT, GPIO_XUNJI_R2_PIN)) {r2 = 0;} else {r2 = 1;z++;}
    if(0 < my_GPIO_readPin(GPIO_XUNJI_R3_PORT, GPIO_XUNJI_R3_PIN)) {r3 = 0;} else {r3 = 1;z++;}
    if(0 < my_GPIO_readPin(GPIO_XUNJI_R4_PORT, GPIO_XUNJI_R4_PIN)) {r4 = 0;} else {r4 = 1;z++;}
    if(z == 0) {
        /* 丢线时保持上次�?*/
        if(last_xun < 4.5) xun = 1;
        else if(last_xun > 4.5) xun = 8;
        else xun = 4.5;
        return;
    }
  
    /* 计算加权平均 */
    float new_xun = (l4*1 + l3*2 + l2*3 + l1*4 + r1*5 + r2*6 + r3*7 + r4*8) / z;
    xun = new_xun;

    /* 更新上次的有效�?*/
    if(xun != 0) {
        last_xun = xun;
    }
}

/* 路口识别，有黑线返回1 */
int xunji_biao_zhi()
{

      uint8_t l4 = 0, l3 = 0, l2 = 0, l1 = 0, r1 = 0, r2 = 0, r3 = 0, r4 = 0;

    /* 读取传感�?*/
//      if(0 < my_GPIO_readPin(GPIO_XUNJI_L4_PORT, GPIO_XUNJI_L4_PIN)) {l4 = 1;} else {l4 = 0;}
//      if(0 < my_GPIO_readPin(GPIO_XUNJI_L3_PORT, GPIO_XUNJI_L3_PIN)) {l3 = 1;} else {l3 = 0;}
//    if(0 < my_GPIO_readPin(GPIO_XUNJI_L2_PORT, GPIO_XUNJI_L2_PIN)) {l2 = 1;} else {l2 = 0;}
//    if(0 < my_GPIO_readPin(GPIO_XUNJI_L1_PORT, GPIO_XUNJI_L1_PIN)) {l1 = 1;} else {l1 = 0;}
//    if(0 < my_GPIO_readPin(GPIO_XUNJI_R1_PORT, GPIO_XUNJI_R1_PIN)) {r1 = 1;} else {r1 = 0;}
//    if(0 < my_GPIO_readPin(GPIO_XUNJI_R2_PORT, GPIO_XUNJI_R2_PIN)) {r2 = 1;} else {r2 = 0;}
//    if(0 < my_GPIO_readPin(GPIO_XUNJI_R3_PORT, GPIO_XUNJI_R3_PIN)) {r3 = 1;} else {r3 = 0;}
//    if(0 < my_GPIO_readPin(GPIO_XUNJI_R4_PORT, GPIO_XUNJI_R4_PIN)) {r4 = 1;} else {r4 = 0;}
 if(0 < my_GPIO_readPin(GPIO_XUNJI_L4_PORT, GPIO_XUNJI_L4_PIN)) {l4 = 0;} else {l4 = 1;}
      if(0 < my_GPIO_readPin(GPIO_XUNJI_L3_PORT, GPIO_XUNJI_L3_PIN)) {l3 = 0;} else {l3 = 1;}
    if(0 < my_GPIO_readPin(GPIO_XUNJI_L2_PORT, GPIO_XUNJI_L2_PIN)) {l2 =0;} else {l2 = 1;}
    if(0 < my_GPIO_readPin(GPIO_XUNJI_L1_PORT, GPIO_XUNJI_L1_PIN)) {l1 = 0;} else {l1 = 1;}
    if(0 < my_GPIO_readPin(GPIO_XUNJI_R1_PORT, GPIO_XUNJI_R1_PIN)) {r1 = 0;} else {r1 =1;}
    if(0 < my_GPIO_readPin(GPIO_XUNJI_R2_PORT, GPIO_XUNJI_R2_PIN)) {r2 = 0;} else {r2 = 1;}
    if(0 < my_GPIO_readPin(GPIO_XUNJI_R3_PORT, GPIO_XUNJI_R3_PIN)) {r3 = 0;} else {r3 = 1;}
    if(0 < my_GPIO_readPin(GPIO_XUNJI_R4_PORT, GPIO_XUNJI_R4_PIN)) {r4 = 0;} else {r4 = 1;}
      /* 这里�?路循迹传感器，请注意 */

//      if( (l4 || l3 || l2 || l1 || r1 || r2 || r3 || r4) == 1)  /* 检测到黑线，返�? */
//         {return 0;}
//      else if( (l4 || l3 || l2 || l1 || r1 || r2 || r3 || r4) == 0)  /* 检测到全白，返�? */
//         {return 1;}
      if( (l4 || l3 || l2 || l1 || r1 || r2 || r3 || r4) == 0)  /* 检测到黑线，返�? */
         {return 1;}
      else if( (l4 || l3 || l2 || l1 || r1 || r2 || r3 || r4) == 1)  /* 检测到全白，返�? */
         {return 0;}

}

unsigned char Cross_Num = 0;
unsigned char State = 0;
unsigned char angle = 0;
unsigned char last_cross_detected = 0;
unsigned char luxian = 0;
unsigned char last_Cross_Num = 0xFF;     /* 记录已处理的路口�?*/
volatile uint8_t task_finished = 0;
volatile int is_turning = 0;             /* 在头文件声明，这里全局变量统一管理 */

void Turn_angle(unsigned char *Angle)
{
    /* 禁用 Yaw，使用绝对角�?*/
    delay_ms(50);
    is_turning = 1;

    /* 获取当前绝对角度 */
    float current_yaw = Gyro_GetAngleDeg();
    float target_delta = 0;

    switch(*Angle) {
        /* ===== 左转（负角度�?==== */
        case 10:   /* 左转30° */
            delay_ms(100); jb = 0; Set_Pwm(0, 0);
            delay_ms(80); target_delta = -30.0f;
            break;

        case 4:    /* 左转60° */
            delay_ms(100); jb = 0; Set_Pwm(0, 0);
            delay_ms(80); target_delta = -60.0f;
            break;

        case 2:    /* 左转75° */
            delay_ms(100); jb = 0; Set_Pwm(0, 0);
            delay_ms(80); target_delta = -75.0f;
            break;

        case 8:    /* 左转90° */
            delay_ms(80); jb = 0; Set_Pwm(0, 0);
            delay_ms(80); target_delta = -95.0f;
            break;
        case 13:    /* 左转45° */
            delay_ms(80); jb = 0; Set_Pwm(0, 0);
            delay_ms(80); target_delta = -45.0f;
            break;
        case 15:    /* 左转80° */
            delay_ms(80); jb = 0; Set_Pwm(0, 0);
            delay_ms(80); target_delta = -80.0f;
            break;

        /* ===== 右转（正角度�?==== */
        case 1:    /* 右转30° */
            delay_ms(100); jb = 0; Set_Pwm(0, 0);
            delay_ms(80); target_delta = 30.0f;
            break;

        case 11:   /* 右转60° */
            delay_ms(100); jb = 0; Set_Pwm(0, 0);
            delay_ms(80); target_delta = 60.0f;
            break;

        case 9:    /* 右转75° */
            delay_ms(100); jb = 0; Set_Pwm(0, 0);
            delay_ms(80); target_delta = 75.0f;
            break;

        case 7:    /* 右转90° */
            delay_ms(100); jb = 0; Set_Pwm(0, 0);
            delay_ms(80); target_delta = 90.0f;
            break;

        case 12:   /* 右转105° */
            delay_ms(100); jb = 0; Set_Pwm(0, 0);
            delay_ms(80); target_delta = 130.0f;
            break;

        case 3:    /* 掉头180° */
            delay_ms(100); jb = 0; Set_Pwm(0, 0);
            delay_ms(80); target_delta = 180.0f;
            break;
        case 16:   /* 右转200° */
            delay_ms(100); jb = 0; Set_Pwm(0, 0);
            delay_ms(80); target_delta = 200.0f;
        case 17:   /* 右转45° */
            delay_ms(100); jb = 0; Set_Pwm(0, 0);
            delay_ms(80); target_delta = 45.0f;
            break;
        /* ===== 直行 ===== */
        case 5:
            delay_ms(400); jb = 0; Set_Pwm(0, 0); delay_ms(100);
            break;
        case 14:
            delay_ms(60); jb = 0; Set_Pwm(0, 0); delay_ms(60);
            break;
        case 18:   /* 直行250ms */
             delay_ms(250); jb = 0; Set_Pwm(0, 0); delay_ms(100);
            break;
				case 19:   /* 右转45° */
            delay_ms(100); jb = 0; Set_Pwm(0, 0);
            delay_ms(80); target_delta = 180.0f;
            break;

        default:
            jb = 2;
            return;
    }

    /* 计算目标绝对角度 */
    float target = current_yaw + target_delta;

    /* 归一化到 0-360 */
    if(target >= 360) target -= 360;
    if(target < 0) target += 360;

    purpose = target;
    turn_active = 1;
    jb = 1;
}
void Check_Crossroad(void)
{
    if(is_turning) return;
    uint8_t l4 = 0, l3 = 0, l2 = 0, l1 = 0, r1 = 0, r2 = 0, r3 = 0, r4 = 0;
    static uint8_t cross_count = 0;
    static uint8_t next_cross_low_threshold = 0;
    static uint32_t cross1_time = 0;     /* 记录通过路口1的时�?*/
    static uint8_t cross1_passed = 0;    /* 是否已通过路口1 */

    /* 读取传感�?*/
//      if(0 < my_GPIO_readPin(GPIO_XUNJI_L4_PORT, GPIO_XUNJI_L4_PIN)) {l4 = 1;} else {l4 = 0;}
//      if(0 < my_GPIO_readPin(GPIO_XUNJI_L3_PORT, GPIO_XUNJI_L3_PIN)) {l3 = 1;} else {l3 = 0;}
//    if(0 < my_GPIO_readPin(GPIO_XUNJI_L2_PORT, GPIO_XUNJI_L2_PIN)) {l2 = 1;} else {l2 = 0;}
//    if(0 < my_GPIO_readPin(GPIO_XUNJI_L1_PORT, GPIO_XUNJI_L1_PIN)) {l1 = 1;} else {l1 = 0;}
//    if(0 < my_GPIO_readPin(GPIO_XUNJI_R1_PORT, GPIO_XUNJI_R1_PIN)) {r1 = 1;} else {r1 = 0;}
//    if(0 < my_GPIO_readPin(GPIO_XUNJI_R2_PORT, GPIO_XUNJI_R2_PIN)) {r2 = 1;} else {r2 = 0;}
//    if(0 < my_GPIO_readPin(GPIO_XUNJI_R3_PORT, GPIO_XUNJI_R3_PIN)) {r3 = 1;} else {r3 = 0;}
//    if(0 < my_GPIO_readPin(GPIO_XUNJI_R4_PORT, GPIO_XUNJI_R4_PIN)) {r4 = 1;} else {r4 = 0;}
	 if(0 < my_GPIO_readPin(GPIO_XUNJI_L4_PORT, GPIO_XUNJI_L4_PIN)) {l4 = 0;} else {l4 = 1;}
      if(0 < my_GPIO_readPin(GPIO_XUNJI_L3_PORT, GPIO_XUNJI_L3_PIN)) {l3 = 0;} else {l3 = 1;}
    if(0 < my_GPIO_readPin(GPIO_XUNJI_L2_PORT, GPIO_XUNJI_L2_PIN)) {l2 =0;} else {l2 = 1;}
    if(0 < my_GPIO_readPin(GPIO_XUNJI_L1_PORT, GPIO_XUNJI_L1_PIN)) {l1 = 0;} else {l1 = 1;}
    if(0 < my_GPIO_readPin(GPIO_XUNJI_R1_PORT, GPIO_XUNJI_R1_PIN)) {r1 = 0;} else {r1 =1;}
    if(0 < my_GPIO_readPin(GPIO_XUNJI_R2_PORT, GPIO_XUNJI_R2_PIN)) {r2 = 0;} else {r2 = 1;}
    if(0 < my_GPIO_readPin(GPIO_XUNJI_R3_PORT, GPIO_XUNJI_R3_PIN)) {r3 = 0;} else {r3 = 1;}
    if(0 < my_GPIO_readPin(GPIO_XUNJI_R4_PORT, GPIO_XUNJI_R4_PIN)) {r4 = 0;} else {r4 = 1;}

    uint8_t sensor_count = l4 + l3 + l2 + l1 + r1 + r2 + r3 + r4;
    uint8_t is_cross = 0;

    /* ===== 动态阈�?===== */
    /* 降低阈值条件：有下一个路�?�?通过路口1已超�?�?*/
    uint8_t low_threshold_active = next_cross_low_threshold &&
                                    (uwTick - cross1_time) >= 3000;

    if(low_threshold_active)
    {
        /* 降低阈值模式：2个传感器就算路口，且必须包含中间传感�?*/
        is_cross = (sensor_count >= 2) || (sensor_count >= 3);
    }
    else
    {
        /* 正常阈�?*/
         is_cross = (sensor_count >= 4) || (l2 && l1 && r2 && r1) ;
    }
    /* =================== */

    if(is_cross)
    {
        if(cross_count < 2) cross_count++;

        if(last_cross_detected == 0 && cross_count >= 1)
        {
            Cross_Num++;
            last_cross_detected = 1;

            /* 通过路口1时，记录时间并准备降低阈�?*/
            if(Cross_Num == 1 && (luxian == 2 || luxian == 3 || luxian == 4 || luxian == 5))
            {
                cross1_passed = 1;
                cross1_time = uwTick;
                next_cross_low_threshold = 1;
            }
            /* 检测到路口2后，关闭降低阈�?*/
            if(Cross_Num == 2)
            {
                next_cross_low_threshold = 0;
                cross1_passed = 0;
            }
        }
    }
    else
    {
        cross_count = 0;
        last_cross_detected = 0;
    }
}

void Wudibaolong(void)
{
    if(task_finished) return;
    Check_Crossroad();

    if(luxian == 1)
    {
        /* 只有路口编号变化时执�?*/
        if(Cross_Num != last_Cross_Num)
        {
            switch(Cross_Num)
            {
                case 0:                     
                    jb = 2;  /* 循迹模式 */
                    break;
								 case 1:
                   		jb = 2;		
                     break;								 
                case 2:
                    Set_Pwm(0, 0);
               task_finished = 1;     /* 任务完成标志 */
                jb = 0;                /* 停止所有控�?*/
                  luxian = 0;
                    break;
            }

            last_Cross_Num = Cross_Num;  /* 更新已处理的路口�?*/
        }
    }
    if(luxian == 2)
    {
        jb = 3;  /* ѭ��ģʽ */
    }
	}