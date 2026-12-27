#include "pid.h"
#include "board.h"
extern float Kp, Ki, Kd;           /* 直接使用外部系数 */

float err = 0;                     /* 此次误差 */
float last_err = 0;                /* 上次误差 */
float err_sum = 0;                 /* 积分累计 */
float err_difference = 0;          /* 微分的差�?*/
float filtered_velocity_l = 0;
float filtered_velocity_r = 0;
float velocity_alpha = 0.3f;       /* 速度滤波系数 */

/* ==================== 速度环，左轮 ==================== */
float VKp_l = 200.0f, VKi_l = 30.0f, VKd_l = 0;      /* 速度环系�?*/
float velocity_sum_l = 0;          /* 速度的累�?*/
float last_velocity_err_l = 0;     /* 上一次的速度误差 */
float velocity_err_l = 0;          /* 速度误差 */
float velocity__difference_l = 0;

/* 速度�?PID（增量式，左轮） */
float velocity_PID_value_l(float measure, float calcu)
{
    if (fabs(calcu) < 2.0f) {
        velocity_sum_l = 0;        /* 速度太低，清积分 */
    }
    filtered_velocity_l = velocity_alpha * calcu + (1 - velocity_alpha) * filtered_velocity_l;
    velocity_err_l = measure - filtered_velocity_l;       /* 目标�?- 实际�?*/
    velocity_sum_l += velocity_err_l;                     /* 速度的累�?*/
    velocity__difference_l = velocity_err_l - last_velocity_err_l;

    velocity_sum_l = I_xianfu(3000, velocity_sum_l);      /* 积分限幅 */

    last_velocity_err_l = velocity_err_l;                 /* 此次速度记录�?上次速度" */

    return VKp_l * velocity_err_l + VKi_l * velocity_sum_l + VKd_l * velocity__difference_l;
}


/* ==================== 速度环，右轮 ==================== */
float VKp_r = 200.0f, VKi_r = 30.0f, VKd_r = 0;      /* 速度环系�?*/
float velocity_sum_r = 0;          /* 速度的累�?*/
float last_velocity_err_r = 0;     /* 上一次的速度误差 */
float velocity_err_r = 0;          /* 速度误差 */
float velocity__difference_r = 0;

/* 速度�?PID（增量式，右轮） */
float velocity_PID_value_r(float measure, float calcu)
{
    if (fabs(calcu) < 2.0f) {
        velocity_sum_r = 0;        /* 速度太低，清积分 */
    }
    filtered_velocity_r = velocity_alpha * calcu + (1 - velocity_alpha) * filtered_velocity_r;
    velocity_err_r = measure - filtered_velocity_r;       /* 目标�?- 实际�?*/
    velocity_sum_r += velocity_err_r;                     /* 速度的累�?*/
    velocity__difference_r = velocity_err_r - last_velocity_err_r;

    velocity_sum_r = I_xianfu(3000, velocity_sum_r);      /* 积分限幅 */

    last_velocity_err_r = velocity_err_r;                 /* 此次速度记录�?上次速度" */

    return VKp_r * velocity_err_r + VKi_r * velocity_sum_r + VKd_r * velocity__difference_r;
}


/* ==================== 循迹（位置式�?=================== */
float place_Kp = 1200.0f, place_Ki = 5.0f, place_Kd = 1000.0f;
float place_err = 0;
float place_last_err = 0;
float place_err_sum = 0;
float place_err_difference = 0;

#define PLACE_MAX_OUTPUT   7000
#define PLACE_INTEGRAL_LIMIT 30

static uint32_t exit_turn_time = 0;
static uint8_t just_exit_turn = 0;

extern uint32_t uwTick;
extern float xun;

/* 循迹 PID 计算函数 */
float place_PID_value(float measure, float calcu)
{
    place_err = measure - calcu;

    if (fabs(place_err) < 0.15f) {
        place_err_sum = 0;
        place_last_err = 0;
        return 0;
    }

    /* 基于误差分段优化参数 */
    float Kp_active = place_Kp;
    float Kd_active = place_Kd;

    if (fabs(place_err) > 1.5f) {
        /* 大偏差：快速回�?*/
        Kp_active = place_Kp * 2.0f;
        Kd_active = place_Kd * 6.0f;
    }
    else if (fabs(place_err) > 0.8f) {
        /* 中偏�?*/
        Kp_active = place_Kp * 1.0f;
        Kd_active = place_Kd * 4.0f;
    }
    else if (fabs(place_err) > 0.3f) {
        /* 弯道/圆滑区域，降�?Kp 防止震荡 */
        Kp_active = place_Kp * 0.8f;
        Kd_active = place_Kd * 3.0f;
    }
    else {
        /* 小误差，更小 Kp 防抖�?*/
        Kp_active = place_Kp * 0.3f;
        Kd_active = place_Kd * 2.5f;
    }

    /* 积分只在中等偏差区域累积 */
    if (fabs(place_err) < 3.0f && fabs(place_err) > 0.2f) {
        place_err_sum += place_err;
    } else if (fabs(place_err) <= 0.2f) {
        place_err_sum *= 0.99f;
    } else {
        place_err_sum = 0;
    }

    if (place_err_sum > PLACE_INTEGRAL_LIMIT)
        place_err_sum = PLACE_INTEGRAL_LIMIT;
    if (place_err_sum < -PLACE_INTEGRAL_LIMIT)
        place_err_sum = -PLACE_INTEGRAL_LIMIT;

    place_err_difference = place_err - place_last_err;
    place_last_err = place_err;

    float output = Kp_active * place_err +
                   place_Ki * place_err_sum +
                   Kd_active * place_err_difference;

    /* 输出限幅，弯道适当放宽 */
    if (fabs(place_err) < 0.5f) {
        if (output > 2000) output = 2000;
        if (output < -2000) output = -2000;
    }
    else if (fabs(place_err) < 1.5f) {
        if (output > 4000) output = 4000;
        if (output < -4000) output = -4000;
    }

    if (output > PLACE_MAX_OUTPUT) output = PLACE_MAX_OUTPUT;
    if (output < -PLACE_MAX_OUTPUT) output = -PLACE_MAX_OUTPUT;

    return output;
}


/* ==================== 角度�?==================== */
float angle_Kp = 400.0f, angle_Ki = 0, angle_Kd = 50.0f;
float angle_err;
float angle_last_err = 0;
float angle_err_sum = 0;
float angle_err_difference;
float angle_err_filtered = 0;       /* 滤波后误�?*/
float angle_last_err_filtered = 0;

/* 滤波系数 */
#define ANGLE_FILTER_ALPHA 1.0f    /* 1.0=关滤�?*/

/* 角度的限幅�?*/
#define ANGLE_INTEGRAL_LIMIT   300.0f
#define ANGLE_OUTPUT_LIMIT    15000.0f
#define ANGLE_DEADZONE         2.0f
#define ANGLE_INTEGRAL_SEP     30.0f

/* 角度 PID（带滤波、变速积分、积分分离、输出限幅） */
float angle_PID_value(float measure, float calcu)
{
    /* 计算原始误差（选择最短路径） */
    float raw_err = measure - calcu;
    if (raw_err > 180.0f) raw_err -= 360.0f;
    if (raw_err < -180.0f) raw_err += 360.0f;

    /* 一阶低通滤�?*/
    angle_err_filtered = ANGLE_FILTER_ALPHA * raw_err +
                         (1 - ANGLE_FILTER_ALPHA) * angle_err_filtered;
    angle_err = angle_err_filtered;

    /* 误差很小时直接停止输�?*/
    if (fabs(angle_err) < ANGLE_DEADZONE) {
        angle_err_sum = 0;
        angle_last_err = angle_err;
        return 0;
    }

    /* 积分分离：误差大时不积分，避免饱�?*/
    if (fabs(angle_err) < ANGLE_INTEGRAL_SEP) {
        angle_err_sum += angle_err;
        /* 积分限幅 */
        if (angle_err_sum > ANGLE_INTEGRAL_LIMIT)
            angle_err_sum = ANGLE_INTEGRAL_LIMIT;
        if (angle_err_sum < -ANGLE_INTEGRAL_LIMIT)
            angle_err_sum = -ANGLE_INTEGRAL_LIMIT;
    } else {
        angle_err_sum = 0;
    }

    /* 微分（使用滤波后误差�?*/
    angle_err_difference = angle_err - angle_last_err;
    angle_last_err = angle_err;

    /* PID 计算 */
    float output = angle_Kp * angle_err +
                   angle_Ki * angle_err_sum +
                   angle_Kd * angle_err_difference;

    /* 输出限幅 */
    if (output > ANGLE_OUTPUT_LIMIT) output = ANGLE_OUTPUT_LIMIT;
    if (output < -ANGLE_OUTPUT_LIMIT) output = -ANGLE_OUTPUT_LIMIT;

    return output;
}

/* 转角完成后，重置角度 PID 状�?*/
void angle_PID_reset(void)
{
    angle_err_sum = 0;
    angle_last_err = 0;
    angle_err = 0;
    angle_err_difference = 0;
}

/* I 限幅函数 */
/* ==================== С��ƽ����ƣ�λ��ʽ PD + ǰ�� ====================
 * K230 ��������ʵʱ��ֵ��С������������ error(cm)��С���ٶ� velocity(cm/s)��
 * �ⲿ������ֻ���� ZDT ����Ŀ��λ�ã���д�����ٶȻ�����ʹ�û��֡�
 *
 * ���Ĺ�ʽ��
 * target_position = Kp * error + Kd * (-velocity) + Kg
 *
 * Kd �����ȡ���ٶȣ��ٶ�Ϊ��ʱ��ʾС�������˶���Ŀ��λ��Ҫ��ǰ����ɲ����
 * ����Ŀ��λ�ñ����޷�������ֵ���ó��� BALANCE_OUTPUT_LIMIT��
 */
float balance_Kp = 46.0f;            /* λ�ñ�����cm -> ZDT Ŀ��λ�ã�ƫ���ʱ���������� */
float balance_Ki = 0.0f;             /* ���û��֣�����ƽ���Ͻ�ʹ�� I */
float balance_Kd = 50.0f;            /* �ٶ����᣺cm/s -> ZDT Ŀ��λ�� */
float balance_Kg = 600.0f;           /* ����/�ṹǰ��������������׼�߶ȣ����⸺���ֱ�Ӽе� 0 */
float balance_err = 0.0f;
float balance_last_err = 0.0f;
float balance_err_sum = 0.0f;
float balance_err_difference = 0.0f;

#define BALANCE_OUTPUT_LIMIT       1200.0f /* ZDT ����Ŀ��λ���޷���������е���� */

float balance_PD_position_value(float error_cm, float ball_velocity_cm)
{
    float output;

    balance_err = error_cm;
    if (balance_err > 12.5f) balance_err = 12.5f;
    if (balance_err < -12.5f) balance_err = -12.5f;

    /* ����Ĺ̶�λ��ʽ PD + ǰ������ֹ���֣�������̬�ֶΡ�
     * �ٶ���ʹ�� +Kd*velocity������ K230 �ٶȶ��壨λ�ü�С���ٶ�Ϊ������
     */
    output = balance_Kp * balance_err +
             balance_Kd * ball_velocity_cm +
             balance_Kg;

    return I_xianfu(BALANCE_OUTPUT_LIMIT, output);
}

/* �ɽӿڱ���������������ã���ǰ jb=3 ʹ�� balance_PD_position_value�� */
float balance_PD_speed_value(float target_cm, float ball_position_cm, float ball_velocity_cm)
{
    return balance_PD_position_value(target_cm - ball_position_cm, ball_velocity_cm);
}

float balance_PID_value(float target_cm, float ball_position_cm)
{
    return balance_PD_position_value(target_cm - ball_position_cm, 0.0f);
}

void balance_PID_reset(void)
{
    balance_err = 0.0f;
    balance_last_err = 0.0f;
    balance_err_sum = 0.0f;
    balance_err_difference = 0.0f;
}
float I_xianfu(float max, float now)
{
    if (now > max)  now =  max;
    if (now < -max) now = -max;
    return now;
}
