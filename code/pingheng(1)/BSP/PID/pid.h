#ifndef __PID_H
#define __PID_H

/* PID 结构体（通用�?*/
typedef struct {
    float Kp, Ki, Kd;      /* PID 系数 */
    float err_sun;         /* 误差累积 */
    float last_error;      /* 上次误差（用于微分） */
    float max_err_sun;     /* 积分限幅（抗饱和�?*/
    float max_output;      /* 输出限幅 */
} PID_Controller;

float I_xianfu(float max, float now);
float velocity_PID_value_l(float measure, float calcu);  /* 增量式，速度环左 */
float velocity_PID_value_r(float measure, float calcu);  /* 增量式，速度环右 */
float place_PID_value(float measure, float calcu);       /* 循迹用的位置�?*/
float angle_PID_value(float measure, float calcu);       /* 角度�?PID */

void PID_Init(PID_Controller *pid, float Kp, float Ki, float Kd, float max_i, float max_out);
float PID_Compute(PID_Controller *pid, float target, float actual);
float PID_Compute_2(PID_Controller *pid, float target, float actual);

extern float balance_Kp, balance_Ki, balance_Kd;

/* 小球平衡 PID：输入小球相对轨道中心的位置(cm)，输出带正负号的速度控制�?*/
float balance_PID_value(float target_cm, float ball_position_cm);
float balance_PD_speed_value(float target_cm, float ball_position_cm, float ball_velocity_cm);
float balance_PD_position_value(float error_cm, float ball_velocity_cm);
void balance_PID_reset(void);
#endif
