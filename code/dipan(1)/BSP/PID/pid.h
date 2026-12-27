#ifndef __PID_H
#define __PID_H

/* PID 结构体（通用） */
typedef struct {
    float Kp, Ki, Kd;      /* PID 系数 */
    float err_sun;         /* 误差累积 */
    float last_error;      /* 上次误差（用于微分） */
    float max_err_sun;     /* 积分限幅（抗饱和） */
    float max_output;      /* 输出限幅 */
} PID_Controller;

float I_xianfu(float max, float now);
float velocity_PID_value_l(float measure, float calcu);  /* 增量式，速度环左 */
float velocity_PID_value_r(float measure, float calcu);  /* 增量式，速度环右 */
float place_PID_value(float measure, float calcu);       /* 循迹用的位置式 */
float angle_PID_value(float measure, float calcu);       /* 角度环 PID */

void PID_Init(PID_Controller *pid, float Kp, float Ki, float Kd, float max_i, float max_out);
float PID_Compute(PID_Controller *pid, float target, float actual);
float PID_Compute_2(PID_Controller *pid, float target, float actual);
#endif
