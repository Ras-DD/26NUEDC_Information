/*
 * Copyright (c) 2021, Texas Instruments Incorporated
 * All rights reserved.
 *
 * Redistribution and use in source and binary forms, with or without
 * modification, are permitted provided that the following conditions
 * are met:
 *
 * *  Redistributions of source code must retain the above copyright
 *    notice, this list of conditions and the following disclaimer.
 *
 * *  Redistributions in binary form must reproduce the above copyright
 *    notice, this list of conditions and the following disclaimer in the
 *    documentation and/or other materials provided with the distribution.
 *
 * *  Neither the name of Texas Instruments Incorporated nor the names of
 *    its contributors may be used to endorse or promote products derived
 *    from this software without specific prior written permission.
 *
 * THIS SOFTWARE IS PROVIDED BY THE COPYRIGHT HOLDERS AND CONTRIBUTORS "AS IS"
 * AND ANY EXPRESS OR IMPLIED WARRANTIES, INCLUDING, BUT NOT LIMITED TO,
 * THE IMPLIED WARRANTIES OF MERCHANTABILITY AND FITNESS FOR A PARTICULAR
 * PURPOSE ARE DISCLAIMED. IN NO EVENT SHALL THE COPYRIGHT OWNER OR
 * CONTRIBUTORS BE LIABLE FOR ANY DIRECT, INDIRECT, INCIDENTAL, SPECIAL,
 * EXEMPLARY, OR CONSEQUENTIAL DAMAGES (INCLUDING, BUT NOT LIMITED TO,
 * PROCUREMENT OF SUBSTITUTE GOODS OR SERVICES; LOSS OF USE, DATA, OR PROFITS;
 * OR BUSINESS INTERRUPTION) HOWEVER CAUSED AND ON ANY THEORY OF LIABILITY,
 * WHETHER IN CONTRACT, STRICT LIABILITY, OR TORT (INCLUDING NEGLIGENCE OR
 * OTHERWISE) ARISING IN ANY WAY OUT OF THE USE OF THIS SOFTWARE,
 * EVEN IF ADVISED OF THE POSSIBILITY OF SUCH DAMAGE.
 */
#include "board.h"
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include "OLED.h"
#include "key.h"
#include "menu.h"
#include "moter.h"
#include "pid.h"
#include "uasrt1.h"
#include "moter.h"
#include "xunji.h"
#include "font.h"
#include <math.h>
#include "zdt_motor.h"
int menu;

#define M_PI 3.1415
#define WHEEL_CIRCUMFERENCE_CM 20.42f   /* 杞儙鍛ㄩ暱锛氱洿寰?.5cm 脳 蟺 鈮?20.42cm */
#define ENCODER_PULSES_PER_REV 364      /* 杞儙杞竴鍦?64涓剦鍐?*/
#define K230_LINE_BUF_SIZE 16
#define BALL_VELOCITY_HISTORY_SIZE 3
#define BALANCE_TARGET_CM 0.0f
#define BALANCE_MOTOR_DIR -1
#define BALANCE_SPEED_RPM_LIMIT 12
#define BALANCE_SPEED_ACC 0
#define BALL_VELOCITY_FILTER 1.0f

volatile float purpose = 0;
uint8_t t = 0;
uint8_t len = 0;

 volatile int turn_active = 0;          /* 杞集鎺у埗鏍囧織 */

__IO uint32_t uwTick = 0;
__IO uint32_t oled_Tick = 0;
__IO uint32_t speed_Tick = 0;
__IO uint32_t kongzhi_Tick = 0;
__IO uint32_t time_Tick = 0;

uint8_t USART_RX_BUF[USART_REC_LEN];
volatile uint16_t USART_RX_STA = 0;
volatile uint16_t USART_RX_LEN = 0;
#define RX_BUF_SIZE  32
volatile char rx_buf[RX_BUF_SIZE] = {0};
volatile uint8_t rx_complete = 0;
volatile uint8_t rx_index = 0;

volatile uint8_t oled_update_flag = 0;
volatile uint8_t sensor_data_valid = 0;
volatile float ball_position_cm = 0.0f;
volatile float ball_velocity_cm = 0.0f;
volatile float ball_position_history[BALL_VELOCITY_HISTORY_SIZE] = {0};
volatile uint8_t ball_position_history_index = 0;
volatile uint8_t ball_position_history_count = 0;
volatile uint8_t ball_velocity_valid = 0;
volatile uint8_t ball_position_valid = 0;
volatile char k230_line_buf[K230_LINE_BUF_SIZE] = {0};
volatile uint8_t k230_line_index = 0;
volatile uint8_t k230_line_ready = 0;
volatile int32_t balance_zdt_target = 0;
volatile int16_t balance_zdt_speed_cmd = 0;
volatile uint8_t balance_zdt_send_flag = 0;
volatile uint32_t balance_last_pid_tick = 0;

volatile uint8_t last_l2, last_l1, last_l0, last_r1, last_r2;

extern int _encoder_l_count;
extern int _encoder_r_count;
extern uint32_t key_Tick;
extern unsigned char Cross_Num;
extern unsigned char State;
extern unsigned char angle;
extern unsigned char last_cross_detected;
extern unsigned char luxian;
extern unsigned char last_Cross_Num;
extern volatile uint8_t task_finished;
extern volatile int is_turning;
extern volatile uint8_t last_turn_direction;
int filt_velocity_r = 0;
int last_filt_velocitya_r = 0;

int filt_velocity_l = 0;
int last_filt_velocitya_l = 0;

float Kp=0, Ki=0, Kd=0;

  volatile int jb = 0;                       /* 1=瑙掑害鐜疨ID, 2=寰抗鐜?*/
char BLE_RxPacket[64];
volatile uint8_t BLE_RxFlag = 0;
extern float xun;
extern float last_xun;
static uint16_t myabs(int16_t a)
{
    int16_t temp;
    if (a < 0) temp = -a;
    else temp = a;
    return temp;
}

void Process_Shape_Recognition(void);
void K230_ProcessBallPosition(void);
void Key_Mode_Task(void);
void Balance_ZDT_Task(void);

/* ========== OLED 璁℃椂鏄剧ず ========== */
void OLED_ShowTimer(void)
{
    char buf[16];
    uint32_t sec = uwTick / 1000;
    uint32_t centisecond = (uwTick % 1000) / 10;

    if (OLED_IsBusy()) return;

    sprintf(buf, "%lu.%02lu s", sec, centisecond);
    OLED_NewFrame();
    OLED_PrintASCIIString(0, 0, buf, &afont24x12, OLED_COLOR_NORMAL);
    OLED_ShowFramePages(0, 3);
}

/* ========== 涓插彛0 鍙戦�佸嚱鏁帮紙PA0=TX, PA1=RX, 9600bps, 涓婁綅鏈猴級========== */
void uart1_send_char(char ch)
{
    uint32_t timeout = 100000;
    while (DL_UART_isBusy(UART_1_INST) == true) {
        if (--timeout == 0) break;
    }
    DL_UART_Main_transmitData(UART_1_INST, ch);
}

void uart1_send_str(char *str)
{
    while (*str != 0 && str != 0) {
        uart1_send_char(*str++);
    }
}

void uart1_send_float(float num)
{
    int16_t integer;
    uint16_t fractional;
    if (num < 0) { uart1_send_char('-'); num = -num; }
    integer = (int16_t)num;
    fractional = (uint16_t)((num - integer) * 100 + 0.5f);
    if (integer >= 100) uart1_send_char('0' + integer / 100);
    if (integer >= 10)  uart1_send_char('0' + (integer % 100) / 10);
    uart1_send_char('0' + integer % 10);
    uart1_send_char('.');
    uart1_send_char('0' + fractional / 10);
    uart1_send_char('0' + fractional % 10);
}
/* ================================================================ */

static int16_t Balance_ClampSpeedCmd(int32_t speed_cmd)
{
    if (speed_cmd > BALANCE_SPEED_RPM_LIMIT) return BALANCE_SPEED_RPM_LIMIT;
    if (speed_cmd < -BALANCE_SPEED_RPM_LIMIT) return -BALANCE_SPEED_RPM_LIMIT;
    return (int16_t)speed_cmd;
}

static uint8_t Balance_DirFromSpeedCmd(int16_t speed_cmd)
{
    return (speed_cmd >= 0) ? 0 : 1;
}

static void Balance_ResetSpeedLoop(void)
{
    uint8_t i;
    for (i = 0; i < BALL_VELOCITY_HISTORY_SIZE; i++) {
        ball_position_history[i] = 0.0f;
    }
    ball_position_history_index = 0;
    ball_position_history_count = 0;
    ball_velocity_cm = 0.0f;
    ball_velocity_valid = 0;
}

static void Balance_UpdateSpeedLoop(float current_position_cm)
{
    float old_position = ball_position_history[ball_position_history_index];

    ball_position_history[ball_position_history_index] = current_position_cm;
    ball_position_history_index++;
    if (ball_position_history_index >= BALL_VELOCITY_HISTORY_SIZE) {
        ball_position_history_index = 0;
    }

    if (ball_position_history_count < BALL_VELOCITY_HISTORY_SIZE) {
        ball_position_history_count++;
        ball_velocity_cm = 0.0f;
        ball_velocity_valid = 0;
        return;
    }

    /* 速度环：当前帧与 3 帧前的位置差，正负表示小球运动方向。 */
    ball_velocity_cm = BALL_VELOCITY_FILTER * (current_position_cm - old_position) +
                       (1.0f - BALL_VELOCITY_FILTER) * ball_velocity_cm;
    ball_velocity_valid = 1;
}

static uint8_t K230_ParseFloatLine(char *line, float *value)
{
    char *endptr;
    float parsed;

    if (line == 0 || value == 0 || line[0] == '\0') return 0;
    parsed = strtof(line, &endptr);
    if (endptr == line) return 0;

    *value = parsed;
    return 1;
}

void K230_ProcessBallPosition(void)
{
    char line[K230_LINE_BUF_SIZE];
    float parsed_position;

    if (!k230_line_ready) return;

    __disable_irq();
    memcpy(line, (const char *)k230_line_buf, K230_LINE_BUF_SIZE);
    k230_line_ready = 0;
    __enable_irq();

    if (K230_ParseFloatLine(line, &parsed_position)) {
        Balance_UpdateSpeedLoop(parsed_position);
        ball_position_cm = parsed_position;
        ball_position_valid = 1;
    }
}

void Key_Mode_Task(void)
{
    static int last_mode = -1;
    uint8_t key = Get_Key_Value();

    if (key == 1) {
        jb = 2;
    } else if (key == 2) {
        jb = 3;
    } else if (key == 3) {
        jb = 0;
    }

    if (last_mode != jb) {
        if (jb == 3) {
            balance_PID_reset();
            Balance_ResetSpeedLoop();
            balance_zdt_speed_cmd = 0;
            balance_zdt_send_flag = 1;
        } else if (last_mode == 3) {
            balance_PID_reset();
            Balance_ResetSpeedLoop();
            balance_zdt_speed_cmd = 0;
            balance_zdt_send_flag = 1;
        }
        last_mode = jb;
    }
}

void Balance_ZDT_Task(void)
{
    int16_t speed_cmd;

    if (!balance_zdt_send_flag) return;

    __disable_irq();
    speed_cmd = balance_zdt_speed_cmd;
    balance_zdt_send_flag = 0;
    __enable_irq();

    speed_cmd = Balance_ClampSpeedCmd(speed_cmd);
    balance_zdt_speed_cmd = speed_cmd;

    if (speed_cmd == 0) {
        ZDT_Motor_Stop(ZDT_DEFAULT_ADDR);
    } else {
        uint16_t rpm = (speed_cmd > 0) ? (uint16_t)speed_cmd : (uint16_t)(-speed_cmd);
        ZDT_Motor_SetSpeed(ZDT_DEFAULT_ADDR, Balance_DirFromSpeedCmd(speed_cmd), rpm, BALANCE_SPEED_ACC);
    }
}
int main(void)
{
    /* 绯荤粺鍒濆鍖?*/
    board_init();
    delay_ms(500);
    OLED_Init();
    delay_ms(20);
//DL_GPIO_setPins(GPIO_GRP_0_PORT, GPIO_GRP_0_PIN_0_PIN);
    /* 鍚姩鎸囩ず锛歀ED 蹇棯 3 娆?*/
    DL_GPIO_clearPins(GPIO_GRP_0_PORT, GPIO_GRP_0_PIN_0_PIN);
    for (int i = 0; i < 3; i++) {
        DL_GPIO_setPins(GPIO_GRP_0_PORT, GPIO_GRP_0_PIN_0_PIN);
        delay_ms(100);
        DL_GPIO_clearPins(GPIO_GRP_0_PORT, GPIO_GRP_0_PIN_0_PIN);
        delay_ms(100);
    }
    SYSCFG_DL_SYSTICK_init();
    OLED_EnableAsync();
    NVIC_EnableIRQ(TIMER_A1_KONG_ZHI_INST_INT_IRQN);
    NVIC_EnableIRQ(GPIOA_INT_IRQn);
    DL_TimerA_startCounter(TIMER_A1_KONG_ZHI_INST);
    luxian = 0;
    _encoder_l_count = 0;
    _encoder_r_count = 0;
jb = 3;
    while (1) {
        OLED_Task();
        K230_ProcessBallPosition();
        Balance_ZDT_Task();
        Key_Mode_Task();

        if (jb == 3 && uwTick - oled_Tick >= 100) {
            oled_Tick = uwTick;
            OLED_ShowBalance(ball_position_cm, ball_position_valid, balance_zdt_target);
        }
    }
}
void UART_0_INST_IRQHandler(void)
{
    if (DL_UART_getPendingInterrupt(UART_0_INST) == DL_UART_IIDX_RX) {
        while (!DL_UART_isRXFIFOEmpty(UART_0_INST)) {
            uint8_t RxData = DL_UART_receiveData(UART_0_INST);

            if (RxData == '\n' || RxData == '\r') {
                if (k230_line_index > 0 && k230_line_ready == 0) {
                    k230_line_buf[k230_line_index] = '\0';
                    k230_line_ready = 1;
                }
                k230_line_index = 0;
            } else if (k230_line_ready == 0 && k230_line_index < K230_LINE_BUF_SIZE - 1) {
                k230_line_buf[k230_line_index++] = (char)RxData;
            }
        }
    }
}

void Process_Shape_Recognition(void)
{
    if (rx_complete) {
        rx_complete = 0;
        if (strcmp(BLE_RxPacket, "circle") == 0)          luxian = 2;
        else if (strcmp(BLE_RxPacket, "triangle") == 0)   luxian = 3;
        else if (strcmp(BLE_RxPacket, "rectangle") == 0)  luxian = 4;
        else if (strcmp(BLE_RxPacket, "pentagon") == 0)   luxian = 5;
        else luxian = 1;
        memset(BLE_RxPacket, 0, RX_BUF_SIZE);
        rx_index = 0;
    }
}

/* SysTick 瀹氭椂鍣ㄤ腑鏂湇鍔″嚱鏁?*/
void SysTick_Handler(void)
{
    float a = 0.3;
    static int last_encoder_l = 0, last_encoder_r = 0;
    static uint32_t last_speed_calc_time = 0;
    uwTick++;
    if (uwTick - last_speed_calc_time >= 10) {
        uint32_t interval_ms = uwTick - last_speed_calc_time;
        int delta_l = _encoder_l_count - last_encoder_l;
        int delta_r = _encoder_r_count - last_encoder_r;
        last_encoder_l = _encoder_l_count;
        last_encoder_r = _encoder_r_count;
        last_speed_calc_time = uwTick;
        float speed_l_cm_s = (delta_l * WHEEL_CIRCUMFERENCE_CM * 1000.0f) / (ENCODER_PULSES_PER_REV * interval_ms);
        float speed_r_cm_s = (delta_r * WHEEL_CIRCUMFERENCE_CM * 1000.0f) / (ENCODER_PULSES_PER_REV * interval_ms);
        filt_velocity_l = a * speed_l_cm_s + (1 - a) * last_filt_velocitya_l;
        last_filt_velocitya_l = filt_velocity_l;
        filt_velocity_r = a * speed_r_cm_s + (1 - a) * last_filt_velocitya_r;
        last_filt_velocitya_r = filt_velocity_r;
    }
}

/* 姣?0ms鎵ц涓�娆ID鎺у埗 */
void TIMG0_IRQHandler(void)
{
    if (jb == 1) {
        /* 瑙掑害鐜?PID 鑸悜閿佸畾 */
//        float pid_out = angle_PID_value(purpose, Gyro_GetAngleDeg());
//        int pwm_val = (int)pid_out;
//        if (pwm_val > 15000) pwm_val = 15000;
//        if (pwm_val < -15000) pwm_val = -15000;
//        if (pid_out == 0) {
//            Set_Pwm(0, 0);
//            is_turning = 0;
//            jb = 2;  /* 杞埌浣嶏紝鎭㈠寰抗 */
//        }
//        else {
//            if (pwm_val > 0 && pwm_val < 3000) pwm_val = 3000;
//            if (pwm_val < 0 && pwm_val > -3000) pwm_val = -3000;
//            Set_Pwm(pwm_val, -pwm_val);
//        }
    }
    else if (jb == 2) {
        xunji_shua_xin();
        float sb = place_PID_value(4.5, xun);
        float base_speed = 12000;
        float pwm_zuo = base_speed - sb;
        float pwm_you = base_speed + sb;
        if (pwm_zuo <= 0) pwm_zuo = 8500;
        if (pwm_you <= 0) pwm_you = 8500;
        if (pwm_you > 20000) pwm_you = 20000;
        if (pwm_zuo > 20000) pwm_zuo = 20000;
        Set_Pwm(pwm_zuo, pwm_you);
    }
    else if (jb == 3) {
        if (ball_position_valid && uwTick - balance_last_pid_tick >= 20) {
            float pos = ball_position_cm;
            float vel = ball_velocity_valid ? ball_velocity_cm : 0.0f;
            float speed_output;
            int16_t speed_cmd;

            balance_last_pid_tick = uwTick;

            /*
             * 动态位置环 + 速度环：
             * 位置误差负责把小球带向目标点，速度反馈负责提前收力。
             * 这里只做算法输出和最大速度保护，不再写固定区间、固定 RPM 或强制拦截。
             */
            speed_output = balance_PD_speed_value(BALANCE_TARGET_CM, pos, vel) * BALANCE_MOTOR_DIR;
            speed_cmd = Balance_ClampSpeedCmd((int32_t)speed_output);
            balance_zdt_speed_cmd = speed_cmd;
            balance_zdt_send_flag = 1;
        }
    }
}