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
#include "OLED.h"
#include "menu.h"
#include "moter.h"
#include "pid.h"
#include "uasrt1.h"
#include "moter.h"
#include "xunji.h"
#include "font.h"
#include "imu.h"
#include <math.h>
#include "NRF24L01_Define.h"
#include "NRF24L01.h"

#define M_PI 3.1415
#define WHEEL_CIRCUMFERENCE_CM 20.42f   /* 轮胎周长：直�?.5cm × π �?20.42cm */
#define ENCODER_PULSES_PER_REV 364      /* 轮胎转一�?64个脉�?*/
#define TRACK_JB3_BASE_PWM 8500.0f
#define TRACK_JB3_MIN_PWM 1200.0f
#define TRACK_MAX_PWM 20000.0f
#define TRACK_JB3_SOFT_START_STEP 80.0f
#define ROUTE1_END_RIGHT_ENCODER 9000
#define ROUTE1_SLOWDOWN_PWM 6000.0f
#define ROUTE1_SLOWDOWN_TIME_S 1.0f
#define ROUTE1_MIN_SLOWDOWN_PULSES 100.0f

volatile float purpose = 0;
uint8_t t = 0;
uint8_t len = 0;

 volatile int turn_active = 0;          /* 转弯控制标志 */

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

volatile uint8_t last_l2, last_l1, last_l0, last_r1, last_r2;

extern int _encoder_l_count;
extern int _encoder_r_count;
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

  volatile int jb = 0;                       /* 1=角度环PID, 2=循迹�?*/
char BLE_RxPacket[64];
volatile uint8_t BLE_RxFlag = 0;
extern float xun;
extern float last_xun;
static float track_jb3_base_pwm_now = 0.0f;
static uint32_t run_start_tick = 0;
static uint32_t run_finish_elapsed = 0;
static uint8_t run_timer_stopped = 0;
static uint8_t route1_encoder_slowdown_active = 0;

static void Route1ResetEncoderSlowdown(void)
{
    route1_encoder_slowdown_active = 0;
}

static uint8_t Route1EncoderSlowdownActive(void)
{
    float speed_cm_s;
    float lookahead_pulses;

    if (luxian != 1 || _encoder_r_count < 0) {
        return 0;
    }

    if (!route1_encoder_slowdown_active) {
        speed_cm_s = (filt_velocity_r > 0) ? (float)filt_velocity_r : 0.0f;
        lookahead_pulses = speed_cm_s * ROUTE1_SLOWDOWN_TIME_S *
                           ENCODER_PULSES_PER_REV / WHEEL_CIRCUMFERENCE_CM;
        if (lookahead_pulses < ROUTE1_MIN_SLOWDOWN_PULSES) {
            lookahead_pulses = ROUTE1_MIN_SLOWDOWN_PULSES;
        }

        if (_encoder_r_count >=
            (ROUTE1_END_RIGHT_ENCODER - (int)lookahead_pulses)) {
            route1_encoder_slowdown_active = 1;
        }
    }

    return route1_encoder_slowdown_active;
}
static uint16_t myabs(int16_t a)
{
    int16_t temp;
    if (a < 0) temp = -a;
    else temp = a;
    return temp;
}

void Process_Shape_Recognition(void);

static void Track_Jb3ResetSoftStart(void)
{
    track_jb3_base_pwm_now = 0.0f;
}

static float Track_Jb3UpdateBasePwm(void)
{
    if (track_jb3_base_pwm_now < TRACK_JB3_MIN_PWM) {
        track_jb3_base_pwm_now = TRACK_JB3_MIN_PWM;
    }
    else if (track_jb3_base_pwm_now < TRACK_JB3_BASE_PWM) {
        track_jb3_base_pwm_now += TRACK_JB3_SOFT_START_STEP;
        if (track_jb3_base_pwm_now > TRACK_JB3_BASE_PWM) {
            track_jb3_base_pwm_now = TRACK_JB3_BASE_PWM;
        }
    }

    return track_jb3_base_pwm_now;
}

static void Track_Jb3SetPwmWithSoftStart(void)
{
    float sb;
    float base_speed;
    float pwm_zuo;
    float pwm_you;

    xunji_shua_xin();
    sb = place_PID_value(4.5, xun);
    base_speed = Track_Jb3UpdateBasePwm();

    pwm_zuo = base_speed - sb;
    pwm_you = base_speed + sb;

    if (pwm_zuo <= 0) pwm_zuo = base_speed;
    if (pwm_you <= 0) pwm_you = base_speed;
    if (pwm_you > TRACK_MAX_PWM) pwm_you = TRACK_MAX_PWM;
    if (pwm_zuo > TRACK_MAX_PWM) pwm_zuo = TRACK_MAX_PWM;

    Set_Pwm((int)pwm_zuo, (int)pwm_you);
}

static void OLED_ShowTimer(uint32_t elapsed_ms)
{
    char time_text[12];
    uint32_t minutes = elapsed_ms / 60000;
    uint32_t seconds = (elapsed_ms / 1000) % 60;
    uint32_t tenths = (elapsed_ms % 1000) / 100;

    if (OLED_IsBusy()) return;

    sprintf(time_text, "%02lu:%02lu.%1lu", minutes, seconds, tenths);
    OLED_NewFrame();
    OLED_PrintASCIIString(48, 0, "TIME", &afont16x8, OLED_COLOR_NORMAL);
    OLED_PrintASCIIString(22, 24, time_text, &afont24x12, OLED_COLOR_NORMAL);
    OLED_PrintASCIIString(36, 55, "K1 BACK", &afont8x6, OLED_COLOR_NORMAL);
    OLED_ShowFramePages(0, 8);
}

static void Run_StopTimer(void)
{
    if (!run_timer_stopped) {
        run_finish_elapsed = uwTick - run_start_tick;
        run_timer_stopped = 1;
    }
}

static void Run_ShowStoppedTimerUntilBack(void)
{
    uint32_t last_refresh = uwTick - 100U;

    Menu_ResetBackRequest();
    while (1) {
        OLED_Task();

        if (uwTick - last_refresh >= 100U && !OLED_IsBusy()) {
            last_refresh = uwTick;
            OLED_ShowTimer(run_finish_elapsed);
        }

        if (Menu_BackRequested(uwTick)) {
            break;
        }

        delay_ms(1);
    }
}
/* ========== 串口0 发送函数（PA0=TX, PA1=RX, 9600bps, 上位机）========== */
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

int main(void)
{
    /* 系统初始�?*/
    board_init();
    delay_ms(500);
    OLED_Init();
    delay_ms(20);

    /* 启动指示：LED 快闪 3 �?*/
    DL_GPIO_clearPins(GPIO_GRP_0_PORT, GPIO_GRP_0_PIN_0_PIN);
    for (int i = 0; i < 3; i++) {
        DL_GPIO_setPins(GPIO_GRP_0_PORT, GPIO_GRP_0_PIN_0_PIN);
        delay_ms(100);
        DL_GPIO_clearPins(GPIO_GRP_0_PORT, GPIO_GRP_0_PIN_0_PIN);
        delay_ms(100);
    }

//    Gyro_Init();//陀螺仪
    SYSCFG_DL_SYSTICK_init();
    OLED_EnableAsync();
//    NRF24L01_Init();//无线传输
    NVIC_EnableIRQ(TIMER_A1_KONG_ZHI_INST_INT_IRQN);
    NVIC_EnableIRQ(GPIOA_INT_IRQn);
    DL_TimerA_startCounter(TIMER_A1_KONG_ZHI_INST);
    while (1) {
        uint8_t selected_route = (uint8_t)Menu_SelectRoute();
        luxian = selected_route;
        run_start_tick = uwTick;
        run_finish_elapsed = 0;
        run_timer_stopped = 0;
        _encoder_l_count = 0;
        _encoder_r_count = 0;
        Cross_Num = 0;
        last_Cross_Num = 0xFF;
        last_cross_detected = 1;
        task_finished = 0;
        jb = 0;
        Track_Jb3ResetSoftStart();
        Route1ResetEncoderSlowdown();
        Menu_ResetBackRequest();

        while (luxian) {
            OLED_Task();
            if (uwTick - oled_Tick >= 100) {
                oled_Tick = uwTick;
                OLED_ShowTimer(uwTick - run_start_tick);
            }

            if (Menu_BackRequested(uwTick)) {
                Set_Pwm(0, 0);
                Track_Jb3ResetSoftStart();
                luxian = 0;
                break;
            }

            Wudibaolong();
            if (selected_route == 1 && task_finished) {
                Run_StopTimer();
                break;
            }

            delay_ms(10);

            if (jb == 0) {
                Set_Pwm(0, 0);
                Track_Jb3ResetSoftStart();
            }
        }

        Set_Pwm(0, 0);
        Track_Jb3ResetSoftStart();
        if (selected_route == 1 && task_finished && run_timer_stopped) {
            Run_ShowStoppedTimerUntilBack();
        }
    }
	}

void UART_0_INST_IRQHandler(void)
{
    static uint8_t Rxstate = 0;
    static uint8_t pRxState = 0;
    if (DL_UART_getPendingInterrupt(UART_0_INST) == DL_UART_IIDX_RX) {
        if (!DL_UART_isRXFIFOEmpty(UART_0_INST)) {
            uint8_t RxData = DL_UART_receiveData(UART_0_INST);
            if (Rxstate == 0) {
                if (RxData == '[' && BLE_RxFlag == 0) { Rxstate = 1; pRxState = 0; }
            }
            else if (Rxstate == 1) {
                if (RxData == ']') { Rxstate = 0; BLE_RxPacket[pRxState] = '\0'; BLE_RxFlag = 1; }
                else { BLE_RxPacket[pRxState] = RxData; pRxState++; }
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

/* SysTick 定时器中断服务函�?*/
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

/* �?0ms执行一次PID控制 */
void TIMG0_IRQHandler(void)
{
    if (jb == 1) {
        /* 角度�?PID 航向锁定 */
        float pid_out = angle_PID_value(purpose, Gyro_GetAngleDeg());
        int pwm_val = (int)pid_out;
        if (pwm_val > 15000) pwm_val = 15000;
        if (pwm_val < -15000) pwm_val = -15000;
        if (pid_out == 0) {
            Set_Pwm(0, 0);
            is_turning = 0;
            jb = 2;  /* 转到位，恢复循迹 */
            Track_Jb3ResetSoftStart();
        }
        else {
            if (pwm_val > 0 && pwm_val < 3000) pwm_val = 3000;
            if (pwm_val < 0 && pwm_val > -3000) pwm_val = -3000;
            Set_Pwm(pwm_val, -pwm_val);
        }
    }
    else if (jb == 2) {
        Track_Jb3ResetSoftStart();
        xunji_shua_xin();
        float sb = place_PID_value(4.5, xun);
        float base_speed = Route1EncoderSlowdownActive() ?
                           ROUTE1_SLOWDOWN_PWM : 12000.0f;
        float pwm_zuo = base_speed - sb;
        float pwm_you = base_speed + sb;
        if (pwm_zuo <= 0) pwm_zuo = base_speed;
        if (pwm_you <= 0) pwm_you = base_speed;
        if (pwm_you > 20000) pwm_you = 20000;
        if (pwm_zuo > 20000) pwm_zuo = 20000;
        Set_Pwm(pwm_zuo, pwm_you);
		}
			 else if (jb == 3) {
        Track_Jb3SetPwmWithSoftStart();
    }
}
