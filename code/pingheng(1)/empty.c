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
#define K230_LINE_BUF_SIZE 32
#define BALL_VELOCITY_HISTORY_SIZE 1
#define BALANCE_TASK_1_CENTER 1
#define BALANCE_TASK_2_SWING  2
#define BALANCE_TASK_3_HOLD_CURRENT 3
#define BALANCE_TASK_ID BALANCE_TASK_1_CENTER
#if (BALANCE_TASK_ID != BALANCE_TASK_1_CENTER) && (BALANCE_TASK_ID != BALANCE_TASK_2_SWING) && (BALANCE_TASK_ID != BALANCE_TASK_3_HOLD_CURRENT)
#error "BALANCE_TASK_ID must be BALANCE_TASK_1_CENTER, BALANCE_TASK_2_SWING, or BALANCE_TASK_3_HOLD_CURRENT"
#endif
#define BALANCE_TARGET_CM 0.0f
#define BALANCE_TASK_PLUS_CM 5.0f
#define BALANCE_TASK_MINUS_CM -5.6f
#define BALANCE_TASK_REACH_ERR_CM 0.8f
#define BALANCE_TASK_STABLE_ERR_CM 0.8f
#define BALANCE_TASK_STABLE_VEL_CM_S 3.0f
#define BALANCE_TASK_STABLE_MS 300
#define BALANCE_TASK2_PLUS_KP 125.0f
#define BALANCE_TASK2_MINUS_KP 46.0f
#define BALANCE_TASK2_KD 50.0f
#define BALANCE_TASK2_KG 600.0f
#define BALANCE_TASK2_MINUS_BIAS 150.0f
#define BALANCE_TASK2_MINUS_BIAS_CANCEL_ERR_CM 0.15f
#define BALANCE_TASK2_ERR_LIMIT 12.5f
#define BALANCE_TASK2_OUT_LIMIT 1200.0f
#define BALANCE_TASK3_TARGET_FF_GAIN 20.0f
#define BALANCE_TASK2_STATE_CENTER 0
#define BALANCE_TASK2_STATE_GO_PLUS 1
#define BALANCE_TASK2_STATE_GO_MINUS 2
#define BALANCE_TASK2_STATE_HOLD_MINUS 3
#define BALANCE_ZDT_UP_DIR 1      /* 逻辑上升量转为 ZDT 实际方向：1 为上升，-1 为下降 */
#define BALANCE_POS_MIN 0      /* 上电清零后，0 为最低点，禁止继续下降 */
#define BALANCE_POS_MAX 1200   /* 机械最大上升位置，按实测机械限位调整 */
#define BALANCE_POS_RPM 600
#define BALANCE_POS_ACC 200
#define BALANCE_POS_SEND_DEADBAND 3  /* 目标变化超过该步数才重新发位置命令，避免驱动器规划被反复刷新 */
#define BALANCE_POS_RESEND_MS 200    /* 目标不变时的低频保活发送周期 */
#define BALANCE_ZDT_FIXED_TEST 0    /* 0=正式运行 K230+位置式PD；1=进入 jb=3 后发送 raF=1 固定测试命令 */
#define BALANCE_ZDT_TEST_POS 6400   /* raF=1 测试：用 6400 避免当前位置刚好在 3200 导致误判 */
#define BALL_VELOCITY_FILTER 1.0f
#define ZDT_READ_INTERVAL_MS 100  /* 调试显示：每 100ms 读取一次 ZDT 实时脉冲数 */
#define BALANCE_ZERO_WAIT_MS 200  /* 进入平衡后先清零并等待，避免绝对坐标未建立就发目标 */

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
volatile uint32_t ball_velocity_last_tick = 0;
volatile uint8_t ball_position_valid = 0;
volatile char k230_line_buf[K230_LINE_BUF_SIZE] = {0};
volatile uint8_t k230_line_index = 0;
volatile uint8_t k230_line_ready = 0;
volatile int32_t balance_zdt_target = 0;
volatile int32_t balance_rail_target_show = 0;
volatile int16_t balance_zdt_speed_cmd = 0;
volatile uint8_t balance_zdt_send_flag = 0;
volatile uint8_t balance_zdt_force_send = 0;
volatile uint32_t balance_last_pid_tick = 0;
volatile int32_t zdt_current_pulse = 0;
volatile int32_t zdt_zero_pulse = 0;
volatile uint8_t zdt_zero_ready = 0;
volatile int32_t zdt_pulse_err = 0;
volatile uint8_t zdt_pulse_valid = 0;
volatile uint32_t zdt_read_tick = 0;
volatile uint32_t zdt_read_enable_tick = 0;
volatile uint32_t balance_control_enable_tick = 0;
volatile uint8_t balance_task_id = BALANCE_TASK_ID;
volatile float balance_ball_target_cm = BALANCE_TARGET_CM;
volatile float balance_user_target_cm = BALANCE_TARGET_CM;
volatile uint8_t balance_capture_target_armed = 0;
volatile uint8_t balance_task2_state = BALANCE_TASK2_STATE_CENTER;
volatile uint32_t balance_task_stable_tick = 0;
volatile uint32_t balance_task_start_tick = 0;
volatile uint32_t balance_task2_begin_tick = 0;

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
void ZDT_ReadPosition_Task(void)
{
    static uint8_t frame[8] = {0};
    static uint8_t frame_count = 0;
    uint8_t b;
    uint8_t i;
    int32_t pulse;

    if (jb != 3) return;
    if (uwTick < zdt_read_enable_tick) return;

    /* 按字节流解析 ZDT 返回，不能用 usart_getCmd() 一次性清 FIFO。
     * 主循环很快，返回帧可能被分成几次到达；这里用滑动窗口持续拼帧。
     */
    while (!fifo_isEmpty()) {
        b = (uint8_t)fifo_deQueue();

        if (frame_count < 8) {
            frame[frame_count++] = b;
        } else {
            for (i = 0; i < 7; i++) {
                frame[i] = frame[i + 1];
            }
            frame[7] = b;
        }

        if (frame_count >= 8 && frame[0] == ZDT_DEFAULT_ADDR && frame[1] == 0x30 && frame[7] == 0x6B) {
            pulse = (int32_t)(((uint32_t)frame[3] << 24) |
                              ((uint32_t)frame[4] << 16) |
                              ((uint32_t)frame[5] << 8)  |
                              ((uint32_t)frame[6] << 0));
            if (frame[2]) pulse = -pulse;

            if (!zdt_zero_ready) {
                zdt_zero_pulse = pulse;
                zdt_zero_ready = 1;
                balance_control_enable_tick = uwTick + 20;
            }

            zdt_current_pulse = pulse - zdt_zero_pulse;
            zdt_pulse_err = balance_rail_target_show - zdt_current_pulse;
            zdt_pulse_valid = 1;
            frame_count = 0;
        }
    }

    if (uwTick - zdt_read_tick >= ZDT_READ_INTERVAL_MS) {
        zdt_read_tick = uwTick;
        Emm_V5_Read_Sys_Params(ZDT_DEFAULT_ADDR, S_CLKC);
    }
}
static void Balance_Mode_Init(void);
void Balance_ZDT_Task(void);
void ZDT_ReadPosition_Task(void);

/* ========== OLED 璁℃椂鏄剧ず ========== */
static void OLED_ShowTask2Timer(uint32_t elapsed_ms)
{
    char buf[16];
    uint32_t sec = elapsed_ms / 1000;
    uint32_t centisecond = (elapsed_ms % 1000) / 10;
    uint8_t x;

    if (OLED_IsBusy()) return;

    sprintf(buf, "%lu.%02lus", sec, centisecond);
    x = (uint8_t)((128U - strlen(buf) * 12U) / 2U);
    OLED_NewFrame();
    OLED_PrintASCIIString(x, 20, buf, &afont24x12, OLED_COLOR_NORMAL);
    OLED_ShowFramePages(0, 8);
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


static void Balance_ResetSpeedLoop(void)
{
    uint8_t i;
    for (i = 0; i < BALL_VELOCITY_HISTORY_SIZE; i++) {
        ball_position_history[i] = 0.0f;
    }
    ball_position_history_index = 0;
    ball_position_history_count = 0;
    ball_velocity_cm = 0.0f;
    ball_velocity_last_tick = 0;
    ball_velocity_valid = 0;
}

static void Balance_UpdateSpeedLoop(float current_position_cm)
{
    float old_position = ball_position_history[ball_position_history_index];
    uint32_t now_tick = uwTick;
    uint32_t old_tick = ball_velocity_last_tick;
    uint32_t dt_ms;
    float instant_velocity;

    ball_position_history[ball_position_history_index] = current_position_cm;
    ball_position_history_index++;
    if (ball_position_history_index >= BALL_VELOCITY_HISTORY_SIZE) {
        ball_position_history_index = 0;
    }

    ball_velocity_last_tick = now_tick;

    if (ball_position_history_count < BALL_VELOCITY_HISTORY_SIZE || old_tick == 0) {
        ball_position_history_count++;
        ball_velocity_cm = 0.0f;
        ball_velocity_valid = 0;
        return;
    }

    dt_ms = now_tick - old_tick;
    if (dt_ms == 0) {
        ball_velocity_valid = 0;
        return;
    }

    /* 速度环：相邻两帧位置差 / 实际时间，单位 cm/s，减少反馈延迟。 */
    instant_velocity = (current_position_cm - old_position) * 1000.0f / (float)dt_ms;
    ball_velocity_cm = BALL_VELOCITY_FILTER * instant_velocity +
                       (1.0f - BALL_VELOCITY_FILTER) * ball_velocity_cm;
    ball_velocity_valid = 1;
}

static uint8_t K230_ParseBallLine(char *line, float *position_cm, float *velocity_cm)
{
    char *endptr;
    char *comma;
    float parsed_position;
    float parsed_velocity;

    if (line == 0 || position_cm == 0 || velocity_cm == 0 || line[0] == '\0') return 0;

    parsed_position = strtof(line, &endptr);
    if (endptr == line || *endptr != ',') return 0;

    comma = endptr + 1;
    parsed_velocity = strtof(comma, &endptr);
    if (endptr == comma) return 0;

    *position_cm = parsed_position;
    *velocity_cm = parsed_velocity;
    return 1;
}

void K230_ProcessBallPosition(void)
{
    char line[K230_LINE_BUF_SIZE];
    float parsed_position;
    float parsed_velocity;

    if (!k230_line_ready) return;

    __disable_irq();
    memcpy(line, (const char *)k230_line_buf, K230_LINE_BUF_SIZE);
    k230_line_ready = 0;
    __enable_irq();

    if (K230_ParseBallLine(line, &parsed_position, &parsed_velocity)) {
        ball_position_cm = parsed_position;
        ball_velocity_cm = parsed_velocity;
        ball_position_valid = 1;
        ball_velocity_valid = 1;
    }
}

static void Balance_Task_Reset(void)
{
    balance_ball_target_cm = BALANCE_TARGET_CM;
    balance_task2_state = BALANCE_TASK2_STATE_CENTER;
    balance_task_stable_tick = 0;
    balance_task_start_tick = uwTick;
}

static uint8_t Balance_IsStableAt(float pos_cm, float vel_cm_s, float target_cm)
{
    float pos_err = pos_cm - target_cm;

    if (pos_err < 0.0f) pos_err = -pos_err;
    if (vel_cm_s < 0.0f) vel_cm_s = -vel_cm_s;

    return pos_err <= BALANCE_TASK_STABLE_ERR_CM &&
           vel_cm_s <= BALANCE_TASK_STABLE_VEL_CM_S;
}

static float Balance_Task2_PDValue(float error_cm, float vel_cm_s)
{
    float kp = BALANCE_TASK2_MINUS_KP;
    float output;

    if (balance_task2_state == BALANCE_TASK2_STATE_GO_PLUS) {
        kp = BALANCE_TASK2_PLUS_KP;
    }

    if (error_cm > BALANCE_TASK2_ERR_LIMIT) error_cm = BALANCE_TASK2_ERR_LIMIT;
    if (error_cm < -BALANCE_TASK2_ERR_LIMIT) error_cm = -BALANCE_TASK2_ERR_LIMIT;

    output = kp * error_cm +
             BALANCE_TASK2_KD * vel_cm_s +
             BALANCE_TASK2_KG;

    if (balance_task2_state == BALANCE_TASK2_STATE_GO_MINUS &&
        error_cm > BALANCE_TASK2_MINUS_BIAS_CANCEL_ERR_CM) {
        output += BALANCE_TASK2_MINUS_BIAS;
    }

    return I_xianfu(BALANCE_TASK2_OUT_LIMIT, output);
}

static float Balance_Task3_PDValue(float error_cm, float vel_cm_s, float target_cm)
{
    float output = balance_PD_position_value(error_cm, vel_cm_s);
    return output - BALANCE_TASK3_TARGET_FF_GAIN * target_cm;
}

static void Balance_Task_UpdateTarget(float pos_cm, float vel_cm_s)
{
    if (balance_task_id == BALANCE_TASK_2_SWING) {
        float plus_err;

        switch (balance_task2_state) {
        case BALANCE_TASK2_STATE_CENTER:
            balance_ball_target_cm = BALANCE_TARGET_CM;
            if (Balance_IsStableAt(pos_cm, vel_cm_s, BALANCE_TARGET_CM)) {
                if (balance_task_stable_tick == 0) {
                    balance_task_stable_tick = uwTick;
                } else if (uwTick - balance_task_stable_tick >= BALANCE_TASK_STABLE_MS) {
                    balance_ball_target_cm = BALANCE_TASK_PLUS_CM;
                    balance_task2_state = BALANCE_TASK2_STATE_GO_PLUS;
                    balance_task_start_tick = uwTick;
                    balance_task_stable_tick = 0;
                }
            } else {
                balance_task_stable_tick = 0;
            }
            break;

        case BALANCE_TASK2_STATE_GO_PLUS:
            balance_ball_target_cm = BALANCE_TASK_PLUS_CM;
            plus_err = pos_cm - BALANCE_TASK_PLUS_CM;
            if (plus_err < 0.0f) plus_err = -plus_err;
            if (plus_err <= BALANCE_TASK_REACH_ERR_CM) {
                balance_ball_target_cm = BALANCE_TASK_MINUS_CM;
                balance_task2_state = BALANCE_TASK2_STATE_GO_MINUS;
                balance_task_start_tick = uwTick;
                balance_task_stable_tick = 0;
            }
            break;

        case BALANCE_TASK2_STATE_GO_MINUS:
            balance_ball_target_cm = BALANCE_TASK_MINUS_CM;
            if (Balance_IsStableAt(pos_cm, vel_cm_s, BALANCE_TASK_MINUS_CM)) {
                if (balance_task_stable_tick == 0) {
                    balance_task_stable_tick = uwTick;
                } else if (uwTick - balance_task_stable_tick >= BALANCE_TASK_STABLE_MS) {
                    balance_task2_state = BALANCE_TASK2_STATE_HOLD_MINUS;
                }
            } else {
                balance_task_stable_tick = 0;
            }
            break;

        default:
            balance_ball_target_cm = BALANCE_TASK_MINUS_CM;
            break;
        }
    } else if (balance_task_id == BALANCE_TASK_3_HOLD_CURRENT) {
        (void)vel_cm_s;
        if (balance_capture_target_armed) {
            balance_ball_target_cm = pos_cm;
        } else {
            balance_ball_target_cm = balance_user_target_cm;
        }
    } else {
        (void)pos_cm;
        (void)vel_cm_s;
        balance_ball_target_cm = BALANCE_TARGET_CM;
    }
}
static void Balance_StartTask2(void)
{
    balance_task_id = BALANCE_TASK_2_SWING;
    balance_capture_target_armed = 0;
    jb = 3;
    balance_task2_begin_tick = uwTick;
    Balance_Task_Reset();
    Balance_ResetSpeedLoop();
    balance_PID_reset();
}

static void Balance_StartHoldCurrentTask(void)
{
    if (!ball_position_valid) return;

    balance_user_target_cm = ball_position_cm;
    balance_ball_target_cm = balance_user_target_cm;
    balance_task_id = BALANCE_TASK_3_HOLD_CURRENT;
    balance_capture_target_armed = 0;
    jb = 3;
    Balance_ResetSpeedLoop();
    balance_PID_reset();
}

static void Balance_TaskKey_Task(void)
{
    static uint8_t last_key1_pressed = 0;
    static uint8_t key2_released = 1;
    static uint32_t last_press_tick = 0;
    uint8_t key1_pressed = (DL_GPIO_readPins(KEY_SW1_PORT, KEY_SW1_PIN) == 0);
    uint8_t key2_pressed = (DL_GPIO_readPins(KEY_SW2_PORT, KEY_SW2_PIN) == 0);

    if (!key2_pressed) {
        key2_released = 1;
    }

    if (key1_pressed && !last_key1_pressed && uwTick - last_press_tick >= 50) {
        last_press_tick = uwTick;
        balance_capture_target_armed = 1;
        balance_task_id = BALANCE_TASK_3_HOLD_CURRENT;
    }

    if (key2_pressed && key2_released && uwTick - last_press_tick >= 50) {
        key2_released = 0;
        last_press_tick = uwTick;
        if (balance_capture_target_armed) {
            Balance_StartHoldCurrentTask();
        } else if (balance_task_id != BALANCE_TASK_3_HOLD_CURRENT) {
            Balance_StartTask2();
        }
    }

    last_key1_pressed = key1_pressed;
}
static void Balance_Mode_Init(void)
{
    jb = 3;
    balance_task_id = BALANCE_TASK_1_CENTER;
    Emm_V5_En_Control(ZDT_DEFAULT_ADDR, true, false);
    /* Software zero: read current ZDT pulse as 0 before enabling PD. */
    zdt_zero_ready = 0;
    zdt_zero_pulse = 0;
    zdt_current_pulse = 0;
    zdt_pulse_err = 0;
    zdt_pulse_valid = 0;
    balance_control_enable_tick = 0xFFFFFFFFu;
    zdt_read_enable_tick = uwTick + 100;
    balance_PID_reset();
    Balance_ResetSpeedLoop();
    Balance_Task_Reset();
    balance_zdt_speed_cmd = 0;
#if BALANCE_ZDT_FIXED_TEST
    Emm_V5_Pos_Control(ZDT_DEFAULT_ADDR, 0, 1000, 0, BALANCE_ZDT_TEST_POS, 1, false);
    balance_zdt_target = BALANCE_ZDT_TEST_POS;
    balance_rail_target_show = BALANCE_ZDT_TEST_POS;
    balance_zdt_force_send = 0;
    balance_zdt_send_flag = 0;
    zdt_read_enable_tick = uwTick + 500;
#else
    balance_zdt_target = 0;
    balance_rail_target_show = 0;
    balance_zdt_force_send = 0;
    balance_zdt_send_flag = 0;
#endif
}
void Balance_ZDT_Task(void)
{
    static int32_t last_sent_pos = 0;
    static uint32_t last_send_tick = 0;
    int32_t target_pos;
    int32_t zdt_send_pos;
    int32_t diff;
    uint8_t force_send;

    if (!balance_zdt_send_flag) return;

    __disable_irq();
    target_pos = balance_zdt_target;
    force_send = balance_zdt_force_send;
    balance_zdt_force_send = 0;
    balance_zdt_send_flag = 0;
    __enable_irq();

    if (target_pos > BALANCE_POS_MAX) target_pos = BALANCE_POS_MAX;
    if (target_pos < BALANCE_POS_MIN) target_pos = BALANCE_POS_MIN;

    /* target_pos 是机械逻辑上升量，只允许 0~BALANCE_POS_MAX；
     * zdt_send_pos 是真正发给 ZDT 的带符号绝对位置，用方向系数匹配实际上升方向。
     */
    zdt_send_pos = target_pos * BALANCE_ZDT_UP_DIR;
    balance_zdt_target = target_pos;
    balance_rail_target_show = zdt_send_pos;

    diff = zdt_send_pos - last_sent_pos;
    if (diff < 0) diff = -diff;

    /* 绝对位置模式下不要 20ms 重复刷新同一目标，否则驱动器内部轨迹规划可能刚启动就被重置。
     * 只有目标明显变化、模式刚切入，或低频保活时才发送。
     */
    if (force_send || diff >= BALANCE_POS_SEND_DEADBAND || uwTick - last_send_tick >= BALANCE_POS_RESEND_MS) {
        ZDT_Motor_SetPosition(ZDT_DEFAULT_ADDR, zdt_zero_pulse + zdt_send_pos, BALANCE_POS_RPM, BALANCE_POS_ACC);
        last_sent_pos = zdt_send_pos;
        last_send_tick = uwTick;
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
    fifo_initQueue();
    NVIC_ClearPendingIRQ(UART_2_INST_INT_IRQN);
    NVIC_EnableIRQ(UART_2_INST_INT_IRQN);
    uart0_send_char('1');
    uart0_send_char('\n');
    NVIC_EnableIRQ(TIMER_A1_KONG_ZHI_INST_INT_IRQN);
    NVIC_EnableIRQ(GPIOA_INT_IRQn);
    DL_TimerA_startCounter(TIMER_A1_KONG_ZHI_INST);
    luxian = 0;
    _encoder_l_count = 0;
    _encoder_r_count = 0;
    Balance_Mode_Init();
    while (1) {
        OLED_Task();
        K230_ProcessBallPosition();
        Balance_TaskKey_Task();
        Balance_ZDT_Task();
        ZDT_ReadPosition_Task();

        if (jb == 3 && uwTick - oled_Tick >= 100) {
            oled_Tick = uwTick;
            if (balance_task_id == BALANCE_TASK_2_SWING) {
                OLED_ShowTask2Timer(uwTick - balance_task2_begin_tick);
            } else {
                OLED_ShowBalance(ball_position_cm, ball_position_valid, balance_ball_target_cm, balance_task_id, DL_GPIO_readPins(KEY_SW2_PORT, KEY_SW2_PIN) == 0, balance_capture_target_armed);
            }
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
        if (!BALANCE_ZDT_FIXED_TEST && ball_position_valid && uwTick >= balance_control_enable_tick && uwTick - balance_last_pid_tick >= 20) {
            float pos = ball_position_cm;
            float vel = ball_velocity_valid ? ball_velocity_cm : 0.0f;
            float target_position;
            float balance_error;

            balance_last_pid_tick = uwTick;

            if (balance_capture_target_armed) {
                vel = 0.0f;
            }

            /*
             * 位置式 PD + 前馈：
             * K230 已给出位置误差和真实速度，外部只计算 ZDT 绝对目标位置。
             * 严禁在软件中写速度环，驱动器内部已有速度环；这里只做目标位置限幅。
             */
            Balance_Task_UpdateTarget(pos, vel);
            balance_error = pos - balance_ball_target_cm;
            if (balance_task_id == BALANCE_TASK_2_SWING) {
                target_position = Balance_Task2_PDValue(balance_error, vel);
            } else if (balance_task_id == BALANCE_TASK_3_HOLD_CURRENT && !balance_capture_target_armed) {
                target_position = Balance_Task3_PDValue(balance_error, vel, balance_ball_target_cm);
            } else {
                target_position = balance_PD_position_value(balance_error, vel);
            }
            if (target_position > BALANCE_POS_MAX) target_position = BALANCE_POS_MAX;
            if (target_position < BALANCE_POS_MIN) target_position = BALANCE_POS_MIN;

            balance_zdt_target = (int32_t)target_position;
            balance_zdt_speed_cmd = 0;
            balance_zdt_send_flag = 1;
        }
    }
}