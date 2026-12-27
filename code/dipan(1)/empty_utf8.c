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
#include "key.h"
#include "menu.h"
#include "moter.h"
#include "pid.h"
#include "uasrt1.h"
#include "moter.h"
#include "xunji.h"
#include "font.h"
#include "imu.h"
#include <math.h>
int menu; 

#define M_PI 3.1415
#define WHEEL_CIRCUMFERENCE_CM 20.42f  // 锟斤拷胎锟杰筹拷锟斤拷6.5cm 锟斤拷 锟斤拷 锟斤拷 20.42cm
#define ENCODER_PULSES_PER_REV 364     // 锟斤拷胎转一圈364锟斤拷锟斤拷

//int beep = 0;

//volatile float purpose = 40;//锟斤拷PID锟斤拷时锟斤拷锟借定锟斤拷值
volatile float purpose = 0;
uint8_t t = 0;
uint8_t len = 0; 

volatile float radians_new = 0;
 volatile int turn_active = 0;  // 转锟斤拷锟斤拷锟斤拷斜锟街
iconv: d:/test/Example/MSPM0G3507_BMI270/empty.c:59:61: cannot convert
