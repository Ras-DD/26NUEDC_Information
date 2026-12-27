/*
 * Copyright (c) 2023, Texas Instruments Incorporated - http://www.ti.com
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

/*
 *  ============ ti_msp_dl_config.h =============
 *  Configured MSPM0 DriverLib module declarations
 *
 *  DO NOT EDIT - This file is generated for the MSPM0G350X
 *  by the SysConfig tool.
 */
#ifndef ti_msp_dl_config_h
#define ti_msp_dl_config_h

#define CONFIG_MSPM0G350X
#define CONFIG_MSPM0G3507

#if defined(__ti_version__) || defined(__TI_COMPILER_VERSION__)
#define SYSCONFIG_WEAK __attribute__((weak))
#elif defined(__IAR_SYSTEMS_ICC__)
#define SYSCONFIG_WEAK __weak
#elif defined(__GNUC__)
#define SYSCONFIG_WEAK __attribute__((weak))
#endif

#include <ti/devices/msp/msp.h>
#include <ti/driverlib/driverlib.h>
#include <ti/driverlib/m0p/dl_core.h>

#ifdef __cplusplus
extern "C" {
#endif

/*
 *  ======== SYSCFG_DL_init ========
 *  Perform all required MSP DL initialization
 *
 *  This function should be called once at a point before any use of
 *  MSP DL.
 */


/* clang-format off */

#define POWER_STARTUP_DELAY                                                (16)



#define CPUCLK_FREQ                                                     32000000



/* Defines for PWM_A0 */
#define PWM_A0_INST                                                        TIMA0
#define PWM_A0_INST_IRQHandler                                  TIMA0_IRQHandler
#define PWM_A0_INST_INT_IRQN                                    (TIMA0_INT_IRQn)
#define PWM_A0_INST_CLK_FREQ                                            32000000
/* GPIO defines for channel 1 */
#define GPIO_PWM_A0_C1_PORT                                                GPIOB
#define GPIO_PWM_A0_C1_PIN                                        DL_GPIO_PIN_20
#define GPIO_PWM_A0_C1_IOMUX                                     (IOMUX_PINCM48)
#define GPIO_PWM_A0_C1_IOMUX_FUNC                    IOMUX_PINCM48_PF_TIMA0_CCP1
#define GPIO_PWM_A0_C1_IDX                                   DL_TIMER_CC_1_INDEX
/* GPIO defines for channel 2 */
#define GPIO_PWM_A0_C2_PORT                                                GPIOA
#define GPIO_PWM_A0_C2_PIN                                        DL_GPIO_PIN_15
#define GPIO_PWM_A0_C2_IOMUX                                     (IOMUX_PINCM37)
#define GPIO_PWM_A0_C2_IOMUX_FUNC                    IOMUX_PINCM37_PF_TIMA0_CCP2
#define GPIO_PWM_A0_C2_IDX                                   DL_TIMER_CC_2_INDEX



/* Defines for TIMER_A1_KONG_ZHI */
#define TIMER_A1_KONG_ZHI_INST                                           (TIMG0)
#define TIMER_A1_KONG_ZHI_INST_IRQHandler                        TIMG0_IRQHandler
#define TIMER_A1_KONG_ZHI_INST_INT_IRQN                         (TIMG0_INT_IRQn)
#define TIMER_A1_KONG_ZHI_INST_LOAD_VALUE                                 (4999U)




/* Defines for I2C_0 */
#define I2C_0_INST                                                          I2C1
#define I2C_0_INST_IRQHandler                                    I2C1_IRQHandler
#define I2C_0_INST_INT_IRQN                                        I2C1_INT_IRQn
#define I2C_0_BUS_SPEED_HZ                                                400000
#define GPIO_I2C_0_SDA_PORT                                                GPIOA
#define GPIO_I2C_0_SDA_PIN                                        DL_GPIO_PIN_16
#define GPIO_I2C_0_IOMUX_SDA                                     (IOMUX_PINCM38)
#define GPIO_I2C_0_IOMUX_SDA_FUNC                      IOMUX_PINCM38_PF_I2C1_SDA
#define GPIO_I2C_0_SCL_PORT                                                GPIOA
#define GPIO_I2C_0_SCL_PIN                                        DL_GPIO_PIN_17
#define GPIO_I2C_0_IOMUX_SCL                                     (IOMUX_PINCM39)
#define GPIO_I2C_0_IOMUX_SCL_FUNC                      IOMUX_PINCM39_PF_I2C1_SCL


/* Defines for UART_0 */
#define UART_0_INST                                                        UART1
#define UART_0_INST_FREQUENCY                                           32000000
#define UART_0_INST_IRQHandler                                  UART1_IRQHandler
#define UART_0_INST_INT_IRQN                                      UART1_INT_IRQn
#define GPIO_UART_0_RX_PORT                                                GPIOA
#define GPIO_UART_0_TX_PORT                                                GPIOA
#define GPIO_UART_0_RX_PIN                                         DL_GPIO_PIN_9
#define GPIO_UART_0_TX_PIN                                         DL_GPIO_PIN_8
#define GPIO_UART_0_IOMUX_RX                                     (IOMUX_PINCM20)
#define GPIO_UART_0_IOMUX_TX                                     (IOMUX_PINCM19)
#define GPIO_UART_0_IOMUX_RX_FUNC                      IOMUX_PINCM20_PF_UART1_RX
#define GPIO_UART_0_IOMUX_TX_FUNC                      IOMUX_PINCM19_PF_UART1_TX
#define UART_0_BAUD_RATE                                                (115200)
#define UART_0_IBRD_32_MHZ_115200_BAUD                                      (17)
#define UART_0_FBRD_32_MHZ_115200_BAUD                                      (23)
/* Defines for UART_1 */
#define UART_1_INST                                                        UART0
#define UART_1_INST_FREQUENCY                                           32000000
#define UART_1_INST_IRQHandler                                  UART0_IRQHandler
#define UART_1_INST_INT_IRQN                                      UART0_INT_IRQn
#define GPIO_UART_1_RX_PORT                                                GPIOA
#define GPIO_UART_1_TX_PORT                                                GPIOA
#define GPIO_UART_1_RX_PIN                                         DL_GPIO_PIN_1
#define GPIO_UART_1_TX_PIN                                         DL_GPIO_PIN_0
#define GPIO_UART_1_IOMUX_RX                                      (IOMUX_PINCM2)
#define GPIO_UART_1_IOMUX_TX                                      (IOMUX_PINCM1)
#define GPIO_UART_1_IOMUX_RX_FUNC                       IOMUX_PINCM2_PF_UART0_RX
#define GPIO_UART_1_IOMUX_TX_FUNC                       IOMUX_PINCM1_PF_UART0_TX
#define UART_1_BAUD_RATE                                                  (9600)
#define UART_1_IBRD_32_MHZ_9600_BAUD                                       (208)
#define UART_1_FBRD_32_MHZ_9600_BAUD                                        (21)
/* Defines for UART_2 */
#define UART_2_INST                                                        UART2
#define UART_2_INST_FREQUENCY                                           32000000
#define UART_2_INST_IRQHandler                                  UART2_IRQHandler
#define UART_2_INST_INT_IRQN                                      UART2_INT_IRQn
#define GPIO_UART_2_RX_PORT                                                GPIOB
#define GPIO_UART_2_TX_PORT                                                GPIOB
#define GPIO_UART_2_RX_PIN                                        DL_GPIO_PIN_16
#define GPIO_UART_2_TX_PIN                                        DL_GPIO_PIN_15
#define GPIO_UART_2_IOMUX_RX                                     (IOMUX_PINCM33)
#define GPIO_UART_2_IOMUX_TX                                     (IOMUX_PINCM32)
#define GPIO_UART_2_IOMUX_RX_FUNC                      IOMUX_PINCM33_PF_UART2_RX
#define GPIO_UART_2_IOMUX_TX_FUNC                      IOMUX_PINCM32_PF_UART2_TX
#define UART_2_BAUD_RATE                                                (115200)
#define UART_2_IBRD_32_MHZ_115200_BAUD                                      (17)
#define UART_2_FBRD_32_MHZ_115200_BAUD                                      (23)





/* Port definition for Pin Group GPIO_GRP_0 */
#define GPIO_GRP_0_PORT                                                  (GPIOB)

/* Defines for PIN_0: GPIOB.22 with pinCMx 50 on package pin 21 */
#define GPIO_GRP_0_PIN_0_PIN                                    (DL_GPIO_PIN_22)
#define GPIO_GRP_0_PIN_0_IOMUX                                   (IOMUX_PINCM50)
/* Defines for Right_A: GPIOA.22 with pinCMx 47 on package pin 18 */
#define ENCODER_Right_A_PORT                                             (GPIOA)
// pins affected by this interrupt request:["Right_A","Left_A"]
#define ENCODER_INT_IRQN                                        (GPIOA_INT_IRQn)
#define ENCODER_INT_IIDX                        (DL_INTERRUPT_GROUP1_IIDX_GPIOA)
#define ENCODER_Right_A_IIDX                                (DL_GPIO_IIDX_DIO22)
#define ENCODER_Right_A_PIN                                     (DL_GPIO_PIN_22)
#define ENCODER_Right_A_IOMUX                                    (IOMUX_PINCM47)
/* Defines for Right_B: GPIOB.24 with pinCMx 52 on package pin 23 */
#define ENCODER_Right_B_PORT                                             (GPIOB)
#define ENCODER_Right_B_PIN                                     (DL_GPIO_PIN_24)
#define ENCODER_Right_B_IOMUX                                    (IOMUX_PINCM52)
/* Defines for Left_A: GPIOA.24 with pinCMx 54 on package pin 25 */
#define ENCODER_Left_A_PORT                                              (GPIOA)
#define ENCODER_Left_A_IIDX                                 (DL_GPIO_IIDX_DIO24)
#define ENCODER_Left_A_PIN                                      (DL_GPIO_PIN_24)
#define ENCODER_Left_A_IOMUX                                     (IOMUX_PINCM54)
/* Defines for Left_B: GPIOA.26 with pinCMx 59 on package pin 30 */
#define ENCODER_Left_B_PORT                                              (GPIOA)
#define ENCODER_Left_B_PIN                                      (DL_GPIO_PIN_26)
#define ENCODER_Left_B_IOMUX                                     (IOMUX_PINCM59)
/* Defines for L2: GPIOB.13 with pinCMx 30 on package pin 1 */
#define GPIO_XUNJI_L2_PORT                                               (GPIOB)
#define GPIO_XUNJI_L2_PIN                                       (DL_GPIO_PIN_13)
#define GPIO_XUNJI_L2_IOMUX                                      (IOMUX_PINCM30)
/* Defines for L3: GPIOA.12 with pinCMx 34 on package pin 5 */
#define GPIO_XUNJI_L3_PORT                                               (GPIOA)
#define GPIO_XUNJI_L3_PIN                                       (DL_GPIO_PIN_12)
#define GPIO_XUNJI_L3_IOMUX                                      (IOMUX_PINCM34)
/* Defines for L1: GPIOA.13 with pinCMx 35 on package pin 6 */
#define GPIO_XUNJI_L1_PORT                                               (GPIOA)
#define GPIO_XUNJI_L1_PIN                                       (DL_GPIO_PIN_13)
#define GPIO_XUNJI_L1_IOMUX                                      (IOMUX_PINCM35)
/* Defines for R1: GPIOB.17 with pinCMx 43 on package pin 14 */
#define GPIO_XUNJI_R1_PORT                                               (GPIOB)
#define GPIO_XUNJI_R1_PIN                                       (DL_GPIO_PIN_17)
#define GPIO_XUNJI_R1_IOMUX                                      (IOMUX_PINCM43)
/* Defines for R2: GPIOB.6 with pinCMx 23 on package pin 58 */
#define GPIO_XUNJI_R2_PORT                                               (GPIOB)
#define GPIO_XUNJI_R2_PIN                                        (DL_GPIO_PIN_6)
#define GPIO_XUNJI_R2_IOMUX                                      (IOMUX_PINCM23)
/* Defines for L4: GPIOA.14 with pinCMx 36 on package pin 7 */
#define GPIO_XUNJI_L4_PORT                                               (GPIOA)
#define GPIO_XUNJI_L4_PIN                                       (DL_GPIO_PIN_14)
#define GPIO_XUNJI_L4_IOMUX                                      (IOMUX_PINCM36)
/* Defines for R3: GPIOB.14 with pinCMx 31 on package pin 2 */
#define GPIO_XUNJI_R3_PORT                                               (GPIOB)
#define GPIO_XUNJI_R3_PIN                                       (DL_GPIO_PIN_14)
#define GPIO_XUNJI_R3_IOMUX                                      (IOMUX_PINCM31)
/* Defines for R4: GPIOB.11 with pinCMx 28 on package pin 63 */
#define GPIO_XUNJI_R4_PORT                                               (GPIOB)
#define GPIO_XUNJI_R4_PIN                                       (DL_GPIO_PIN_11)
#define GPIO_XUNJI_R4_IOMUX                                      (IOMUX_PINCM28)
/* Defines for SW1: GPIOA.31 with pinCMx 6 on package pin 39 */
#define KEY_SW1_PORT                                                     (GPIOA)
#define KEY_SW1_PIN                                             (DL_GPIO_PIN_31)
#define KEY_SW1_IOMUX                                             (IOMUX_PINCM6)
/* Defines for SW2: GPIOA.28 with pinCMx 3 on package pin 35 */
#define KEY_SW2_PORT                                                     (GPIOA)
#define KEY_SW2_PIN                                             (DL_GPIO_PIN_28)
#define KEY_SW2_IOMUX                                             (IOMUX_PINCM3)
/* Defines for SW3: GPIOB.23 with pinCMx 51 on package pin 22 */
#define KEY_SW3_PORT                                                     (GPIOB)
#define KEY_SW3_PIN                                             (DL_GPIO_PIN_23)
#define KEY_SW3_IOMUX                                            (IOMUX_PINCM51)
/* Defines for RLY: GPIOB.21 with pinCMx 49 on package pin 20 */
#define BUZZER_RLY_PORT                                                  (GPIOB)
#define BUZZER_RLY_PIN                                          (DL_GPIO_PIN_21)
#define BUZZER_RLY_IOMUX                                         (IOMUX_PINCM49)
/* Defines for Buzzer: GPIOA.30 with pinCMx 5 on package pin 37 */
#define BUZZER_Buzzer_PORT                                               (GPIOA)
#define BUZZER_Buzzer_PIN                                       (DL_GPIO_PIN_30)
#define BUZZER_Buzzer_IOMUX                                       (IOMUX_PINCM5)
/* Defines for ZUO_IN1: GPIOA.18 with pinCMx 40 on package pin 11 */
#define MOTOR_ZUO_IN1_PORT                                               (GPIOA)
#define MOTOR_ZUO_IN1_PIN                                       (DL_GPIO_PIN_18)
#define MOTOR_ZUO_IN1_IOMUX                                      (IOMUX_PINCM40)
/* Defines for ZUO_IN2: GPIOB.18 with pinCMx 44 on package pin 15 */
#define MOTOR_ZUO_IN2_PORT                                               (GPIOB)
#define MOTOR_ZUO_IN2_PIN                                       (DL_GPIO_PIN_18)
#define MOTOR_ZUO_IN2_IOMUX                                      (IOMUX_PINCM44)
/* Defines for YOU_IN1: GPIOB.19 with pinCMx 45 on package pin 16 */
#define MOTOR_YOU_IN1_PORT                                               (GPIOB)
#define MOTOR_YOU_IN1_PIN                                       (DL_GPIO_PIN_19)
#define MOTOR_YOU_IN1_IOMUX                                      (IOMUX_PINCM45)
/* Defines for YOU_IN2: GPIOA.21 with pinCMx 46 on package pin 17 */
#define MOTOR_YOU_IN2_PORT                                               (GPIOA)
#define MOTOR_YOU_IN2_PIN                                       (DL_GPIO_PIN_21)
#define MOTOR_YOU_IN2_IOMUX                                      (IOMUX_PINCM46)
/* Defines for CE: GPIOA.25 with pinCMx 55 on package pin 26 */
#define NRF24L01_CE_PORT                                                 (GPIOA)
#define NRF24L01_CE_PIN                                         (DL_GPIO_PIN_25)
#define NRF24L01_CE_IOMUX                                        (IOMUX_PINCM55)
/* Defines for CSN: GPIOB.25 with pinCMx 56 on package pin 27 */
#define NRF24L01_CSN_PORT                                                (GPIOB)
#define NRF24L01_CSN_PIN                                        (DL_GPIO_PIN_25)
#define NRF24L01_CSN_IOMUX                                       (IOMUX_PINCM56)
/* Defines for SCK: GPIOB.26 with pinCMx 57 on package pin 28 */
#define NRF24L01_SCK_PORT                                                (GPIOB)
#define NRF24L01_SCK_PIN                                        (DL_GPIO_PIN_26)
#define NRF24L01_SCK_IOMUX                                       (IOMUX_PINCM57)
/* Defines for MOSI: GPIOB.27 with pinCMx 58 on package pin 29 */
#define NRF24L01_MOSI_PORT                                               (GPIOB)
#define NRF24L01_MOSI_PIN                                       (DL_GPIO_PIN_27)
#define NRF24L01_MOSI_IOMUX                                      (IOMUX_PINCM58)
/* Defines for MISO: GPIOA.23 with pinCMx 53 on package pin 24 */
#define NRF24L01_MISO_PORT                                               (GPIOA)
#define NRF24L01_MISO_PIN                                       (DL_GPIO_PIN_23)
#define NRF24L01_MISO_IOMUX                                      (IOMUX_PINCM53)




/* clang-format on */

void SYSCFG_DL_init(void);
void SYSCFG_DL_initPower(void);
void SYSCFG_DL_GPIO_init(void);
void SYSCFG_DL_SYSCTL_init(void);
void SYSCFG_DL_PWM_A0_init(void);
void SYSCFG_DL_TIMER_A1_KONG_ZHI_init(void);
void SYSCFG_DL_I2C_0_init(void);
void SYSCFG_DL_UART_0_init(void);
void SYSCFG_DL_UART_1_init(void);
void SYSCFG_DL_UART_2_init(void);

void SYSCFG_DL_SYSTICK_init(void);

bool SYSCFG_DL_saveConfiguration(void);
bool SYSCFG_DL_restoreConfiguration(void);

#ifdef __cplusplus
}
#endif

#endif /* ti_msp_dl_config_h */
