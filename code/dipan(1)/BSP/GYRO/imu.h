#ifndef __IMU_H
#define __IMU_H

#include "ti_msp_dl_config.h"
#include <stdint.h>

/* Gyro scale: measured 879 raw units for a 90 degree turn. */
#define GYRO_ANGLE_SCALE 9.77f
#define GYRO_DPS_SCALE   100.0f

extern volatile int16_t gyro_angle_raw;
extern volatile int16_t gyro_dps_raw;
extern volatile uint8_t  gyro_rx_done;
extern volatile uint32_t gyro_frame_count;

typedef struct {
    int16_t angle_raw;
    int16_t dps_raw;
    float angle_deg;
    float dps;
} GyroData_t;

void Gyro_Init(void);
void Gyro_ParseFrame(uint8_t data);
void Gyro_Poll(void);

uint8_t Gyro_GetData(GyroData_t *data);
float Gyro_GetAngleDeg(void);
float Gyro_GetDPS(void);
void Gyro_SetZero(void);

uint16_t CRC16(const uint8_t *data, uint16_t len);

#endif
