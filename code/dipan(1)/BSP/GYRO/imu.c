#include "imu.h"
#include <stdint.h>

volatile int16_t gyro_angle_raw = 0;
volatile int16_t gyro_dps_raw = 0;
volatile uint8_t  gyro_rx_done = 0;
volatile uint32_t gyro_frame_count = 0;

static int16_t gyro_zero_offset = 0;
static uint8_t gyro_zero_captured = 0;

static uint8_t gyro_state = 0;
static uint8_t gyro_frame[9];
static uint8_t gyro_fidx = 0;

uint16_t CRC16(const uint8_t *data, uint16_t len)
{
    uint16_t crc = 0xFFFF;
    uint16_t i, j;

    for (i = 0; i < len; i++)
    {
        crc ^= data[i];
        for (j = 0; j < 8; j++)
        {
            if (crc & 1) { crc = (crc >> 1) ^ 0xA001; }
            else         { crc = crc >> 1; }
        }
    }

    return crc;
}

void Gyro_ParseFrame(uint8_t data)
{
    uint16_t crc_calc, crc_recv;

    switch (gyro_state)
    {
        case 0:
            if (data == 0x0A) {
                gyro_fidx = 0;
                gyro_frame[gyro_fidx++] = data;
                gyro_state = 1;
            }
            break;

        case 1:
            if (data == 0x03) { gyro_frame[gyro_fidx++] = data; gyro_state = 2; }
            else { gyro_state = 0; }
            break;

        case 2:
            if (data == 0x04) { gyro_frame[gyro_fidx++] = data; gyro_state = 3; }
            else { gyro_state = 0; }
            break;

        case 3:
            gyro_frame[gyro_fidx++] = data;
            if (gyro_fidx >= 9)
            {
                crc_calc = CRC16(gyro_frame, 7);
                crc_recv = gyro_frame[7] | ((uint16_t)gyro_frame[8] << 8);
                if (crc_calc == crc_recv)
                {
                    gyro_angle_raw = (int16_t)(((uint16_t)gyro_frame[3] << 8) | gyro_frame[4]);
                    gyro_dps_raw   = (int16_t)(((uint16_t)gyro_frame[5] << 8) | gyro_frame[6]);

                    if (!gyro_zero_captured)
                    {
                        gyro_zero_offset = gyro_angle_raw;
                        gyro_zero_captured = 1;
                    }

                    gyro_rx_done = 1;
                    gyro_frame_count++;
                }
                gyro_state = 0;
            }
            break;

        default:
            gyro_state = 0;
            break;
    }
}

void Gyro_Init(void)
{
    gyro_state       = 0;
    gyro_fidx        = 0;
    gyro_rx_done     = 0;
    gyro_frame_count = 0;
    gyro_angle_raw   = 0;
    gyro_dps_raw     = 0;
    gyro_zero_offset = 0;
    gyro_zero_captured = 0;

    /* UART2 中断和 NVIC 已由 SysConfig + board_init 配置 */
}

void Gyro_Poll(void)
{
    while (!DL_UART_isRXFIFOEmpty(UART_2_INST))
    {
        uint8_t data = DL_UART_receiveData(UART_2_INST);
        Gyro_ParseFrame(data);
    }
}

static float WrapAngle180(float deg)
{
    while (deg >= 180.0f)  deg -= 360.0f;
    while (deg < -180.0f) deg += 360.0f;
    return deg;
}

uint8_t Gyro_GetData(GyroData_t *data)
{
    if (gyro_rx_done && data != NULL)
    {
        int16_t zero_offset;
        uint8_t zero_captured;

        __disable_irq();
        data->angle_raw = gyro_angle_raw;
        data->dps_raw   = gyro_dps_raw;
        zero_offset = gyro_zero_offset;
        zero_captured = gyro_zero_captured;
        gyro_rx_done = 0;
        __enable_irq();

        data->angle_deg = WrapAngle180((float)(data->angle_raw - (zero_captured ? zero_offset : 0)) / GYRO_ANGLE_SCALE);
        data->dps       = (float)data->dps_raw / GYRO_DPS_SCALE;

        return 1;
    }

    return 0;
}

float Gyro_GetAngleDeg(void)
{
    int16_t raw;
    int16_t zero_offset;
    uint8_t zero_captured;

    __disable_irq();
    raw = gyro_angle_raw;
    zero_offset = gyro_zero_offset;
    zero_captured = gyro_zero_captured;
    __enable_irq();

    if (zero_captured) {
        raw -= zero_offset;
    }

    return WrapAngle180((float)raw / GYRO_ANGLE_SCALE);
}

void Gyro_SetZero(void)
{
    gyro_zero_offset = gyro_angle_raw;
    gyro_zero_captured = 1;
}

float Gyro_GetDPS(void)
{
    int16_t raw;

    __disable_irq();
    raw = gyro_dps_raw;
    __enable_irq();

    return (float)raw / GYRO_DPS_SCALE;
}

void UART2_IRQHandler(void)
{
    switch (DL_UART_getPendingInterrupt(UART_2_INST))
    {
        case DL_UART_IIDX_RX:
        case DL_UART_IIDX_RX_TIMEOUT_ERROR:
            Gyro_Poll();
            break;

        default:
            break;
    }
}
