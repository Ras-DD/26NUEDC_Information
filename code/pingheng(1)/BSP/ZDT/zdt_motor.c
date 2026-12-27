#include "zdt_motor.h"

static uint16_t ZDT_AbsInput(int pwm)
{
    int value = pwm;

    if (value < 0) {
        value = -value;
    }

    if (value > ZDT_MAX_INPUT) {
        value = ZDT_MAX_INPUT;
    }

    return (uint16_t)value;
}

static uint16_t ZDT_PwmToRpm(int pwm)
{
    return (uint16_t)((uint32_t)ZDT_AbsInput(pwm) * ZDT_MAX_RPM / ZDT_MAX_INPUT);
}

static uint8_t ZDT_DirFromPwm(int pwm, uint8_t invert)
{
    uint8_t dir = (pwm >= 0) ? 0 : 1;

    if (invert) {
        dir = !dir;
    }

    return dir;
}
static uint32_t ZDT_AbsPosition(int32_t position)
{
    if (position < 0) {
        return (uint32_t)(-(position + 1)) + 1;
    }

    return (uint32_t)position;
}

static uint8_t ZDT_DirFromPosition(int32_t position)
{
    return (position >= 0) ? 0 : 1;
}

void ZDT_Motor_ResetZero(uint8_t addr)
{
    Emm_V5_Reset_CurPos_To_Zero(addr);
}

void ZDT_Motor_SetPosition(uint8_t addr, int32_t position, uint16_t rpm, uint8_t acc)
{
    Emm_V5_Pos_Control(addr, ZDT_DirFromPosition(position), rpm, acc,
        ZDT_AbsPosition(position), 1, false);
}

void ZDT_Motor_SetRelativePosition(uint8_t addr, int32_t distance, uint16_t rpm, uint8_t acc)
{
    Emm_V5_Pos_Control(addr, ZDT_DirFromPosition(distance), rpm, acc,
        ZDT_AbsPosition(distance), 0, false);
}


void ZDT_Motor_SetSpeed(uint8_t addr, uint8_t dir, uint16_t rpm, uint8_t acc)
{
    if (rpm == 0) {
        ZDT_Motor_Stop(addr);
        return;
    }

    Emm_V5_Vel_Control(addr, dir, rpm, acc, false);
}

void ZDT_Motor_Stop(uint8_t addr)
{
    Emm_V5_Stop_Now(addr, false);
}

void ZDT_Motor_SetPwmLike(uint8_t addr, int pwm, uint8_t invert)
{
    uint16_t rpm = ZDT_PwmToRpm(pwm);

    if (rpm == 0) {
        ZDT_Motor_Stop(addr);
    } else {
        ZDT_Motor_SetSpeed(addr, ZDT_DirFromPwm(pwm, invert), rpm, ZDT_DEFAULT_ACC);
    }
}

void ZDT_Motor_SetTwoPwmLike(int left_pwm, int right_pwm)
{
    ZDT_Motor_SetPwmLike(ZDT_LEFT_ADDR, left_pwm, ZDT_LEFT_DIR_INVERT);
    ZDT_Motor_SetPwmLike(ZDT_RIGHT_ADDR, right_pwm, ZDT_RIGHT_DIR_INVERT);
}
