#include "pid.h"
#include "board.h"
extern float Kp, Ki, Kd;           /* ç›´æŽ¥ä½¿ç”¨å¤–éƒ¨ç³»æ•° */

float err = 0;                     /* æ­¤æ¬¡è¯¯å·® */
float last_err = 0;                /* ä¸Šæ¬¡è¯¯å·® */
float err_sum = 0;                 /* ç§¯åˆ†ç´¯è®¡ */
float err_difference = 0;          /* å¾®åˆ†çš„å·®ï¿?*/
float filtered_velocity_l = 0;
float filtered_velocity_r = 0;
float velocity_alpha = 0.3f;       /* é€Ÿåº¦æ»¤æ³¢ç³»æ•° */

/* ==================== é€Ÿåº¦çŽ¯ï¼Œå·¦è½® ==================== */
float VKp_l = 200.0f, VKi_l = 30.0f, VKd_l = 0;      /* é€Ÿåº¦çŽ¯ç³»ï¿?*/
float velocity_sum_l = 0;          /* é€Ÿåº¦çš„ç´¯ï¿?*/
float last_velocity_err_l = 0;     /* ä¸Šä¸€æ¬¡çš„é€Ÿåº¦è¯¯å·® */
float velocity_err_l = 0;          /* é€Ÿåº¦è¯¯å·® */
float velocity__difference_l = 0;

/* é€Ÿåº¦ï¿?PIDï¼ˆå¢žé‡å¼ï¼Œå·¦è½®ï¼‰ */
float velocity_PID_value_l(float measure, float calcu)
{
    if (fabs(calcu) < 2.0f) {
        velocity_sum_l = 0;        /* é€Ÿåº¦å¤ªä½Žï¼Œæ¸…ç§¯åˆ† */
    }
    filtered_velocity_l = velocity_alpha * calcu + (1 - velocity_alpha) * filtered_velocity_l;
    velocity_err_l = measure - filtered_velocity_l;       /* ç›®æ ‡ï¿?- å®žé™…ï¿?*/
    velocity_sum_l += velocity_err_l;                     /* é€Ÿåº¦çš„ç´¯ï¿?*/
    velocity__difference_l = velocity_err_l - last_velocity_err_l;

    velocity_sum_l = I_xianfu(3000, velocity_sum_l);      /* ç§¯åˆ†é™å¹… */

    last_velocity_err_l = velocity_err_l;                 /* æ­¤æ¬¡é€Ÿåº¦è®°å½•ï¿?ä¸Šæ¬¡é€Ÿåº¦" */

    return VKp_l * velocity_err_l + VKi_l * velocity_sum_l + VKd_l * velocity__difference_l;
}


/* ==================== é€Ÿåº¦çŽ¯ï¼Œå³è½® ==================== */
float VKp_r = 200.0f, VKi_r = 30.0f, VKd_r = 0;      /* é€Ÿåº¦çŽ¯ç³»ï¿?*/
float velocity_sum_r = 0;          /* é€Ÿåº¦çš„ç´¯ï¿?*/
float last_velocity_err_r = 0;     /* ä¸Šä¸€æ¬¡çš„é€Ÿåº¦è¯¯å·® */
float velocity_err_r = 0;          /* é€Ÿåº¦è¯¯å·® */
float velocity__difference_r = 0;

/* é€Ÿåº¦ï¿?PIDï¼ˆå¢žé‡å¼ï¼Œå³è½®ï¼‰ */
float velocity_PID_value_r(float measure, float calcu)
{
    if (fabs(calcu) < 2.0f) {
        velocity_sum_r = 0;        /* é€Ÿåº¦å¤ªä½Žï¼Œæ¸…ç§¯åˆ† */
    }
    filtered_velocity_r = velocity_alpha * calcu + (1 - velocity_alpha) * filtered_velocity_r;
    velocity_err_r = measure - filtered_velocity_r;       /* ç›®æ ‡ï¿?- å®žé™…ï¿?*/
    velocity_sum_r += velocity_err_r;                     /* é€Ÿåº¦çš„ç´¯ï¿?*/
    velocity__difference_r = velocity_err_r - last_velocity_err_r;

    velocity_sum_r = I_xianfu(3000, velocity_sum_r);      /* ç§¯åˆ†é™å¹… */

    last_velocity_err_r = velocity_err_r;                 /* æ­¤æ¬¡é€Ÿåº¦è®°å½•ï¿?ä¸Šæ¬¡é€Ÿåº¦" */

    return VKp_r * velocity_err_r + VKi_r * velocity_sum_r + VKd_r * velocity__difference_r;
}


/* ==================== å¾ªè¿¹ï¼ˆä½ç½®å¼ï¿?=================== */
float place_Kp = 1200.0f, place_Ki = 5.0f, place_Kd = 1000.0f;
float place_err = 0;
float place_last_err = 0;
float place_err_sum = 0;
float place_err_difference = 0;

#define PLACE_MAX_OUTPUT   7000
#define PLACE_INTEGRAL_LIMIT 30

static uint32_t exit_turn_time = 0;
static uint8_t just_exit_turn = 0;

extern uint32_t uwTick;
extern float xun;

/* å¾ªè¿¹ PID è®¡ç®—å‡½æ•° */
float place_PID_value(float measure, float calcu)
{
    place_err = measure - calcu;

    if (fabs(place_err) < 0.15f) {
        place_err_sum = 0;
        place_last_err = 0;
        return 0;
    }

    /* åŸºäºŽè¯¯å·®åˆ†æ®µä¼˜åŒ–å‚æ•° */
    float Kp_active = place_Kp;
    float Kd_active = place_Kd;

    if (fabs(place_err) > 1.5f) {
        /* å¤§åå·®ï¼šå¿«é€Ÿå›žï¿?*/
        Kp_active = place_Kp * 2.0f;
        Kd_active = place_Kd * 6.0f;
    }
    else if (fabs(place_err) > 0.8f) {
        /* ä¸­åï¿?*/
        Kp_active = place_Kp * 1.0f;
        Kd_active = place_Kd * 4.0f;
    }
    else if (fabs(place_err) > 0.3f) {
        /* å¼¯é“/åœ†æ»‘åŒºåŸŸï¼Œé™ï¿?Kp é˜²æ­¢éœ‡è¡ */
        Kp_active = place_Kp * 0.8f;
        Kd_active = place_Kd * 3.0f;
    }
    else {
        /* å°è¯¯å·®ï¼Œæ›´å° Kp é˜²æŠ–ï¿?*/
        Kp_active = place_Kp * 0.3f;
        Kd_active = place_Kd * 2.5f;
    }

    /* ç§¯åˆ†åªåœ¨ä¸­ç­‰åå·®åŒºåŸŸç´¯ç§¯ */
    if (fabs(place_err) < 3.0f && fabs(place_err) > 0.2f) {
        place_err_sum += place_err;
    } else if (fabs(place_err) <= 0.2f) {
        place_err_sum *= 0.99f;
    } else {
        place_err_sum = 0;
    }

    if (place_err_sum > PLACE_INTEGRAL_LIMIT)
        place_err_sum = PLACE_INTEGRAL_LIMIT;
    if (place_err_sum < -PLACE_INTEGRAL_LIMIT)
        place_err_sum = -PLACE_INTEGRAL_LIMIT;

    place_err_difference = place_err - place_last_err;
    place_last_err = place_err;

    float output = Kp_active * place_err +
                   place_Ki * place_err_sum +
                   Kd_active * place_err_difference;

    /* è¾“å‡ºé™å¹…ï¼Œå¼¯é“é€‚å½“æ”¾å®½ */
    if (fabs(place_err) < 0.5f) {
        if (output > 2000) output = 2000;
        if (output < -2000) output = -2000;
    }
    else if (fabs(place_err) < 1.5f) {
        if (output > 4000) output = 4000;
        if (output < -4000) output = -4000;
    }

    if (output > PLACE_MAX_OUTPUT) output = PLACE_MAX_OUTPUT;
    if (output < -PLACE_MAX_OUTPUT) output = -PLACE_MAX_OUTPUT;

    return output;
}


/* ==================== è§’åº¦ï¿?==================== */
float angle_Kp = 400.0f, angle_Ki = 0, angle_Kd = 50.0f;
float angle_err;
float angle_last_err = 0;
float angle_err_sum = 0;
float angle_err_difference;
float angle_err_filtered = 0;       /* æ»¤æ³¢åŽè¯¯ï¿?*/
float angle_last_err_filtered = 0;

/* æ»¤æ³¢ç³»æ•° */
#define ANGLE_FILTER_ALPHA 1.0f    /* 1.0=å…³æ»¤ï¿?*/

/* è§’åº¦çš„é™å¹…ï¿½?*/
#define ANGLE_INTEGRAL_LIMIT   300.0f
#define ANGLE_OUTPUT_LIMIT    15000.0f
#define ANGLE_DEADZONE         2.0f
#define ANGLE_INTEGRAL_SEP     30.0f

/* è§’åº¦ PIDï¼ˆå¸¦æ»¤æ³¢ã€å˜é€Ÿç§¯åˆ†ã€ç§¯åˆ†åˆ†ç¦»ã€è¾“å‡ºé™å¹…ï¼‰ */
float angle_PID_value(float measure, float calcu)
{
    /* è®¡ç®—åŽŸå§‹è¯¯å·®ï¼ˆé€‰æ‹©æœ€çŸ­è·¯å¾„ï¼‰ */
    float raw_err = measure - calcu;
    if (raw_err > 180.0f) raw_err -= 360.0f;
    if (raw_err < -180.0f) raw_err += 360.0f;

    /* ä¸€é˜¶ä½Žé€šæ»¤ï¿?*/
    angle_err_filtered = ANGLE_FILTER_ALPHA * raw_err +
                         (1 - ANGLE_FILTER_ALPHA) * angle_err_filtered;
    angle_err = angle_err_filtered;

    /* è¯¯å·®å¾ˆå°æ—¶ç›´æŽ¥åœæ­¢è¾“ï¿?*/
    if (fabs(angle_err) < ANGLE_DEADZONE) {
        angle_err_sum = 0;
        angle_last_err = angle_err;
        return 0;
    }

    /* ç§¯åˆ†åˆ†ç¦»ï¼šè¯¯å·®å¤§æ—¶ä¸ç§¯åˆ†ï¼Œé¿å…é¥±ï¿?*/
    if (fabs(angle_err) < ANGLE_INTEGRAL_SEP) {
        angle_err_sum += angle_err;
        /* ç§¯åˆ†é™å¹… */
        if (angle_err_sum > ANGLE_INTEGRAL_LIMIT)
            angle_err_sum = ANGLE_INTEGRAL_LIMIT;
        if (angle_err_sum < -ANGLE_INTEGRAL_LIMIT)
            angle_err_sum = -ANGLE_INTEGRAL_LIMIT;
    } else {
        angle_err_sum = 0;
    }

    /* å¾®åˆ†ï¼ˆä½¿ç”¨æ»¤æ³¢åŽè¯¯å·®ï¿?*/
    angle_err_difference = angle_err - angle_last_err;
    angle_last_err = angle_err;

    /* PID è®¡ç®— */
    float output = angle_Kp * angle_err +
                   angle_Ki * angle_err_sum +
                   angle_Kd * angle_err_difference;

    /* è¾“å‡ºé™å¹… */
    if (output > ANGLE_OUTPUT_LIMIT) output = ANGLE_OUTPUT_LIMIT;
    if (output < -ANGLE_OUTPUT_LIMIT) output = -ANGLE_OUTPUT_LIMIT;

    return output;
}

/* è½¬è§’å®ŒæˆåŽï¼Œé‡ç½®è§’åº¦ PID çŠ¶ï¿½?*/
void angle_PID_reset(void)
{
    angle_err_sum = 0;
    angle_last_err = 0;
    angle_err = 0;
    angle_err_difference = 0;
}

/* I é™å¹…å‡½æ•° */
/* ==================== Ð¡ÇòÆ½ºâ¿ØÖÆ£ºÎ»ÖÃ»· + ËÙ¶È»· ====================
 * K230 ·¢À´µÄÊÇÐ¡ÇòÏà¶Ô¹ìµÀÖÐÐÄµÄÎ»ÖÃ£¬µ¥Î» cm¡£
 * ±¾¿ØÖÆº¯ÊýÖ±½ÓÊä³ö ZDT ËÙ¶ÈÄ£Ê½ÃüÁî£¬µ¥Î»½üËÆÎª RPM£¬Õý¸ººÅ¶ÔÓ¦ ZDT Êµ¼Ê·½Ïò¡£
 *
 * ¿ØÖÆË¼Ïë£º
 * 1. Î»ÖÃ»·£ºerr = target - position£¬ÈÃÐ¡ÇòÍùÄ¿±êµãÔË¶¯¡£
 * 2. ËÙ¶È»·£º-Kd * velocity£¬µ±Ð¡ÇòÔË¶¯¹ý¿ìÊ±ÌáÇ°ÊÕÁ¦/·´ÏòÉ²³µ¡£
 * 3. ²»Ð´ËÀÄ³¸öÎ»ÖÃÇø¼äµÄ¹Ì¶¨ËÙ¶È£¬Ö»±£ÁôÊä³öÏÞ·ù×÷Îªµç»ú±£»¤¡£
 *
 * µ±Ç°Êµ²â·½Ïò£ºÐ¡ÇòÔÚÕýÊý²àÊ±£¬ZDT ÐèÒªÊä³ö¸ºËÙ¶È£»
 * Òò´Ë err = 0 - ÕýÊý Îª¸º£¬Kp * err »á×ÔÈ»µÃµ½¸ºËÙ¶ÈÃüÁî¡£
 */
float balance_Kp = 0.25f;             /* Î»ÖÃ»·±ÈÀý£ºÔ½´ó£¬»ØÖÐÐÄÔ½»ý¼« */
float balance_Ki = 0.02f;            /* »ý·Ö»·£º²¹³¥Ä¦²ÁºÍ»ú¹¹¼äÏ¶Ôì³ÉµÄ¾²²î */
float balance_Kd = 1.0f;             /* Ð¡ÇòËÙ¶È×èÄá£ºÔ½´ó£¬Ô½ÌáÇ°ÊÕÁ¦ */
float balance_err = 0.0f;
float balance_last_err = 0.0f;
float balance_err_sum = 0.0f;
float balance_err_difference = 0.0f;

#define BALANCE_OUTPUT_LIMIT       12.0f   /* ZDT ×î´óËÙ¶È±£»¤£¬µ¥Î» RPM */
#define BALANCE_INTEGRAL_LIMIT     15.0f   /* »ý·ÖÏÞ·ù£¬·ÀÖ¹³¤ÆÚÀÛ»ýºó³å¹ýÍ· */
#define BALANCE_INTEGRAL_LEAK       0.98f  /* »ý·ÖÐ¹·Å£¬±ÜÃâÄ¦²Á¿¨×¡Ê±³ÖÐø±ï¾¢ */

float balance_PD_speed_value(float target_cm, float ball_position_cm, float ball_velocity_cm)
{
    float output;

    /* Î»ÖÃÎó²î£ºÄ¿±êµã - µ±Ç°µã¡£Ä¿±êÎª 0 Ê±£¬ÕýÊý²àÎó²îÎª¸º¡£ */
    balance_err = target_cm - ball_position_cm;

    /* ¹ìµÀ×Ü³¤Ô¼ 25cm£¬Õý³£Î»ÖÃ·¶Î§Ô¼ -12.5cm ~ +12.5cm£¬Òì³£ÖµÏÈ¼Ð×¡¡£ */
    if (balance_err > 12.5f) balance_err = 12.5f;
    if (balance_err < -12.5f) balance_err = -12.5f;

    /*
     * ´øÐ¹·ÅµÄ»ý·ÖÏî£ºÈÔÈ»Á¬Ðø»ý·Ö£¬µ«Ã¿´Î±£Áô 98%£¬±ÜÃâ¾²Ä¦²Á¿¨×¡Ê±Ô½ÔÜÔ½ÃÍ¡£
     * ËüÖ»¸ºÔðÂýÂýÏû³ý¾²²î£¬²»Ó¦¸Ã³ÉÎª°ÑÐ¡Çò´ò·ÉµÄÖ÷ÒªÁ¦Á¿¡£
     */
    balance_err_sum = balance_err_sum * BALANCE_INTEGRAL_LEAK + balance_err;
    balance_err_sum = I_xianfu(BALANCE_INTEGRAL_LIMIT, balance_err_sum);

    /*
     * ºã¶¨¶¯Ì¬ PID£º
     * P ¸ºÔð°ÑÐ¡ÇòÀ­ÏòÄ¿±êµã£»I ÂýÂýÏû³ý¾²²î£»D µÖÏûÐ¡ÇòÒÑÓÐËÙ¶È£¬ÊµÏÖÌáÇ°ÊÕÁ¦¡£
     */
    output = balance_Kp * balance_err +
             balance_Ki * balance_err_sum +
             balance_Kd * ball_velocity_cm;

    return I_xianfu(BALANCE_OUTPUT_LIMIT, output);
}

/* ¾É½Ó¿Ú±£Áô¸øÆäËû´úÂëµ÷ÓÃ£»µ±Ç° jb=3 Æ½ºâÊ¹ÓÃ balance_PD_speed_value¡£ */
float balance_PID_value(float target_cm, float ball_position_cm)
{
    return balance_PD_speed_value(target_cm, ball_position_cm, 0.0f);
}

void balance_PID_reset(void)
{
    balance_err = 0.0f;
    balance_last_err = 0.0f;
    balance_err_sum = 0.0f;
    balance_err_difference = 0.0f;
}
float I_xianfu(float max, float now)
{
    if (now > max)  now =  max;
    if (now < -max) now = -max;
    return now;
}
