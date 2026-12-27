#include "menu.h"
#include "key.h"
#include "OLED.h"
#include "font.h"

#define MENU_FIRST_QUESTION 2
#define MENU_QUESTION_COUNT 5
#define MENU_VISIBLE_ROWS   4
#define MENU_BACK_HOLD_MS   1500U

static uint8_t menu_back_armed;
static uint32_t menu_back_start;

static uint8_t Menu_GetKeyState(void)
{
    uint8_t state = 0;

    if (key0 != 0) state |= 0x01;
    if (key1 != 0) state |= 0x02;
    if (key2 != 0) state |= 0x04;
    return state;
}

static void Menu_DrawQuestionList(uint8_t selected, uint8_t key_state)
{
    uint8_t row;
    uint8_t first_visible;
    char question[] = "Q2";
    char state[] = "S:111";

    first_visible = (selected < MENU_VISIBLE_ROWS) ? 0 :
                    (selected - MENU_VISIBLE_ROWS + 1);

    OLED_NewFrame();
    for (row = 0; row < MENU_VISIBLE_ROWS; row++) {
        uint8_t question_index = first_visible + row;

        if (question_index >= MENU_QUESTION_COUNT) {
            break;
        }

        question[1] = '0' + MENU_FIRST_QUESTION + question_index;
        OLED_PrintASCIIString(0, row * 16,
                              (question_index == selected) ? ">" : " ",
                              &afont16x8, OLED_COLOR_NORMAL);
        OLED_PrintASCIIString(16, row * 16, question,
                              &afont16x8, OLED_COLOR_NORMAL);
        if (row == 0) {
            state[2] = (key_state & 0x01) ? '1' : '0';
            state[3] = (key_state & 0x02) ? '1' : '0';
            state[4] = (key_state & 0x04) ? '1' : '0';
            OLED_PrintASCIIString(48, 0, state,
                                  &afont16x8, OLED_COLOR_NORMAL);
        }
    }
    OLED_ShowFramePages(0, 8);
}

int Menu_SelectQuestion(void)
{
    uint8_t selected = 0;
    uint8_t redraw = 1;
    uint8_t key_down = 0;
    uint8_t wait_for_key_release = 1;
    uint8_t displayed_key_state = 0xFF;
    uint8_t key;
    uint8_t key_state;

    while (1) {
        OLED_Task();

        key_state = Menu_GetKeyState();
        if (key_state != displayed_key_state) {
            displayed_key_state = key_state;
            redraw = 1;
        }

        if (redraw && !OLED_IsBusy()) {
            Menu_DrawQuestionList(selected, key_state);
            redraw = 0;
        }

        if (wait_for_key_release) {
            if (key_state == 0x07) {
                wait_for_key_release = 0;
            }
            continue;
        }

        key = Get_Key_Value();
        if (key_state == 0x07) {
            key_down = 0;
        }
        if (key == 0 || key_down) {
            continue;
        }
        key_down = 1;

        if (key == 1 && key_state == 0x06) {
            return MENU_FIRST_QUESTION + selected;
        }
        if (key == 2 && selected > 0) {
            selected--;
            redraw = 1;
        }
        if (key == 3 && selected < (MENU_QUESTION_COUNT - 1)) {
            selected++;
            redraw = 1;
        }
    }
}

int Menu_SelectRoute(void)
{
    int question = Menu_SelectQuestion();

    return (question == 2) ? 1 : 2;
}

void Menu_ResetBackRequest(void)
{
    menu_back_armed = 0;
    menu_back_start = 0;
}

uint8_t Menu_BackRequested(uint32_t now)
{
    uint8_t key_state = Menu_GetKeyState();

    if (!menu_back_armed) {
        if (key_state == 0x07) {
            menu_back_armed = 1;
        }
        return 0;
    }

    if (key_state != 0x06) {
        menu_back_start = 0;
        return 0;
    }

    if (menu_back_start == 0) {
        menu_back_start = now;
        return 0;
    }

    return (now - menu_back_start >= MENU_BACK_HOLD_MS);
}
