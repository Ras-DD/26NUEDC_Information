#ifndef __MENU_H
#define __MENU_H

#include <stdint.h>

int Menu_SelectQuestion(void);
int Menu_SelectRoute(void);
void Menu_ResetBackRequest(void);
uint8_t Menu_BackRequested(uint32_t now);
#endif
