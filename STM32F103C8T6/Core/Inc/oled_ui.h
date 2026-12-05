#ifndef OLED_UI_H
#define OLED_UI_H
#include <stdint.h>
void oled_init(void);
void oled_clear(void);
void oled_text(uint8_t row, const char *text);
void oled_poll(void);
int oled_ready(void);
#endif
