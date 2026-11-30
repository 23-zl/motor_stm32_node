#ifndef __OLED_H
#define __OLED_H

#include "main.h"
#include "i2c.h"

void OLED_Init(void);
void OLED_Clear(void);
void OLED_ShowChar(uint8_t x, uint8_t y, uint8_t chr, uint8_t size);
void OLED_ShowString(uint8_t x, uint8_t y, const char *str, uint8_t size);
/* temp_x10：温度×10（如 275 = 27.5℃）；mg_x/y/z：交流 RMS，单位 mg */
void OLED_Update(int16_t temp_x10, uint16_t mg_x, uint16_t mg_y, uint16_t mg_z,
                 uint8_t spin, uint8_t valid);

#endif
