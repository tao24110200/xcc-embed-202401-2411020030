/**
  ******************************************************************************
  * @file    lcd.h
  * @brief   Generic 16-bit FSMC parallel LCD driver (320x240 landscape) for the
  *          UMT experiment. Pin/FSMC mapping is centralized in macros below so
  *          it can be adapted to the actual board wiring.
  ******************************************************************************
  */
#ifndef __LCD_H
#define __LCD_H

#ifdef __cplusplus
extern "C" {
#endif

#include "stm32f4xx_hal.h"

/* ---------------- color definitions (RGB565) -------------------------------- */
#define LCD_COLOR_WHITE     0xFFFFu
#define LCD_COLOR_BLACK     0x0000u
#define LCD_COLOR_BLUE      0x001Fu
#define LCD_COLOR_RED       0xF800u
#define LCD_COLOR_GREEN     0x07E0u
#define LCD_COLOR_YELLOW    0xFFE0u

/* ---------------- FSMC mapping (adapt to board if needed) ------------------- */
/* NE1 -> 0x60000000; A16 used as RS (register select) in 8080 mode.
   LCD_CMD = base + 0 (RS=0), LCD_DATA = base + (1<<17) (RS=1, A16 high).      */
#define LCD_FSMC_BASE       0x60000000u
#define LCD_REG_ADDR        (*(volatile uint16_t *)(LCD_FSMC_BASE))
#define LCD_DATA_ADDR       (*(volatile uint16_t *)(LCD_FSMC_BASE + (1u << 17)))

/* ---------------- API -------------------------------------------------------- */
void     LCD_Init(void);
void     LCD_Clear(uint16_t color);
void     LCD_Fill(uint16_t x0, uint16_t y0, uint16_t x1, uint16_t y1, uint16_t color);
void     LCD_DrawChar(uint16_t x, uint16_t y, char ch, uint16_t fc, uint16_t bc, uint8_t size);
void     LCD_ShowString(uint16_t x, uint16_t y, const char *str, uint16_t fc, uint16_t bc, uint8_t size);
uint16_t LCD_GetWidth(void);
uint16_t LCD_GetHeight(void);
void     LCD_DisplayOn(void);

#ifdef __cplusplus
}
#endif

#endif /* __LCD_H */
