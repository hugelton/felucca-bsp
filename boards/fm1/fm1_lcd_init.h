/* SPDX-License-Identifier: MPL-2.0
 * Copyright (C) 2026 Drew Robinson */
/* The FM-1 panel's setup: the ST7789V's whole setup after the reset, as M-VAVE's own firmware sends it to every FM-1,
 * in its order (V15; the same bytes as fm1_open's display_setup and this repository's Pocket AMP table): porch, gate,
 * VCOM, the supplies, 60 Hz, both gamma curves, then colour format, scan direction and IPS inversion. Newer FM-1s
 * (the FM-1 / M-VAVE logo under the screen) show washed-out colours, reds as pale yellow or a blank screen with the
 * power-on voltage and gamma; the first FM-1s look the same either way. Found by Jake Handy (h1 0.3.1); in Felucca
 * 1.8.4 (Leo Kuroshita and foomatic) and fm1-base's lcd_panel (henri, Charles Vestal).
 *
 * Each record: command, data length, data. FM1_LCD_INIT_DELAY marks a wait of len ms. Display-on (0x29) is not in
 * the table: send it once the first frame is drawn. fm1_lcd.h's fm1_lcd_init and the update loader's screen
 * (loader/ldr_screen.c) both send it; each copies a record's data to RAM first (the SPI DMA reads RAM only). */
#pragma once
#include <stdint.h>

#define FM1_LCD_INIT_DELAY 0xFFu

typedef struct {
    uint8_t cmd, len;
    uint8_t data[14];
} fm1_lcd_init_t;

static const fm1_lcd_init_t FM1_LCD_INIT[] = {
    { 0x01, 0, { 0 } },                                     /* software reset */
    { FM1_LCD_INIT_DELAY, 150, { 0 } },
    { 0x28, 0, { 0 } },                                     /* display off */
    { FM1_LCD_INIT_DELAY, 100, { 0 } },
    { 0x11, 0, { 0 } },                                     /* sleep out */
    { FM1_LCD_INIT_DELAY, 120, { 0 } },
    { 0xB2, 5, { 0x0C, 0x0C, 0x0C, 0x00, 0x33 } },          /* porch */
    { 0xB7, 1, { 0x56 } },                                  /* gate voltages */
    { 0xBB, 1, { 0x18 } },                                  /* VCOM */
    { 0xC0, 1, { 0x2C } },
    { 0xC2, 1, { 0x01 } },
    { 0xC3, 1, { 0x1F } },
    { 0xC4, 1, { 0x20 } },
    { 0xC6, 1, { 0x0F } },                                  /* 60 Hz */
    { 0xD0, 2, { 0xA6, 0xA1 } },
    { 0xE0, 14, { 0xD0, 0x0D, 0x14, 0x0B, 0x0B, 0x07, 0x3A, 0x44, 0x50, 0x08, 0x13, 0x13, 0x2D, 0x32 } },
    { 0xE1, 14, { 0xD0, 0x0D, 0x14, 0x0B, 0x0B, 0x07, 0x3A, 0x44, 0x50, 0x08, 0x13, 0x13, 0x2D, 0x32 } },
    { 0x36, 1, { 0x00 } },                                  /* MADCTL: top-left origin, RGB order */
    { 0x3A, 1, { 0x55 } },                                  /* RGB565 */
    { 0xE7, 1, { 0x00 } },                                  /* one data line */
    { 0x51, 1, { 0xFF } },                                  /* brightness */
    { 0x21, 0, { 0 } },                                     /* IPS inversion */
    { 0x13, 0, { 0 } },                                     /* normal mode */
};
