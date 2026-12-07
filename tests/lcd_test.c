/* SPDX-License-Identifier: MPL-2.0
 * Copyright (C) 2026 Kerem Kilic (Ellic Studio) */
/* Exercise the real panel protocol with a recording SPI transport. */
#include <assert.h>
#include <stdint.h>
#include <stdio.h>
#include <string.h>
#include "fm1_lcd_hw.h"
#include "fm1_time.h"

struct event { uint32_t n; uint8_t data[480]; };
static struct event events[1024];
static uint32_t count, waits, selects, deselects, init_calls, baud, delay_ms, fail_wait, spi_offs;
static int selected;
static void record(const void *data, uint32_t n)
{
    assert(count < 1024 && n <= 480);
    events[count].n = n;
    memcpy(events[count++].data, data, n);
    selected = 1;
    selects++;
}
static void command(uint8_t c) { record(&c, 1); }
static int wait_done(void) { return ++waits == fail_wait ? -1 : 0; }
static void deselect(void) { assert(selected); selected = 0; deselects++; }
static void init(void) { init_calls++; }
static void spi_off(void) { assert(!selected); spi_offs++; }
static void set_baud(uint32_t b) { baud = b; }
static void delay(uint32_t ms) { delay_ms += ms; }
#define fm1_lcd_send_cmd command
#define fm1_lcd_send_data record
#define fm1_lcd_wait wait_done
#define fm1_lcd_deselect deselect
#define fm1_lcd_hw_init init
#define fm1_lcd_spi_off spi_off
#define fm1_lcd_baud set_baud
#define fm1_delay_ms delay
#include "fm1_lcd.h"

static void reset(void)
{
    count = waits = selects = deselects = fail_wait = spi_offs = 0;
    selected = 0;
}
static void expect(uint32_t at, const uint8_t *bytes, uint32_t n)
{
    assert(at < count && events[at].n == n && !memcmp(events[at].data, bytes, n));
}
int main(void)
{
    /* M-VAVE's sequence as its V15 firmware sends it (and fm1_open's display_setup), written out here apart from
     * fm1_lcd_init.h's table: reset, display off, sleep out, porch, gate, VCOM, the supplies, 60 Hz, both gammas,
     * MADCTL, RGB565, one data line, brightness, IPS inversion, normal mode; then display on. */
    static const uint8_t wire[] = {
        0x01, 0x28, 0x11,
        0xB2, 0x0C, 0x0C, 0x0C, 0x00, 0x33, 0xB7, 0x56, 0xBB, 0x18, 0xC0, 0x2C, 0xC2, 0x01, 0xC3, 0x1F, 0xC4, 0x20,
        0xC6, 0x0F, 0xD0, 0xA6, 0xA1,
        0xE0, 0xD0, 0x0D, 0x14, 0x0B, 0x0B, 0x07, 0x3A, 0x44, 0x50, 0x08, 0x13, 0x13, 0x2D, 0x32,
        0xE1, 0xD0, 0x0D, 0x14, 0x0B, 0x0B, 0x07, 0x3A, 0x44, 0x50, 0x08, 0x13, 0x13, 0x2D, 0x32,
        0x36, 0x00, 0x3A, 0x55, 0xE7, 0x00, 0x51, 0xFF, 0x21, 0x13, 0x29,
    };
    static const uint16_t pixels[] = { 0xF800, 0x07E0, 0x001F, 0xFFFF };
    uint8_t sent[sizeof wire];
    uint32_t i, k = 0, init_count;
    assert(fm1_lcd_init() == 0);
    assert(init_calls == 1 && baud == 4 && delay_ms == 50 + 150 + 100 + 120);
    for (i = 0; i < count; i++) {                   /* the bytes sent, in order */
        assert(k + events[i].n <= sizeof sent);
        memcpy(sent + k, events[i].data, events[i].n);
        k += events[i].n;
    }
    assert(k == sizeof wire && !memcmp(sent, wire, sizeof wire));
    for (i = 0, k = 0; i < sizeof FM1_LCD_INIT; i += 2u + FM1_LCD_INIT[i + 1u]) {   /* each command its own transfer */
        const uint8_t *c = &FM1_LCD_INIT[i];
        assert(i + 2u + c[1] <= sizeof FM1_LCD_INIT && c[1] <= 14u);    /* (the stream ends on a record's end) */
        if (c[0] == FM1_LCD_INIT_WAIT) {
            assert(c[1] == 1u);
            continue;
        }
        expect(k++, &c[0], 1);
        if (c[1])
            expect(k++, c + 2, c[1]);
    }
    assert(i == sizeof FM1_LCD_INIT);
    expect(k++, (uint8_t[]){ 0x29 }, 1);
    assert(count == k);
    init_count = count;
    assert(!selected && selects == deselects);
    reset();
    assert(fm1_lcd_blit(238, 238, 2, 2, pixels, 4) == 0);
    assert(count == 7);
    expect(0, (uint8_t[]){ 0x2A }, 1);
    expect(1, (uint8_t[]){ 0, 238, 0, 239 }, 4);
    expect(2, (uint8_t[]){ 0x2B }, 1);
    expect(3, (uint8_t[]){ 0, 238, 0, 239 }, 4);
    expect(4, (uint8_t[]){ 0x2C }, 1);
    expect(5, (uint8_t[]){ 0xF8, 0, 0x07, 0xE0 }, 4);
    expect(6, (uint8_t[]){ 0, 0x1F, 0xFF, 0xFF }, 4);
    reset();
    assert(fm1_lcd_fill_rect(0, 0, 240, 240, 0x1234) == 0);
    assert(count == 245);
    for (i = 0; i < 480; i += 2) {
        assert(events[244].data[i] == 0x12);
        assert(events[244].data[i + 1] == 0x34);
    }
    reset();
    assert(fm1_lcd_fill_rect(239, 239, 1, 1, 0x001F) == 0);
    expect(5, (uint8_t[]){ 0, 0x1F }, 2);
    reset();
    assert(fm1_lcd_fill_rect(0, 0, 0, UINT32_MAX, 0) == 0);
    assert(fm1_lcd_blit(0, 0, 0, 1, 0, 0) == 0);
    assert(fm1_lcd_fill_rect(239, 0, 2, 1, 0) == -2);
    assert(fm1_lcd_fill_rect(0, 240, 1, 1, 0) == -2);
    assert(fm1_lcd_fill_rect(UINT32_MAX, 0, 2, 1, 0) == -2);
    assert(fm1_lcd_fill_rect(0, 0, UINT32_MAX, 1, 0) == -2);
    assert(fm1_lcd_blit(0, 0, 2, 2, pixels, 3) == -2);
    assert(fm1_lcd_blit(0, 0, 1, 1, 0, 1) == -2);
    assert(count == 0);
    /* Each command, argument and pixel completion can fail. No later transfer
     * is issued and CS is released even if the failing transfer is a row. */
    for (i = 1; i <= 7; i++) {
        reset(); fail_wait = i;
        assert(fm1_lcd_blit(0, 0, 2, 2, pixels, 4) == -1);
        assert(count == i && !selected && selects == deselects && spi_offs == 1); /* SPI off after the timeout */
    }
    for (i = 1; i <= init_count; i++) {
        reset(); fail_wait = i;
        assert(fm1_lcd_init() == -1);
        assert(count == i && !selected && spi_offs == 1);
    }
    puts("LCD: init (M-VAVE's panel setup), bounds, RGB565 wire bytes, full frame and timeout checks passed");
    return 0;
}
