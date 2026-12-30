/* SPDX-License-Identifier: MPL-2.0 */
/* The update loader's lights: the note keys fill from F3 to G5 with the bar and stay lit, the key at the front growing
 * brighter in LDR_LED_STEPS steps; dark at 0%. The loader left the LED matrix as the reset found it: its
 * shift registers' lines undriven, the keys and buttons flickered.
 *
 * Interrupts are off here, so no timer scans the matrix: ldr_leds_tick lights the next column each FM1_LED_TICK_US,
 * called from the loader's polls, between the pieces it reads and draws, in its CRCs and while the flash is busy
 * (FL_WAIT_HOOK). A column a gap left on too long stays dark for as long afterwards, so it does not flash.
 * It writes ports A and H only and returns at once between columns. Part of loader.c's single unit. */
#ifndef LDR_LEDS_TEST                               /* (tests/ldr_leds_test.c brings a model of the pins) */
#include "../boards/fm1/fm1_input.h"
#endif

#define LDR_LED_KEYS 27u                            /* note keys, ids 14 (F3) .. 40 (G5) */
#define LDR_LED_STEPS 8u                            /* the front key: lit 1 .. 7 frames in 8 (~114 Hz at the least) */

static uint32_t led_at;                             /* the fill, in steps: 0 dark .. LDR_LED_KEYS * LDR_LED_STEPS */
static uint32_t led_t0, led_col, led_acc;           /* the last column's time, the column, the front key's sum */
static uint8_t led_rows[FM1_NCOL], led_front[FM1_NCOL];   /* row bits: the lit keys, the front one */
static uint32_t led_owed[FM1_NCOL];                 /* a column's time on beyond its turn, to give back */
static uint8_t led_front_on;                        /* the front key lit this frame */
static uint8_t led_on;                              /* the column now has a key lit */

static void ldr_leds_init(void)                     /* the pins driven, every LED dark */
{
    fm1_input_init();
}

static void ldr_leds_progress(uint32_t done, uint32_t total)   /* only onwards, as the bar */
{
    uint32_t at, r, c;
    if (!total)
        return;
    at = done >= total ? LDR_LED_KEYS * LDR_LED_STEPS : done * (LDR_LED_KEYS * LDR_LED_STEPS) / total;   /* < 2^32:
                                                     * total <= 2 MiB */
    if (at <= led_at)
        return;
    led_at = at;
    for (c = 0; c < FM1_NCOL; c++) {
        led_rows[c] = led_front[c] = 0;
        for (r = 1; r < 5u; r++) {
            int32_t k = FM1_KEYMAP[r][c] - 14;
            if (k >= 0 && (uint32_t)k < at / LDR_LED_STEPS)
                led_rows[c] |= (uint8_t)(1u << r);
            else if (k >= 0 && (uint32_t)k == at / LDR_LED_STEPS)
                led_front[c] = (uint8_t)(1u << r);
        }
    }
}

static void ldr_leds_tick(void)
{
    const uint32_t turn = FM1_LED_TICK_US * FM1_TICKS_PER_US;
    uint32_t now = fm1_ticks(), dt = now - led_t0, m;
    if (!led_at || dt < turn)
        return;
    led_t0 = now;
    if (led_on && dt >= turn + turn / 2u)            /* (a gap; at most 20 turns, ~22 ms dark) */
        led_owed[led_col] += dt < 21u * turn ? dt - turn : 20u * turn;
    if (++led_col >= FM1_NCOL) {
        led_col = 0;
        led_acc += led_at % LDR_LED_STEPS;
        led_front_on = led_acc >= LDR_LED_STEPS;
        if (led_front_on)
            led_acc -= LDR_LED_STEPS;
    }
    fm1__led_lines(0);                              /* dark while the column changes */
    fm1__sr_word(0xFFFFu ^ (1u << led_col) ^ (led_col < 2u ? 1u << (11u + led_col) : 0u));   /* (fm1_input_scan's) */
    m = led_rows[led_col] | (led_front_on ? led_front[led_col] : 0u);
    if (led_owed[led_col] >= turn) {
        led_owed[led_col] -= turn;
        m = 0;
    }
    led_on = m != 0;
    fm1__led_lines(m);
}

static void ldr_leds_hold(uint32_t ms)              /* ms with the lights on, then dark */
{
    uint32_t t0 = fm1_ticks();
    while (fm1_ticks() - t0 < ms * 1000u * FM1_TICKS_PER_US)
        ldr_leds_tick();
    fm1__led_lines(0);
    fm1__sr_word(0xFFFFu);
    led_at = 0;
}
