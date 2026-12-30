/* SPDX-License-Identifier: MPL-2.0 */
/* The update loader's lights (loader/ldr_leds.c) on a model of the matrix: dark at 0%; at every step of the bar the keys behind it
 * are lit, each for its share of every frame, the front one dimmer, all the others and the buttons dark; the lights
 * never go back; a column is lit at a time and only with the lines dark while it changes; dark before and after; after a gap of up to 1 ms
 * between two ticks every key gets as much light over 20 ms as the others. */
#include <stdio.h>
#include <stdint.h>
#include <string.h>
#define FM1_TICKS_PER_US 24u
static uint32_t now;
static uint32_t fm1_ticks(void) { return now += 24u; }
#define FM1_NCOL 11u
#define FM1_LED_TICK_US 100u
static const int8_t FM1_KEYMAP[6][FM1_NCOL] = {     /* fm1_input.h's */
    {-1, -1, -1, -1, -1, -1, -1, -1, -1, -1, -1},          /* PA0: encoders */
    { 5, 11,  4, 10,  3,  9,  2,  8, -1, -1, -1},          /* PA5 */
    {34, 35, 36, 37, 38, 40, 39, 13,  7,  6, 12},          /* PA6 */
    {23, 24, 25, 26, 27, 28, 29, 30, 31, 32, 33},          /* PA7 */
    { 0,  1, 15, 14, 17, 16, 19, 18, 20, 21, 22},          /* PA8 */
    {-1, -1, -1, -1, -1, -1, -1, -1, -1, -1, -1},          /* PB7: encoder 6 */
};
static uint32_t word = 0xFFFF, lines, since, on[41], stray;
static int fails;
#define CHECK(c, ...) do { if (!(c)) { fails++; printf("FAIL %d: ", __LINE__); printf(__VA_ARGS__); printf("\n"); } } while (0)
static void account(void)
{
    uint32_t r, c;
    for (r = 1; r < 5; r++)
        for (c = 0; c < FM1_NCOL; c++)
            if ((lines >> r & 1u) && !(word >> c & 1u)) {
                if (FM1_KEYMAP[r][c] >= 0) on[FM1_KEYMAP[r][c]] += now - since;
                else stray++;
            }
    since = now;
}
static void fm1__sr_word(uint32_t w) { account(); CHECK(!lines, "column changed while lit"); word = w; }
static void fm1__led_lines(uint32_t m) { account(); lines = m; }
static void fm1_input_init(void) { lines = 0; word = 0xFFFF; }
#define LDR_LEDS_TEST 1
#include "../loader/ldr_leds.c"

static void run(uint32_t ms)
{
    uint32_t t = now;
    memset(on, 0, sizeof on);
    since = now;
    while (now - t < ms * 24000u) ldr_leds_tick();
    account();
}
int main(void)
{
    uint32_t p, k, t, spread, worst = 0;
    ldr_leds_init();
    run(20);
    for (k = 0; k < 41; k++) CHECK(!on[k], "%u lit before the bar", k);
    ldr_leds_progress(5, 0);
    CHECK(!led_at, "total 0");
    ldr_leds_progress(0, 1);
    run(40);
    for (k = 0; k < 41; k++) CHECK(!on[k], "key %u lit at 0%%", k);
    now = 0xFFFF0000u;                              /* (TIMER4 wraps on the way) */
    for (p = 1; p <= 216; p++) {
        ldr_leds_progress(p * 2048u, 216u * 2048u);
        ldr_leds_progress(p * 1024u, 216u * 2048u);  /* a resumed install starts below: kept */
        run(80);
        for (k = 0; k < 41; k++) {
            int32_t want = k < 14 ? 0 : (int32_t)p - (int32_t)(k - 14) * 8;   /* eighths of a lit key */
            want = want < 0 ? 0 : want > 8 ? 8 : want;
            double got = on[k] / (80 * 24000.0) * 11 * 8;
            CHECK(got > want - 0.35 && got < want + 0.35, "step %u key %u: %.2f, not %d eighths", p, k, got, want);
        }
    }
    for (p = 0; p < 50; p++) {                      /* all the keys lit, a gap, then 20 ms */
        uint32_t lo = ~0u, hi = 0;
        t = now;
        memset(on, 0, sizeof on);
        since = now;
        now += (300u + p * 14u) * 24u;
        while (now - t < 20 * 24000u) ldr_leds_tick();
        account();
        for (k = 14; k < 41; k++) {
            if (on[k] < lo) lo = on[k];
            if (on[k] > hi) hi = on[k];
        }
        if (p) { spread = hi * 100u / lo; if (spread > worst) worst = spread; }
    }
    printf("gaps: the brightest key %u%% of the darkest over 20 ms\n", worst);
    CHECK(worst < 120, "a gap flashes: %u%%", worst);
    CHECK(!stray, "a position without a key lit");
    t = now;
    ldr_leds_hold(200);
    CHECK((now - t) / 24000u == 200, "held %u ms", (now - t) / 24000u);
    CHECK(!lines && word == 0xFFFF, "lit after the end");
    run(20);
    CHECK(!on[14], "lit again");
    puts(fails ? "ldr_leds_test: FAILED" : "ldr_leds_test: ok");
    return fails != 0;
}
