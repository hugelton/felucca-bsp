/* SPDX-License-Identifier: MPL-2.0
 * Copyright (C) 2026 curist */
/* The AC79's sample-rate converter (JL_SRC, docs/ACCEL.md "The resampler"): interleaved int16, 1 to 8 channels, by DMA
 * while the cores run on. One job at a time. The registers' use is the AC79 SDK's (src.h, cpu.a src.c; Apache-2.0).
 * A job: fm1_src_start; later fm1_src_done; then fm1_src_end. A stream over several jobs keeps its history and its
 * struct fm1_src_st between them (both zeroed: a new stream).
 *
 * Never touch a job that runs: neither its registers nor its in, out or hist. CON0 = 0 does not stop it, and it can
 * then write its history far past the end (seen on an FM-1 now and then: up to 214 halfwords from its start, where two
 * channels have 48).
 * So there is no stop here: a caller that cannot wait leaves the job alone and looks again later. */
#pragma once
#include <stdint.h>

#define FM1_SRC_R(o) (*(volatile uint32_t *)(0x14300u + (o)))
#define FM1_SRC_CON0 FM1_SRC_R(0x00u)
#define FM1_SRC_CON1 FM1_SRC_R(0x04u)
#define FM1_SRC_CON2 FM1_SRC_R(0x08u)
#define FM1_SRC_CON3 FM1_SRC_R(0x0Cu)
#define FM1_SRC_IADR FM1_SRC_R(0x10u)
#define FM1_SRC_ILEN FM1_SRC_R(0x14u)
#define FM1_SRC_OADR FM1_SRC_R(0x18u)
#define FM1_SRC_OLEN FM1_SRC_R(0x1Cu)
#define FM1_SRC_FADR FM1_SRC_R(0x20u)
#define FM1_SRC_HIST(ch) (24u * (ch))              /* the history's halfwords */

struct fm1_src_st { uint32_t phase, place; };      /* a stream's state between jobs */

/* n_in frames from in, at most room frames to out; ch 1 to 8 (not checked: another can set the start bit too
 * early); in_rate : out_rate any ratio of two 16-bit numbers (96000 : 44100 as 960 : 441), out_rate the same through a
 * stream (the phase counts up to it). Only with no job running: none started yet, or the last one ended */
static inline void fm1_src_start(const int16_t *in, uint32_t n_in, int16_t *out, uint32_t room, uint32_t ch,
                                 uint32_t in_rate, uint32_t out_rate, uint16_t *hist, const struct fm1_src_st *st)
{
    FM1_SRC_CON0 = 0;
    FM1_SRC_FADR = (uint32_t)(uintptr_t)hist;
    FM1_SRC_CON0 = (st->place & 31u) << 26 | (st->phase & 0x1FFFFu) << 8 | (ch - 1u);
    FM1_SRC_CON1 = out_rate << 16 | in_rate;
    FM1_SRC_CON2 = 1u << 16 | ch;
    FM1_SRC_CON3 = 1u << 16 | ch;
    FM1_SRC_OLEN = room;
    FM1_SRC_OADR = (uint32_t)(uintptr_t)out;
    FM1_SRC_ILEN = n_in;
    FM1_SRC_IADR = (uint32_t)(uintptr_t)in;
    FM1_SRC_CON0 |= 1u << 6;                       /* (an old "done" cleared) */
    __asm__ volatile("csync" ::: "memory");        /* (in, hist and the registers written before the DMA reads them) */
    FM1_SRC_CON0 |= 1u << 3;
}

static inline int fm1_src_done(void) { return (FM1_SRC_CON0 >> 7 & 1u) != 0; }

/* after fm1_src_done: the frames written (of room), the input frames it did not take, the stream's state */
static inline void fm1_src_end(uint32_t room, uint32_t *n_out, uint32_t *n_left, struct fm1_src_st *st)
{
    uint32_t c;
    __asm__ volatile("ssync" ::: "memory");        /* (the DMA's writes seen before the caller reads out) */
    *n_out = room - FM1_SRC_OLEN;
    *n_left = FM1_SRC_ILEN;
    c = FM1_SRC_CON0;
    st->phase = c >> 8 & 0x1FFFFu;
    st->place = c >> 26 & 31u;
    FM1_SRC_CON0 = c | 1u << 6;
    FM1_SRC_CON0 = 0;
}
