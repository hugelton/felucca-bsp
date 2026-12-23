/* SPDX-License-Identifier: MPL-2.0
 * Copyright (C) 2026 Charles Vestal */
/* copex: the AC79 CPU's maths instruction (sine and cosine, exp, ln, square root), written from the AC79 SDK's
 * math_fast_function (cpu.a, Apache-2.0). Measured on an FM-1 (2026-12-22): about 16 cycles each; interrupts and both
 * cores can use it at once. fm1_cx_exp is right from -32 to 32, fm1_cx_ln from about 2^-65
 * to 2^63, and both wrong past it: reduce the range first (docs/ACCEL.md). */
#pragma once
#include <stdint.h>
typedef union {
    uint64_t d;
    struct { float lo, hi; } f;
} fm1_cx_t;
/* (macros, not inline functions: a build's IR tools may mark functions noinline) */
#define FM1_CX(x, mode) __extension__({ fm1_cx_t cx_p_; cx_p_.f.lo = (x); cx_p_.f.hi = 0.0f; \
    __asm__("%0 = copex(%1) (" #mode ")" : "=r"(cx_p_.d) : "r"(cx_p_.d)); cx_p_; })
#define fm1_cx_exp(x) (FM1_CX(x, 22).f.lo)
#define fm1_cx_ln(x) (FM1_CX(x, 23).f.lo)
#define fm1_cx_sqrt(x) (FM1_CX(x, 24).f.lo * 1.20749711f)
/* the angle in half turns (1 = 180 degrees): cosine in f.lo, sine in f.hi */
#define fm1_cx_sincos(x) FM1_CX(x, 16)
