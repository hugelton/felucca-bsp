/* SPDX-License-Identifier: MPL-2.0
 * Copyright (C) 2026 Charles Vestal */
/* A RAM app in the firmware's place: a flat program loaded into SRAM and entered as a C function (m-bootloader's docs/SPEC.md 11.8:
 * the LSB clock in MHz, its first argument; interrupts and watchdog off; the second is the app's own business). The guards of fm1_guard.h know
 * the firmware's memory only, so they go first.
 *
 *   fm1_guard_off()              no stack, write, bus or PC limit any more
 *   fm1_ram_app_enter(at, sp, a, b) interrupts off, onto the stack below sp, at(a, b); a core reset if it returns.
 *                                From RAM: the app may have stopped the flash
 */
#pragma once
#include <stdint.h>
#include "fm1_flash.h"
#include "fm1_guard.h"
#include "fm1_sys.h"

static void fm1_guard_off(void)
{
    fm1__dbg_unlock();
    FM1_EMU_CON &= ~(1u << 3);
    FM1_C0_WR_LIMIT_EN = 0;
    FM1_DBG_EN &= ~((0x3Fu << 16) | (0x3u << 4));
    FM1_PC_LIMIT0_L = 0;
    FM1_PC_LIMIT0_H = 0xFFFFFFFFu;
    FM1_PC_LIMIT1_L = 0;
    FM1_PC_LIMIT1_H = 0xFFFFFFFFu;
    FM1_DBG_MSG_CLR = 0xFFFFFFFFu;
    fm1__dbg_lock();
}

static RAMFN void fm1_ram_app_back(void)            /* the app's return: a core reset */
{
    __asm__ volatile("cli");
    FM1_PWR_CON |= 0x10u;
    for (;;)
        ;
}
/* back: FL_FAR(fm1_ram_app_back), its address (RAM code calls nothing, so the return address is set by hand) */
static RAMFN void fm1_ram_app_go(uint32_t at, uint32_t sp, uint32_t a, uint32_t b, uint32_t back)
{
    __asm__ volatile("cli\n\t"
                     "rets = %3\n\t"
                     "r3 = %0\n\t"
                     "r2 = %1\n\t"
                     "r0 = %2\n\t"
                     "r1 = %4\n\t"
                     "sp = r2\n\t"
                     "csync\n\t"
                     "goto r3"
                     : : "r"(at), "r"(sp), "r"(a), "r"(back), "r"(b) : "r0", "r1", "r2", "r3", "memory");
    for (;;)
        ;
}
static inline void fm1_ram_app_enter(uint32_t at, uint32_t sp, uint32_t a, uint32_t b)
{
    FL_FAR(fm1_ram_app_go)(at, sp, a, b, (uint32_t)(uintptr_t)FL_FAR(fm1_ram_app_back));
}
