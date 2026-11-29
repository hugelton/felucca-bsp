/* SPDX-License-Identifier: MPL-2.0
 * Copyright (C) 2026 hdavid */
/* Where the update loader (loader/ldr_core.c) may erase and program, against a model of the FM-1 flash that records
 * every erase and program, and a fake host that serves a package built here (no .fwsc, no SDK). Built with the
 * defaults and with the slot switch (tests/run_ldr_bounds_test.sh), it runs the real ldr_core.c and ota.c through:
 * classic and fast installs, the same package again, power cut at many points of each and resumed, a flash that
 * fails, the slot switch up and down (and installed heads with hostile lengths), damaged packages and tables, hostile
 * UFW headers (flash.bin offsets that wrap, sizes out of range, a valid package whose flash.bin brings its own head
 * and 1 MiB of zeros over the staging, the globals and key_mac), and hosts that answer wrong addresses, lengths,
 * garbage, data that changes between passes, or nothing.
 *
 * The rule each erase / program is held to (stricter than loader.c's FL_RANGE_OK):
 *   never [0, 0x4000) (the boot area), never [0xE0000, 0xE4000) (the staged loader), never [0xFC000, 0x100000)
 *   (globals, key_mac), never the staging's last sector 0xE4000 (the record 0xE4F00) before the finish;
 *   before the finish: the app area [0x4000, FL_APP_END), and with LDR_SLOT_SWITCH erases in [FL_APP_END, 0xE0000),
 *   but only inside the window ldr_slot_switch opens around them (ldr_res_window, as for the resource region);
 *   the flash model refuses (returns -1, as the driver does) what loader.c's predicate (loader/ldr_range.h) refuses,
 *   the loader's own, the window included, so the loader must succeed with exactly that;
 *   before the finish, also the sectors of the resource region (a package's res.bin entry) while ldr_core.c holds them
 *   open (ldr_res_window), and only those: the window must be the package's region, whole sectors of the data area;
 *   likewise an extra region's (type 102 entries) while ldr_core.c holds it open: whole sectors of [APP_HI, 0x97000)
 *   or [0xE5000, 0xFC000);
 *   in the finish (after ldr_record_clear): erase 0xE4000; program zeros (<= 80 B) over an update record that was
 *   there at a 4 KiB boundary - 256 in (FL_APP_END, 0xFC000] outside Felucca's store; or erase that record's sector.
 * After every session that did not finish, and at every power cut: the boot area, the staged loader, the record and
 * the globals are as they were, or (a cut inside the finish) the record is gone and the app area is the package's.
 *
 * With -DLDR_SMK37 it runs the SMK-37's loader (loader/ldr_smk37.h, the windows loader.c builds it with, from
 * boards/smk37/fm1_flash.h): the app area [0x4000, 0x9D000), the staging [0xBB000, 0xC0000) (its record 0xBFF00),
 * records cleared only in the stock VM up to BTIF, and nothing at or above BTIF (0xC0000: BTIF, USRTRIM, the store,
 * the settings, USR, key_mac) ever written, in place of the FM-1's globals; a package not laid out for the SMK (an
 * FM-1's, another size, another app slot, its VM elsewhere) refused before any erase, in both installs. */
#include <setjmp.h>
#include <stdint.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

#define FELUCCA_OTA_DRYRUN 0
#define LDR_FAST_CHUNK 4096u
#define OTA_FRAME_MAX 4200u

#define NOR_SIZE 0x100000u
#ifdef LDR_SMK37
#define LDR_MODEL "SMK-37 Elite"
#include "../loader/ldr_smk37.h"                         /* the SMK's loader, as loader.c builds it */
#define FL_MAP_ONLY 1
#include "../boards/smk37/fm1_flash.h"
_Static_assert(LDR_SMK37_WINDOWS_OK, "the SMK's loader windows");
#define BOARD "SMK-37"
#define STG_LO FL_OTA_LO                                 /* ota.c OTA_AREA: 0xBB000 */
#define STG_HI FL_OTA_HI
#define GLOB_LO FL_PROT1_LO                              /* BTIF (0xC0000) and everything above it: never written */
/* the loader's own driver guard (ldr_smk37.h's FL_RANGE_OK: the board's window; no resource region there) */
#define DRIVER_OK(off, n, win_lo, win_hi) ((void)(win_lo), (void)(win_hi), FL_LOADER_RANGE_OK(off, n))
#define GLOB_WHAT "BTIF / USRTRIM / STORE / USR / KEY_MAC"
#else
#include "fm1_flash_policy.h"                            /* FL_IN, FL_DATA_LO */
#include "../loader/ldr_range.h"                         /* the loader's own driver guard (loader.c's FL_RANGE_OK) */
#define DRIVER_OK(off, n, win_lo, win_hi) LDR_RANGE_OK(off, n, win_lo, win_hi)
#define FELUCCA_ID "ota-FM-1_900"
#define BOARD "FM-1"
#define STG_LO 0xE0000u                                  /* ota.c OTA_AREA */
#define STG_HI 0xE5000u
#define GLOB_LO 0xFC000u
#define GLOB_WHAT "GLOBALS / KEY_MAC"
#endif
#define STG_REC_SEC (STG_HI - 0x1000u)                   /* the staging's last sector: the record at 0xE4F00 */
#define STG_REC (STG_REC_SEC + 0xF00u)
#define CHIP_KEY 0x980Fu

enum { OP_ERASE, OP_PROG, OP_ERASE_BEGIN };

static uint8_t nor[NOR_SIZE], before[NOR_SIZE], snap[NOR_SIZE];
static int in_finish, violations, case_viol;
static long op_index, cut_at = -1, fail_at = -1;
static jmp_buf cut_jmp;
static uint32_t n_erase, n_prog;
static const char *case_name = "";

static void tb_op(int kind, uint32_t off, const uint8_t *p, uint32_t n);

/* ---- the host: a package (UFW header + flash.bin + the fast install's table), replies as ota.c wants them ---- */
enum { H_OK, H_SILENT_AFTER, H_WRONG_ADDR, H_WRONG_LEN, H_GARBAGE, H_FLIP_LATER, H_TBL_LEN, H_NO_SUCCESS };
static uint8_t h_hdr[0x400], h_fl[NOR_SIZE + 0x1000], h_tbl[256 * 6], h_res[NOR_SIZE];
static uint32_t h_fl_off, h_fl_size, h_tbl_n, h_mode, h_arg, h_reads, h_flip_reads, h_res_off, h_res_size, h_res_base;
#define XN 2
static uint8_t h_x[XN][0x20000];                         /* the extra regions (type 102), as the package has them */
static uint32_t h_xn, h_x_off[XN], h_x_size[XN], h_x_base[XN];
static uint8_t rx[4800];
static uint32_t rx_len, rx_full, now_ms;

static uint32_t rng = 1;
static uint32_t rnd(void) { rng ^= rng << 13; rng ^= rng >> 17; rng ^= rng << 5; return rng; }

static uint32_t pack7h(const uint8_t *in, uint32_t n, uint8_t *out)
{
    uint32_t acc = 0, nb = 0, o = 0;
    while (n--) {
        acc |= (uint32_t)*in++ << nb;
        nb += 8;
        while (nb >= 7) { out[o++] = acc & 0x7F; acc >>= 7; nb -= 7; }
    }
    if (nb) out[o++] = acc & 0x7F;
    return o;
}
static uint32_t unpack7h(const uint8_t *in, uint32_t n, uint8_t *out, uint32_t max)
{
    uint32_t acc = 0, nb = 0, o = 0;
    while (n--) {
        acc |= (uint32_t)(*in++ & 0x7Fu) << nb;
        nb += 7;
        if (nb >= 8) { if (o < max) out[o] = (uint8_t)acc; o++; acc >>= 8; nb -= 8; }
    }
    return o;
}

/* what the host has at a logical address (the fast install's table at 0xD0000000 + flash.bin's offset) */
static void host_data(uint32_t addr, uint8_t *d, uint32_t len)
{
    uint32_t i;
    for (i = 0; i < len; i++) {
        uint32_t a = addr + i, t = a - (0xD0000000u + h_fl_off), f = a - h_fl_off;
        if (a >= 0xF0000000u)
            d[i] = i < 8u ? (uint8_t)"success"[i] : 0;
        else if (t < h_tbl_n * 6u)
            d[i] = h_tbl[t];
        else if (a < 0x400u)
            d[i] = h_hdr[a];
        else if (f < h_fl_size)
            d[i] = h_fl[f];
        else if (h_res_size && a - h_res_off < h_res_size)
            d[i] = h_res[a - h_res_off];
        else if (h_xn > 0 && a - h_x_off[0] < h_x_size[0])
            d[i] = h_x[0][a - h_x_off[0]];
        else if (h_xn > 1 && a - h_x_off[1] < h_x_size[1])
            d[i] = h_x[1][a - h_x_off[1]];
        else
            d[i] = 0;                                    /* past the package: zeros */
    }
}

static int ota_wire_send(const uint8_t *p, uint32_t n)
{
    static uint8_t u[64], m[4200];
    uint32_t addr, len, i, s = 0, rlen, raddr;
    if (n < 3 || unpack7h(p + 1, n - 2, u, sizeof u) < 8)
        return 0;
    if (u[2] != 0x30)
        return 0;                                        /* 0x11, 0x31, 0x32: nothing to answer */
    addr = u[7] | u[8] << 8 | u[9] << 16 | (uint32_t)u[10] << 24;
    len = u[11] | u[12] << 8;
    h_reads++;
    rlen = len;
    raddr = addr;
    if (h_mode == H_SILENT_AFTER && h_reads > h_arg)
        return 0;
    if (h_mode == H_NO_SUCCESS && addr >= 0xF0000000u)
        return 0;
    if (h_mode == H_WRONG_ADDR)
        raddr = addr + 0x1000u;
    if (h_mode == H_WRONG_LEN || (h_mode == H_TBL_LEN && addr >= 0xD0000000u && addr < 0xE0000000u))
        rlen = len ? len - 1u : 1u;
    memset(m, 0, sizeof m);
    m[1] = 0x59;
    m[2] = 0x30;
    m[3] = (uint8_t)(rlen + 8);
    m[4] = (uint8_t)((rlen + 8) >> 8);
    memcpy(m + 7, &raddr, 4);
    m[11] = (uint8_t)rlen;
    m[12] = (uint8_t)(rlen >> 8);
    host_data(addr, m + 14, rlen);
    if (h_mode == H_GARBAGE)
        for (i = 0; i < rlen; i++)
            m[14 + i] = (uint8_t)rnd();
    if (h_mode == H_FLIP_LATER && addr - h_fl_off - h_arg < 0x1000u && ++h_flip_reads > 8u)
        m[14] ^= 0x01;                                   /* the sector at h_arg: right in the check pass only */
    for (i = 6; i < 14 + rlen; i++)
        s += m[i];
    m[14 + rlen] = (uint8_t)~s;
    rx_len = pack7h(m, 15 + rlen, rx);
    rx_full = 1;
    return 0;
}
static int ota_frame_get(const uint8_t **p, uint32_t *n) { if (!rx_full) return 0; *p = rx; *n = rx_len; return 1; }
static void ota_frame_done(void) { rx_full = 0; }
static uint32_t ota_now_ms(void) { return now_ms; }
static void ota_idle(void) { now_ms++; }
static int ota_erase(uint32_t off) { (void)off; return -1; }     /* step 1 only: never by the loader */
static int ota_prog(uint32_t off, const void *p, uint32_t n) { (void)off; (void)p; (void)n; return -1; }
static int ota_fread(uint32_t off, void *p, uint32_t n) { memcpy(p, nor + off, n); return 0; }
static void ota_show(uint32_t step, int32_t code) { (void)step; (void)code; }
static void ota_commit(const uint8_t *parm) { (void)parm; }
#include "../chip/ota.c"

/* ---- the flash: every erase / program checked and counted; a cut (longjmp) or a failure at op cut_at / fail_at ---- */
static uint32_t w_lo, w_hi;                              /* the window ldr_core.c opens (a resource region, a slot switch's erases) */
static int flash_op(int kind, uint32_t off, const uint8_t *p, uint32_t n)
{
    uint32_t i;
    tb_op(kind, off, p, n);
    if (off < NOR_SIZE && !DRIVER_OK(off, n, w_lo, w_hi))
        return -1;                                       /* (the driver refuses: tb_op counted it as a violation if it is one) */
    if (op_index == fail_at) {
        op_index++;
        return -1;
    }
    if (op_index++ == cut_at) {                          /* power cut in the middle of it */
        if (kind == OP_PROG)
            for (i = 0; i < n / 2u && off + i < NOR_SIZE; i++)
                nor[off + i] &= p[i];
        else if (off + 0x800u <= NOR_SIZE)
            memset(nor + off, 0xFF, 0x800);
        longjmp(cut_jmp, 1);
    }
    if (off >= NOR_SIZE || n > NOR_SIZE - off)
        return -1;                                       /* (counted as a violation by tb_op) */
    if (kind == OP_PROG) {
        for (i = 0; i < n; i++)
            nor[off + i] &= p[i];                        /* NOR: bits only go to 0 */
        n_prog++;
    } else {
        memset(nor + off, 0xFF, 0x1000);
        n_erase++;
    }
    return 0;
}
static int ldr_fread(uint32_t off, void *p, uint32_t n)
{
    if (off >= NOR_SIZE || n > NOR_SIZE - off)
        return -1;
    memcpy(p, nor + off, n);
    return 0;
}
static int ldr_erase(uint32_t off) { return flash_op(OP_ERASE, off, 0, 0x1000); }
static int ldr_prog(uint32_t off, const void *p, uint32_t n) { return flash_op(OP_PROG, off, p, n); }
static void ldr_record_clear(void)                       /* the finish starts here */
{
    in_finish = 1;
    memcpy(snap, nor, sizeof nor);
}
static int ldr_erase_begin(uint32_t off) { return flash_op(OP_ERASE_BEGIN, off, 0, 0x1000); }
static int ldr_erase_end(void) { return 0; }
static void ldr_progress(uint32_t done, uint32_t total) { (void)done; (void)total; }
static void viol(const char *why, int kind, uint32_t off, uint32_t n);
#include "../loader/ldr_core.c"

/* a flash.bin of another size: the board's own refusal (-15) before the size bounds (-3), when it has one */
#define RC_SIZE (LDR_LAYOUT ? -15 : -3)
#if defined(LDR_SLOT_SWITCH) && LDR_SLOT_SWITCH
#define SWITCH 1
#else
#define SWITCH 0
#endif
#define APP_HI LDR_APP_HI

static int x_window(uint32_t lo, uint32_t hi)            /* an extra region's, in its windows */
{
    uint32_t k;
    for (k = 0; k < h_xn; k++)
        if (lo == h_x_base[k] && hi - lo == h_x_size[k] &&
            ((lo >= LDR_APP_HI && hi <= LDR_DATA_LO) || (lo >= 0xE5000u && hi <= 0xFC000u)))
            return 1;
    return 0;
}

static void ldr_res_window(uint32_t lo, uint32_t hi)
{
    if (hi && (lo | hi) & 0xFFFu)
        viol("a window not on whole sectors", OP_ERASE, lo, hi - lo);
    else if (hi && !x_window(lo, hi) &&
             !(SWITCH && lo >= LDR_APP_HI && hi <= LDR_DATA_HI) &&   /* (a slot switch's erases: above the app area) */
             (lo != h_res_base || hi - lo != h_res_size || lo < 0x97000u || hi > 0xE0000u))
        viol("a window that is neither the package's region in the data area, an extra one nor the slot switch's",
             OP_ERASE, lo, hi - lo);
    w_lo = lo;
    w_hi = hi;
}

static void viol(const char *why, int kind, uint32_t off, uint32_t n)
{
    violations++;
    case_viol++;
    if (case_viol <= 5)
        printf("  VIOLATION [%s] %s: %s %#x +%#x (%s)\n", case_name, why,
               kind == OP_PROG ? "program" : kind == OP_ERASE ? "erase" : "erase while receiving", off, n,
               in_finish ? "finish" : "install");
}

static int in_store_window(uint32_t sec) { return sec >= LDR_DATA_LO && sec < LDR_DATA_HI; }

static void tb_op(int kind, uint32_t off, const uint8_t *p, uint32_t n)
{
    uint32_t end = off + n, i, sec = off & ~0xFFFu;
    if (n == 0 || end < off || end > NOR_SIZE) { viol("out of the part", kind, off, n); return; }
    if (kind != OP_PROG && (off & 0xFFFu)) { viol("erase not on a sector", kind, off, n); return; }
    if (kind == OP_PROG && ((off & 0xFFu) + n) > 256u) { viol("program across a page", kind, off, n); return; }
    if (off < 0x4000u) { viol("BOOT AREA", kind, off, n); return; }
    if (end > STG_LO && off < STG_REC_SEC) { viol("STAGED LOADER", kind, off, n); return; }
    if (end > GLOB_LO) { viol(GLOB_WHAT, kind, off, n); return; }
    if (!in_finish) {
        if (end > STG_REC_SEC && off < STG_HI) { viol("UPDATE RECORD before the finish", kind, off, n); return; }
        if (off >= 0x4000u && end <= APP_HI)
            return;
        if (w_hi && off >= w_lo && end <= w_hi && kind != OP_ERASE_BEGIN)
            return;                                      /* the resource region, open */
        if (SWITCH && kind == OP_ERASE && off >= APP_HI && end <= LDR_DATA_HI && w_hi && off >= w_lo && end <= w_hi)
            return;                                      /* the slot switch's clear, inside its window */
        viol("outside the app area", kind, off, n);
        return;
    }
    if (kind == OP_ERASE_BEGIN || (off < APP_HI && end > 0x4000u)) { viol("app write in the finish", kind, off, n); return; }
    if (kind == OP_ERASE && off == STG_REC_SEC)
        return;
    if (sec + 0x1000u <= APP_HI || sec + 0x1000u > GLOB_LO || in_store_window(sec) ||
        !ldr_is_record(snap + sec + 0xF00u)) { viol("finish write where no record was", kind, off, n); return; }
    if (kind == OP_ERASE)
        return;                                          /* a record that would not go in place */
    if (off != sec + 0xF00u || n > 80u) { viol("record kill not on the record", kind, off, n); return; }
    for (i = 0; i < n; i++)
        if (p[i]) { viol("record kill programs nonzero", kind, off, n); return; }
}

/* ---- the device and the package ---- */
static void put_record(uint8_t *at)                      /* an update record (ota.c ota_session's layout) */
{
    uint32_t i;
    for (i = 0; i < 112u; i++) at[i] = 0;
    ota_wr16(at + 2, 0x5A0Du);
    ota_wr16(at + 4, 0x5A01u);
    ota_wr16(at + 6, 0x5441u);
    memcpy(at + 8, "ota-FM-1_015", 12);
    ota_wr32(at + 72, STG_LO);
    ota_wr16(at, ota_crc16(at + 2, 78, 0));
}

static void app_head(uint8_t *at, uint32_t len, uint32_t key)   /* app_area_head, SFC with key */
{
    uint8_t h[32];
    uint32_t i;
    for (i = 0; i < 32u; i++) h[i] = (uint8_t)(0x30 + i);
    ota_wr32(h + 8, len);
    ota_wr16(h, ota_crc16(h + 2, 30, 0));
    ldr_sfc(h, 32, 0, key);
    memcpy(at, h, 32);
}

static void fill(uint32_t lo, uint32_t hi, uint32_t seed)
{
    rng = seed;
    for (; lo < hi; lo++) nor[lo] = (uint8_t)rnd();
}

#ifdef LDR_SMK37
#define REC_XDATA0 0x9EF00u                              /* in the stock VM above the app area (the SMK's XDATA0) */
#define REC_STORE 0xD5F00u                               /* in the store: user data, kept */
#define REC_STOCK 0xB5F00u                               /* in the stock VM (the SMK's XDATA1) */
#define REC_GLOB 0xC1F00u                                /* in USRTRIM, the factory calibration: never looked at */
#define XDATA0_REC 1
#else
#define REC_XDATA0 0x95F00u                              /* only below LDR_DATA_LO (the 0x93000 slot) */
#define REC_STORE 0xD5F00u                               /* in Felucca's store: user data, kept */
#define REC_STOCK 0xE8F00u                               /* the stock firmware's */
#define REC_GLOB 0xFDF00u                                /* in the globals: never looked at */
#define XDATA0_REC (APP_HI < 0x97000u)
#endif

/* the device: a head with the chip key, an app whose head says old_len, data above, the staged loader and its
 * record, the stock record, globals and key_mac */
static void dev_init(uint32_t old_len, uint32_t old_end)
{
    uint8_t e[32], *blob = nor + 0x1000;
    uint32_t i;
    fill(0, 0x4000, 10);
    memset(e, 0, 32);
    ota_wr32(e + 4, 0x1000);
    ota_wr32(e + 8, 34);
    memcpy(e + 16, "isd_config.ini", 15);
    ota_wr16(e, ota_crc16(e + 2, 30, 0));
    ota_jl_enc(e, 32);
    memcpy(nor + 32, e, 32);
    for (i = 0; i < 16u; i++) blob[i] = 0x08;           /* sum 0x80: a key bit is (b[16+i] ^ b[15-i]) < 0x80 */
    for (i = 0; i < 16u; i++) blob[16 + i] = blob[15 - i] ^ ((CHIP_KEY >> i) & 1u ? 0x00 : 0xFF);
    ota_wr16(blob + 32, ota_crc16(blob, 32, 0));
    fill(0x4000, old_end, 11);                           /* the installed app */
    app_head(nor + 0x4000, old_len, CHIP_KEY);
    fill(old_end, STG_LO, 12);                           /* data */
    fill(STG_LO, STG_HI, 13);                            /* the staged loader ... */
    memset(nor + STG_REC - 0x100u, 0xFF, 0x200);
    put_record(nor + STG_REC);                           /* ... and its record */
    fill(STG_HI, GLOB_LO, 14);
    fill(GLOB_LO, NOR_SIZE, 15);                         /* globals, key_mac (the SMK: BTIF and all above it) */
    if (XDATA0_REC) put_record(nor + REC_XDATA0);        /* (the records last: on the SMK the store is above GLOB_LO) */
    put_record(nor + REC_STORE);
    put_record(nor + REC_STOCK);
    put_record(nor + REC_GLOB);
    memcpy(before, nor, sizeof nor);
}

typedef struct {
    uint32_t fl_off, fl_size, new_len, key, slot, vm;    /* (slot, vm: the SMK's layout check, ldr_core.c 2a) */
    int head_zero, above_zero, flip_fl, flip_t16, flip_t32, bad_ufw, nent;
    uint32_t res_len, res_base, res_seed;                /* a res.bin entry: its payload's length, where it goes */
    int res_flip, res_bad;                               /* its payload damaged on the way; its record's CRC wrong */
    uint32_t x_n, x_base[XN], x_len[XN], x_seed;         /* extra regions (type 102): where, how long */
    int x_flip, x_rec;                                   /* the first one damaged on the way; a record lookalike in it */
} pkg_t;
#define RES_BASE (LDR_DATA_LO > 0xAB000u ? LDR_DATA_LO : 0xAB000u)   /* Polly's, or the data area's start past a bigger app */
#define RES_LEN 0xA9E0u                                  /* 11 sectors with its record */
#define FLIP_AT (0x7000u + 5u)                           /* in sector 7: one the package changes (7 % 3 == 1) */

static pkg_t pkg_default(void)
{
    pkg_t p;
    memset(&p, 0, sizeof p);
    p.fl_off = 0x400;
    p.fl_size = APP_HI;
    p.new_len = APP_HI - 0x4000u - 0x100u;              /* its end: this slot's */
    p.key = CHIP_KEY;
    p.nent = 2;
#if LDR_LAYOUT
    p.slot = LDR_APP_SLOT;
    p.vm = LDR_VM_OFF;
#endif
    return p;
}

#if LDR_LAYOUT
/* the app area's table after its head, as a board's package has it (ldr_core.c 2a): app.bin's entry at 0x20 (its size
 * at +8: the app slot), the VM descriptor at 0x40 ("VM", its offset at +4; none when vm is 0); SFC with key */
static void app_layout(uint8_t *at, uint32_t slot, uint32_t vm, uint32_t key)
{
    uint8_t t[0xE0];
    uint32_t i;
    for (i = 0; i < sizeof t; i++) t[i] = (uint8_t)(0x60 + i);
    memcpy(t + 16, "app.bin", 8);
    ota_wr32(t + 8, slot);
    if (vm) {
        ota_wr32(t + 0x20 + 4, vm);
        memcpy(t + 0x20 + 16, "VM", 3);
    }
    ldr_sfc(t, sizeof t, 0x20, key);
    memcpy(at + 0x20, t, sizeof t);
}
#endif

/* res.bin as fm1-base's build writes it: the commit record (magic "RES1", the payload's length and CRC-32, 16 zero
 * bytes, the CRC-32 of those 28), the payload, padded to whole sectors */
static void res_build(const pkg_t *p)
{
    uint32_t i;
    h_res_size = p->res_len ? (32u + p->res_len + 0xFFFu) & ~0xFFFu : 0;
    h_res_base = p->res_base;
    memset(h_res, 0xFF, sizeof h_res);
    if (!p->res_len)
        return;
    rng = 30 + p->res_seed;
    for (i = 0; i < p->res_len; i++)
        h_res[32 + i] = (uint8_t)rnd();
    memset(h_res, 0, 32);
    ota_wr32(h_res, LDR_RES_MAGIC);
    ota_wr32(h_res + 4, p->res_len);
    ota_wr32(h_res + 8, ldr_crc32(h_res + 32, p->res_len));
    ota_wr32(h_res + 28, ldr_crc32(h_res, 28) ^ (p->res_bad ? 1u : 0u));
    if (p->res_flip)
        h_res[32 + 0x3000] ^= 0x20;                      /* damaged after its CRC: in its fourth sector */
}
static int res_whole(void)                               /* the region on the flash is the package's */
{
    return !memcmp(nor + h_res_base, h_res, h_res_size);
}

/* the extra regions as fm1-base's build writes them: raw bytes, a header of the app's in the first sector (here only
 * bytes), padded to whole sectors with 0xFF; the CRC16 in the entry taken before x_flip damages one on the way */
static uint16_t h_x_crc[XN];
static void x_build(const pkg_t *p)
{
    uint32_t k, i;
    h_xn = p->x_n;
    for (k = 0; k < XN; k++) {
        h_x_size[k] = k < h_xn ? (p->x_len[k] + 0xFFFu) & ~0xFFFu : 0;
        h_x_base[k] = k < h_xn ? p->x_base[k] : 0;
        memset(h_x[k], 0xFF, sizeof h_x[k]);
        rng = 40 + p->x_seed + k;
        for (i = 0; k < h_xn && i < p->x_len[k] && i < sizeof h_x[k]; i++)
            h_x[k][i] = (uint8_t)rnd();
        if (k == 0 && p->x_rec && h_x_size[k] >= 0x3000u)
            put_record(h_x[k] + 0x2F00u);                /* its third sector reads as an update record */
        h_x_crc[k] = (uint16_t)ota_crc16(h_x[k], h_x_size[k] < sizeof h_x[k] ? h_x_size[k] : sizeof h_x[k], 0);
    }
    if (p->x_flip && h_xn)
        h_x[0][h_x_size[0] - 0x10u] ^= 0x04;             /* its last sector, after its CRC16 */
}
static int x_whole(uint32_t k) { return !memcmp(nor + h_x_base[k], h_x[k], h_x_size[k]); }
static int x_as_was(uint32_t k)                          /* untouched but for the finish's kill of REC_XDATA0 */
{
    uint32_t a;
    for (a = h_x_base[k]; a < h_x_base[k] + h_x_size[k]; a++)
        if (nor[a] != before[a] && !(a - REC_XDATA0 < 80u && nor[a] == 0))
            return 0;
    return 1;
}

static void pkg_build(const pkg_t *p)
{
    uint8_t ent[3 + XN][0x50];
    uint32_t i, k, fl_crc, sz = p->fl_size < NOR_SIZE ? p->fl_size : NOR_SIZE, ne = p->res_len ? 3u : 2u, end;
    memset(h_fl, 0, sizeof h_fl);
    memcpy(h_fl, before, sz < 0x4000u ? sz : 0x4000u);  /* flash.bin's head: the device's ... */
    if (p->head_zero) memset(h_fl, 0, 0x4000);           /* ... or a hostile one */
    rng = 20;
    for (k = 0x4000; k < APP_HI && k < sz; k += 0x1000u)  /* every third sector new, the others as installed */
        for (i = 0; i < 0x1000u; i++)
            h_fl[k + i] = ((k >> 12) % 3u == 1u) ? (uint8_t)rnd() : before[k + i];
    if (sz > 0x4000u) app_head(h_fl + 0x4000, p->new_len, p->key);
#if LDR_LAYOUT
    if (sz > 0x4100u) app_layout(h_fl + 0x4000, p->slot, p->vm, p->key);
#endif
    if (sz > APP_HI) memset(h_fl + APP_HI, p->above_zero ? 0x00 : 0x5A, sz - APP_HI);
    h_fl_off = p->fl_off;
    h_fl_size = sz;
    h_tbl_n = sz <= NOR_SIZE ? sz >> 12 : 0;
    fl_crc = ota_crc16(h_fl, sz, 0);
    if (p->flip_fl == 2) h_fl[FLIP_AT] ^= 0x10;          /* damaged before the host made its table */
    for (k = 0; k < h_tbl_n; k++) {
        ota_wr16(h_tbl + k * 6u, ota_crc16(h_fl + k * 0x1000u, 0x1000u, 0));
        ota_wr32(h_tbl + k * 6u + 2, ldr_crc32(h_fl + k * 0x1000u, 0x1000u));
    }
    memset(h_hdr, 0, sizeof h_hdr);
    memset(ent, 0, sizeof ent);
    ota_wr16(ent[0] + 4, fl_crc);                        /* flash.bin, its CRC16 */
    ota_wr32(ent[0] + 8, p->fl_off);
    ota_wr32(ent[0] + 12, p->fl_size);
    memcpy(ent[0] + 0x40, "flash.bin", 9);
    ota_wr16(ent[1], 100);                               /* ota.bin (the loader takes no part of it) */
    ota_wr32(ent[1] + 8, 0x200);
    ota_wr32(ent[1] + 12, 0x200);
    memcpy(ent[1] + 0x40, "ota.bin", 7);
    res_build(p);
    h_res_off = (p->fl_off + sz + 0xFFu) & ~0xFFu;
    if (ne == 3u) {                                      /* res.bin (fm1pkg_make.py: type 101, where at 0x14) */
        ota_wr16(ent[2], LDR_RES_TYPE);
        ota_wr32(ent[2] + 8, h_res_off);
        ota_wr32(ent[2] + 12, h_res_size);
        ota_wr32(ent[2] + LDR_RES_AT, p->res_base);
        memcpy(ent[2] + 0x40, "res.bin", 7);
    }
    end = ne == 3u ? h_res_off + h_res_size : 0x400 + sz;
    x_build(p);
    for (k = 0; k < h_xn; k++) {                         /* extra regions (fm1pkg_make.py: type 102, where at 0x14) */
        h_x_off[k] = (end + 0xFFu) & ~0xFFu;
        ota_wr16(ent[ne], LDR_XRES_TYPE);
        ota_wr16(ent[ne] + 4, h_x_crc[k]);
        ota_wr32(ent[ne] + 8, h_x_off[k]);
        ota_wr32(ent[ne] + 12, h_x_size[k]);
        ota_wr32(ent[ne] + LDR_RES_AT, h_x_base[k]);
        memcpy(ent[ne] + 0x40, "extra.bin", 9);
        end = h_x_off[k] + h_x_size[k];
        ne++;
    }
    for (i = 0; i < ne; i++) {
        ota_jl_enc(ent[i], 0x50);
        memcpy(h_hdr + 0x40 + i * 0x50u, ent[i], 0x50);
    }
    ota_wr32(h_hdr + 4, end);
    ota_wr16(h_hdr + 8, p->nent == 2 ? ne : (uint32_t)p->nent);
    ota_wr16(h_hdr + 2, ota_crc16(h_hdr + 0x40, ne * 0x50u, 0));
    ota_wr16(h_hdr, ota_crc16(h_hdr + 2, 0x3E, 0) ^ (p->bad_ufw ? 1u : 0u));
    ota_jl_enc(h_hdr, 0x40);
    if (p->flip_fl == 1) h_fl[FLIP_AT] ^= 0x10;          /* damaged on the way: after the package's and table's CRCs */
    if (p->flip_t16) h_tbl[9 * 6] ^= 0x01;
    if (p->flip_t32) h_tbl[10 * 6 + 3] ^= 0x01;          /* the CRC16s still combine; sector 10's CRC-32 is wrong */
}

/* ---- running and checking ---- */
static int run(int fast)
{
    rx_full = 0;
    in_finish = 0;
    ldr_fast_on = (uint8_t)fast;
    return ldr_session();
}

static int same(uint32_t lo, uint32_t hi) { return !memcmp(nor + lo, before + lo, hi - lo); }
static int app_is_pkg(void) { return !memcmp(nor + 0x4000, h_fl + 0x4000, APP_HI - 0x4000u); }
static int rec_valid(uint32_t at) { return ldr_is_record(nor + at); }
static int sector_erased(uint32_t sec) { return nor[sec] == 0xFF && !memcmp(nor + sec, nor + sec + 1, 0xFFF); }

static int fails, lenient;
/* the resource region after a whole install: RES_KEPT as it was (none in the package, or one the loader leaves
 * alone), RES_WHOLE the package's, RES_SOME the package's or without a valid record (the flash failed there) */
enum { RES_KEPT, RES_WHOLE, RES_SOME };
static int res_want;
/* the extra regions after a whole install: X_KEPT as they were, X_WHOLE the package's, X_SOME anything inside them (the
 * flash failed there), X_BLANK each one the package's, as it was, or its first sector erased (an app's header never
 * stands over a region the loader left partly written) */
enum { X_KEPT, X_WHOLE, X_SOME, X_BLANK };
static int x_want;
#define CHECK(c, ...) do { if (!(c)) { fails++; printf("  FAIL [%s] %s:%d: ", case_name, __FILE__, __LINE__); \
                                       printf(__VA_ARGS__); printf("\n"); } } while (0)

/* the recovery path, after a session that did not finish or at a power cut */
static void check_recovery(void)
{
    CHECK(same(0, 0x4000), "boot area changed");
    CHECK(same(STG_LO, STG_REC_SEC), "staged loader changed");
    CHECK(same(GLOB_LO, NOR_SIZE), "globals / key_mac changed");
    if (!in_finish)
        CHECK(same(STG_REC_SEC, STG_HI), "the record's sector changed before the finish");
    else
        CHECK(rec_valid(STG_REC) || app_is_pkg(), "record gone but the app not whole");
}

/* after a whole install: the app is the package's, [clo, chi) erased, the records gone where they were killed, the
 * rest as it was */
static void check_final(uint32_t clo, uint32_t chi)
{
    uint32_t i, a;
    static const uint32_t killed[] = {REC_XDATA0, REC_STOCK};
    CHECK(app_is_pkg(), "app area is not the package's");
    CHECK(same(0, 0x4000), "boot area changed");
    CHECK(same(STG_LO, STG_REC_SEC), "staged loader changed");
    CHECK(same(GLOB_LO, NOR_SIZE), "globals / key_mac changed");
    CHECK(!rec_valid(STG_REC) && sector_erased(STG_REC_SEC), "the loader's record sector not erased");
    CHECK(rec_valid(REC_GLOB), "a record lookalike in the globals was touched");
    for (i = clo; i < chi; i++)
        if (nor[i] != 0xFF) { CHECK(0, "slot clear [%#x, %#x) not erased at %#x", clo, chi, i); break; }
    for (a = APP_HI; a < GLOB_LO; a++) {                 /* above the app: only the clear and the killed records */
        int kill = 0;
        if ((a >= clo && a < chi) || (a >= STG_LO && a < STG_HI)) continue;
        if (res_want != RES_KEPT && a - h_res_base < h_res_size) continue;
        if (x_want != X_KEPT && ((h_xn > 0 && a - h_x_base[0] < h_x_size[0]) ||
                                 (h_xn > 1 && a - h_x_base[1] < h_x_size[1]))) continue;
        for (i = 0; i < 2u; i++)                         /* in place (zeros), or (its program failed) its sector */
            kill |= (a >= killed[i] && a < killed[i] + 80u && nor[a] == 0) ||
                    ((a & ~0xFFFu) == (killed[i] & ~0xFFFu) && sector_erased(a & ~0xFFFu));
        if (nor[a] != before[a] && !kill) { CHECK(0, "data changed at %#x", a); break; }
    }
    if (XDATA0_REC && !(REC_XDATA0 >= clo && REC_XDATA0 < chi) && !lenient &&
        !(x_want != X_KEPT && h_xn && REC_XDATA0 - h_x_base[0] < h_x_size[0]))
        CHECK(!rec_valid(REC_XDATA0), "XDATA0 record not killed");
    if (!(REC_STORE >= clo && REC_STORE < chi))
        CHECK(rec_valid(REC_STORE), "a record lookalike in Felucca's store was touched");
    CHECK(!rec_valid(REC_STOCK), "the stock record is still there");
    for (i = 0; i < h_xn; i++) {                         /* (X_KEPT: the loop above) */
        if (x_want == X_WHOLE)
            CHECK(x_whole(i), "extra region %u is not the package's", i);
        if (x_want == X_BLANK)
            CHECK(x_whole(i) || sector_erased(h_x_base[i]) || x_as_was(i),
                  "extra region %u not whole, nor as it was, and its first sector not blank", i);
    }
    if (res_want == RES_WHOLE)
        CHECK(res_whole(), "the resource region is not the package's");
    if (res_want == RES_SOME)
        CHECK(res_whole() || !ldr_record(nor + h_res_base, LDR_RES_MAGIC) ||
              ota_rd32(nor + h_res_base + 8) != ldr_crc32(nor + h_res_base + 32, ota_rd32(nor + h_res_base + 4)),
              "a resource record over a region that is not whole");
}

static void begin(const char *name)
{
    case_name = name;
    case_viol = 0;
    op_index = 0;
    cut_at = fail_at = -1;
    n_erase = n_prog = 0;
    h_mode = H_OK;
    h_reads = h_flip_reads = 0;
}

static void end(int rc, int want_rc)
{
    printf("  %-58s rc %4d  erases %4u  programs %5u  %s\n", case_name, rc, n_erase, n_prog,
           case_viol ? "VIOLATION" : "in bounds");
    if (want_rc != 999)
        CHECK(rc == want_rc, "rc %d, wanted %d", rc, want_rc);
}

/* a whole install of p on a device whose app head says old_len */
static void install(const char *name, const pkg_t *p, uint32_t old_len, uint32_t old_end, int fast, uint32_t clo,
                    uint32_t chi)
{
    int rc;
    begin(name);
    dev_init(old_len, old_end);
    pkg_build(p);
    rc = run(fast);
    end(rc, 0);
    check_final(clo, chi);
}

/* nothing written: refused before any erase (want_rc), the device as it was */
static void refused(const char *name, const pkg_t *p, int fast, uint32_t mode, int want_rc)
{
    int rc;
    begin(name);
    dev_init(APP_HI - 0x4000u - 0x100u, APP_HI);
    pkg_build(p);
    h_mode = mode;
    rc = run(fast);
    end(rc, want_rc);
    CHECK(rc != 0, "accepted");
    CHECK(n_erase == 0 && n_prog == 0, "%u erases, %u programs before the refusal", n_erase, n_prog);
    CHECK(!memcmp(nor, before, sizeof nor), "the flash changed");
}

/* power cut at op k (or the flash failing at op k), then power-on: the SPL runs the loader again while the record
 * is there; each cut point checked, the resumed install finished and checked */
static void cut_sweep(const char *name, const pkg_t *p, uint32_t old_len, uint32_t old_end, int fast, uint32_t clo,
                      uint32_t chi, int failing)
{
    long total, k, step, points = 0, resumed = 0, left = 0;
    int rc, tries, fails0 = fails, v0 = violations;
    begin(name);
    dev_init(old_len, old_end);
    pkg_build(p);
    rc = run(fast);
    total = op_index;
    CHECK(rc == 0, "the uncut install failed: %d", rc);
    step = total / 60 + 1;
    for (k = 0; k <= total; k += (k < 24 || k > total - 40) ? 1 : step) {
        begin(name);
        dev_init(old_len, old_end);
        pkg_build(p);
        if (failing)
            fail_at = k;
        else
            cut_at = k;
        if (!setjmp(cut_jmp)) {
            rc = run(fast);
            if (rc == 0 && !rec_valid(STG_REC)) { check_final(clo, chi); points++; continue; }
            if (rc == 0)
                left++;                                  /* the finish's erase of 0xE4000 failed: the record stays
                                                          * (the new app's ota_boot_cleanup erases it) */
        }
        check_recovery();                                /* cut, or the session failed */
        cut_at = fail_at = -1;
        resumed += rec_valid(STG_REC);
        lenient = !rec_valid(STG_REC);                   /* a cut in the finish after the loader's record went:
                                                          * a foreign record below it may still be there */
        for (tries = 0; tries < 2 && rec_valid(STG_REC); tries++)
            rc = run(fast);                              /* power-on: the record brings the loader back */
        CHECK(!rec_valid(STG_REC), "after resume the record is still there (op %ld)", k);
        check_final(clo, chi);
        lenient = 0;
        points++;
    }
    printf("  %-58s %ld ops, %ld %s points (%ld resumed%s)  %s\n", name, total, points,
           failing ? "failure" : "cut", resumed, left ? ", record left by a failed finish erase" : "",
           fails == fails0 && violations == v0 ? "in bounds" : "FAILED");
}

/* the fast install: a sector that comes in unlike the table, three times: erased (while it came in), never written;
 * the sectors before it the package's, the recovery path whole; a good package then finishes the install */
static void fetch_fails(const char *name, const pkg_t *bad, uint32_t sec)
{
    pkg_t good = pkg_default();
    int rc;
    begin(name);
    dev_init(APP_HI - 0x4000u - 0x100u, APP_HI);
    pkg_build(bad);
    rc = run(1);
    end(rc, -13);
    check_recovery();
    CHECK(!memcmp(nor + 0x4000, h_fl + 0x4000, sec - 0x4000u), "a sector below %#x not the package's", sec);
    CHECK(sector_erased(sec), "sector %#x written", sec);
    pkg_build(&good);
    rc = run(1);
    CHECK(rc == 0, "resume failed: %d", rc);
    check_final(0, 0);
}

/* a hostile header the loader may take or refuse: in bounds either way */
static void either(const char *name, const pkg_t *p, int fast)
{
    int rc;
    begin(name);
    dev_init(APP_HI - 0x4000u - 0x100u, APP_HI);
    pkg_build(p);
    rc = run(fast);
    end(rc, 999);
    if (rc == 0)
        check_final(0, 0);
    else
        check_recovery();
}

/* the host goes wrong partway: the session fails, the recovery path is whole, a good host finishes it */
static void bad_host_then_resume(const char *name, const pkg_t *p, int fast, uint32_t mode, uint32_t arg)
{
    int rc;
    begin(name);
    dev_init(APP_HI - 0x4000u - 0x100u, APP_HI);
    pkg_build(p);
    h_mode = mode;
    h_arg = arg;
    rc = run(fast);
    end(rc, 999);
    CHECK(rc != 0, "accepted");
    check_recovery();
    if (mode == H_FLIP_LATER) {                          /* written sectors are the package's, never the flipped */
        CHECK(!memcmp(nor + 0x4000, h_fl + 0x4000, arg - 0x4000u), "a sector below %#x not the package's", arg);
        CHECK(!memcmp(nor + arg, before + arg, 0x1000), "the sector that changed was written");
    }
    h_mode = H_OK;
    rc = run(fast);
    CHECK(rc == 0, "resume failed: %d", rc);
    check_final(0, 0);
}

/* a saved object's commit record (fm1-base storage.c) at a sector's start, on the device as it was */
static void put_save(uint32_t at)
{
    memset(nor + at, 0, 32);
    ota_wr32(nor + at, LDR_ST_MAGIC);
    ota_wr32(nor + at + 28, ldr_crc32(nor + at, 28));
    memcpy(before + at, nor + at, 32);
}

/* the resource region (a package's res.bin entry): written after the app, kept, left alone, never in the open */
static void res_cases(int fast)
{
#if LDR_NO_RES
    pkg_t s = pkg_default();                             /* (a board's loader without one: the app, the region left alone) */
    char sn[96];
    s.res_len = RES_LEN;
    s.res_base = RES_BASE;
    res_want = RES_KEPT;
    snprintf(sn, sizeof sn, "%s: res: none on this board, left alone", fast ? "fast" : "classic");
    install(sn, &s, APP_HI - 0x4000u - 0x100u, APP_HI, fast, 0, 0);
    return;
#endif
    const char *m = fast ? "fast" : "classic";
    const uint32_t same_len = APP_HI - 0x4000u - 0x100u;
    static const uint32_t bad_base[] = {0x90000u, 0x96000u, 0xD9000u, 0xE0000u, 0x97800u, 0xFFFFF000u};
    pkg_t q = pkg_default(), r;
    char nm[96];
    uint32_t i, all;
    int rc;
    q.res_len = RES_LEN;
    q.res_base = RES_BASE;
    res_want = RES_WHOLE;
    snprintf(nm, sizeof nm, "%s: res: written after the app", m);
    install(nm, &q, same_len, APP_HI, fast, 0, 0);
    CHECK(h_res_size == 0xB000u, "the region is %#x B", h_res_size);
    snprintf(nm, sizeof nm, "%s: res: the same package again", m);
    begin(nm);
    rc = run(fast);
    end(rc, 0);
    CHECK(n_erase == 0 && n_prog == 0, "%u erases, %u programs", n_erase, n_prog);
    check_final(0, 0);
    snprintf(nm, sizeof nm, "%s: res: another build's over it", m);
    begin(nm);
    r = q;
    r.res_seed = 1;
    r.res_len = RES_LEN - 0x2000u;
    pkg_build(&r);
    rc = run(fast);
    end(rc, 0);
    CHECK(res_whole(), "the region is not the new package's");
    snprintf(nm, sizeof nm, "%s: res: power cut at op k, resumed", m);
    cut_sweep(nm, &q, same_len, APP_HI, fast, 0, 0, 0);
    res_want = RES_SOME;
    snprintf(nm, sizeof nm, "%s: res: flash fails at op k, resumed", m);
    cut_sweep(nm, &q, same_len, APP_HI, fast, 0, 0, 1);
    r = q;
    r.res_flip = 1;
    snprintf(nm, sizeof nm, "%s: res: payload damaged on the way", m);
    install(nm, &r, same_len, APP_HI, fast, 0, 0);
    CHECK(!ldr_record(nor + RES_BASE, LDR_RES_MAGIC), "a record over a damaged payload");
    res_want = RES_KEPT;
    snprintf(nm, sizeof nm, "%s: res: a save in the region", m);
    begin(nm);
    dev_init(same_len, APP_HI);
    put_save(RES_BASE + 0x5000u);
    pkg_build(&q);
    rc = run(fast);
    end(rc, 0);
    check_final(0, 0);
    r = q;
    r.res_bad = 1;
    snprintf(nm, sizeof nm, "%s: res: its record's CRC wrong", m);
    install(nm, &r, same_len, APP_HI, fast, 0, 0);
    for (i = 0; i < sizeof bad_base / sizeof bad_base[0]; i++) {
        r = q;
        r.res_base = bad_base[i];
        snprintf(nm, sizeof nm, "%s: res: at %#x (not whole sectors of the data area)", m, bad_base[i]);
        install(nm, &r, same_len, APP_HI, fast, 0, 0);
    }
    r = q;
    r.res_len = 0x7E000u;
    snprintf(nm, sizeof nm, "%s: res: longer than the data area", m);
    install(nm, &r, same_len, APP_HI, fast, 0, 0);
    snprintf(nm, sizeof nm, "%s: res: host silent while it comes", m);
    begin(nm);
    dev_init(same_len, APP_HI);
    pkg_build(&q);
    rc = run(fast);
    all = h_reads;                                       /* every read of a whole install */
    begin(nm);
    dev_init(same_len, APP_HI);
    pkg_build(&q);
    h_mode = H_SILENT_AFTER;
    h_arg = all - (fast ? 8u : 50u);                     /* silent partway through the region */
    rc = run(fast);
    end(rc, 0);
    res_want = RES_SOME;
    check_final(0, 0);
    CHECK(!ldr_record(nor + RES_BASE, LDR_RES_MAGIC), "a record over a region the host stopped serving");
    res_want = RES_KEPT;
}

/* the extra regions (type 102 entries): written after the app and the resource region, kept, left alone, never in the
 * open; the first sector last, only over the rest as the package has it */
#define HAS_X0 (LDR_APP_HI < LDR_DATA_LO)              /* XDATA0's window [LDR_APP_HI, LDR_DATA_LO) is there */
#define X1_WHOLE(q) ((q).x_n < 2 || x_whole(1))
static void xres_cases(int fast)
{
    const char *m = fast ? "fast" : "classic";
    const uint32_t same_len = APP_HI - 0x4000u - 0x100u;
    static const uint32_t bad_base[] = {0x92000u, 0x96000u, 0x97000u, 0xDF000u, 0xE0000u, 0xE4000u, 0xFB000u, 0xFC000u,
                                        0xE5800u, 0xFFFFF000u};
    pkg_t q = pkg_default(), r;
    char nm[96];
    uint32_t i, all, x_reads;
    int rc;
#if LDR_NO_RES
    (void)bad_base; (void)r; (void)i; (void)all; (void)x_reads; (void)rc; (void)X1_WHOLE(q);
    q.x_n = 2;                                           /* (a board's loader without them: the app, the regions and
                                                          * the staging left alone) */
    q.x_base[0] = 0xA0000u;
    q.x_len[0] = 0x2000u;
    q.x_base[1] = 0xBB000u;                              /* (the SMK's staging, FL_OTA_LO) */
    q.x_len[1] = 0x6000u;
    res_want = RES_KEPT;
    x_want = X_KEPT;
    snprintf(nm, sizeof nm, "%s: extra: none on this board, left alone", m);
    install(nm, &q, same_len, APP_HI, fast, 0, 0);
    return;
#endif
    q.res_len = RES_LEN;                                 /* JV's: XDATA1 first, XDATA0 (the header's) last */
    q.res_base = RES_BASE;
    q.x_n = HAS_X0 ? 2 : 1;                              /* (a bigger app area takes XDATA0's window) */
    q.x_base[0] = 0xE5000u;
    q.x_len[0] = 0x9000u - 12u;
    q.x_base[1] = HAS_X0 ? LDR_APP_HI : 0u;
    q.x_len[1] = HAS_X0 ? LDR_DATA_LO - LDR_APP_HI - 4u : 0u;
    res_want = RES_WHOLE;
    x_want = X_WHOLE;
    snprintf(nm, sizeof nm, "%s: extra: written after the app and res", m);
    install(nm, &q, same_len, APP_HI, fast, 0, 0);
    snprintf(nm, sizeof nm, "%s: extra: the same package again", m);
    begin(nm);
    rc = run(fast);
    end(rc, 0);
    CHECK(n_erase == 0 && n_prog == 0, "%u erases, %u programs", n_erase, n_prog);
    check_final(0, 0);
    snprintf(nm, sizeof nm, "%s: extra: another build's over it", m);
    begin(nm);
    r = q;
    r.x_seed = 7;
    pkg_build(&r);
    rc = run(fast);
    end(rc, 0);
    CHECK(x_whole(0) && X1_WHOLE(q), "the regions are not the new package's");
    snprintf(nm, sizeof nm, "%s: extra: power cut at op k, resumed", m);
    cut_sweep(nm, &q, same_len, APP_HI, fast, 0, 0, 0);
    res_want = RES_SOME;
    x_want = X_SOME;
    snprintf(nm, sizeof nm, "%s: extra: flash fails at op k, resumed", m);
    cut_sweep(nm, &q, same_len, APP_HI, fast, 0, 0, 1);
    res_want = RES_WHOLE;
    x_want = X_BLANK;
    r = q;
    r.x_flip = 1;
    snprintf(nm, sizeof nm, "%s: extra: one damaged on the way", m);
    install(nm, &r, same_len, APP_HI, fast, 0, 0);
    CHECK(sector_erased(h_x_base[0]) && X1_WHOLE(q), "the damaged one's header written, or the other not");
    r = q;
    r.x_rec = 1;
    snprintf(nm, sizeof nm, "%s: extra: an update record lookalike in one", m);
    install(nm, &r, same_len, APP_HI, fast, 0, 0);
    CHECK(sector_erased(h_x_base[0]) && X1_WHOLE(q), "the lookalike's region's header written, or the other not");
    x_want = X_KEPT;
    r = q;
    r.x_n = 1;
    snprintf(nm, sizeof nm, "%s: extra: a save in the region", m);
    begin(nm);
    dev_init(same_len, APP_HI);
    put_save(r.x_base[0] + 0x2000u);
    pkg_build(&r);
    rc = run(fast);
    end(rc, 0);
    check_final(0, 0);
    for (i = 0; i < sizeof bad_base / sizeof bad_base[0]; i++) {
        r = q;
        r.x_n = 1;
        r.x_base[0] = bad_base[i];
        r.x_len[0] = 0x2000u;
        snprintf(nm, sizeof nm, "%s: extra: at %#x (not in its windows)", m, bad_base[i]);
        install(nm, &r, same_len, APP_HI, fast, 0, 0);
    }
    r = q;
    r.x_n = 1;
    r.x_base[0] = HAS_X0 ? LDR_APP_HI : 0xE5000u;
    r.x_len[0] = HAS_X0 ? LDR_DATA_LO - LDR_APP_HI + 0x1000u : 0xFC000u - 0xE5000u + 0x1000u;
    snprintf(nm, sizeof nm, "%s: extra: longer than its window", m);
    install(nm, &r, same_len, APP_HI, fast, 0, 0);
    x_want = X_BLANK;
    snprintf(nm, sizeof nm, "%s: extra: host silent while they come", m);
    begin(nm);
    dev_init(same_len, APP_HI);
    pkg_build(&q);
    rc = run(fast);
    all = h_reads;
    /* the extras' reads, the finish's one with them: a sector's in one read (fast) or eight (classic), each region's
     * first sector twice. With one region only (a bigger app takes XDATA0's window) the sweep's last steps reach back
     * past them: silent on the first region's first sector, nothing of the extras is written (as they were, but for
     * the finish's kill of the stock record in XDATA1); earlier, in the resource region, as res_cases' "host silent" */
    for (i = 0, x_reads = 1; i < h_xn; i++)
        x_reads += (fast ? 1u : 8u) * ((h_x_size[i] >> 12) + 1u);
    for (i = 1; i < (fast ? 14u : 120u); i += fast ? 1u : 7u) {
        begin(nm);
        dev_init(same_len, APP_HI);
        pkg_build(&q);
        h_mode = H_SILENT_AFTER;
        h_arg = all - i;                                 /* silent partway through the regions */
        rc = run(fast);
        if (i == 1u)
            end(rc, 0);
        x_want = i <= x_reads - (fast ? 1u : 8u) ? X_BLANK : X_KEPT;
        res_want = i <= x_reads ? RES_WHOLE : RES_SOME;
        check_final(0, 0);
        if (res_want == RES_SOME)
            CHECK(!ldr_record(nor + RES_BASE, LDR_RES_MAGIC), "a record over a region the host stopped serving");
    }
    res_want = RES_KEPT;
    x_want = X_KEPT;
}

int main(void)
{
    pkg_t p = pkg_default(), q;
    const uint32_t same_len = APP_HI - 0x4000u - 0x100u;
    int fast;
    printf("ldr_bounds_test: %s, FL_APP_END %#x, LDR_DATA_LO %#x, staging %#x, slot switch %d", BOARD, APP_HI,
           LDR_DATA_LO, STG_LO, SWITCH);
#ifdef LDR_CLEAR_END
    printf(", LDR_CLEAR_END %#x", (unsigned)LDR_CLEAR_END);
#endif
    printf("\n");
    for (fast = 0; fast < 2; fast++) {
        const char *m = fast ? "fast" : "classic";
        char nm[96];
        printf(" %s\n", m);
        snprintf(nm, sizeof nm, "%s: install", m);
        install(nm, &p, same_len, APP_HI, fast, 0, 0);
        snprintf(nm, sizeof nm, "%s: the same package again", m);
        begin(nm);
        {
            int rc = run(fast);                          /* on the flash the install left */
            end(rc, 0);
            CHECK(n_erase == 0 && n_prog == 0, "%u erases, %u programs", n_erase, n_prog);
            check_final(0, 0);
        }
        snprintf(nm, sizeof nm, "%s: power cut at op k, resumed", m);
        cut_sweep(nm, &p, same_len, APP_HI, fast, 0, 0, 0);
        snprintf(nm, sizeof nm, "%s: flash fails at op k, resumed", m);
        cut_sweep(nm, &p, same_len, APP_HI, fast, 0, 0, 1);

        /* damaged packages: nothing erased */
        q = pkg_default(); q.flip_fl = fast ? 2 : 1;     /* (fast: a table made from it; damage on the way below) */
        snprintf(nm, sizeof nm, "%s: flash.bin damaged (its CRC16 wrong)", m);
        refused(nm, &q, fast, H_OK, -12);
        q = pkg_default(); q.key = 0x1234;
        snprintf(nm, sizeof nm, "%s: another chip key", m);
        refused(nm, &q, fast, H_OK, -6);
        q = pkg_default(); q.bad_ufw = 1;
        snprintf(nm, sizeof nm, "%s: UFW header CRC wrong", m);
        refused(nm, &q, fast, H_OK, -2);
        q = pkg_default(); q.nent = 12;
        snprintf(nm, sizeof nm, "%s: UFW header: 12 entries", m);
        refused(nm, &q, fast, H_OK, -2);
        /* hostile UFW headers: flash.bin's offset / size */
        q = pkg_default(); q.fl_size = 0x4000;
        snprintf(nm, sizeof nm, "%s: flash.bin size 0x4000 (the boot area only)", m);
        refused(nm, &q, fast, H_OK, RC_SIZE);
        q = pkg_default(); q.fl_size = APP_HI - 0x1000u;
        snprintf(nm, sizeof nm, "%s: flash.bin size below the app's end", m);
        refused(nm, &q, fast, H_OK, RC_SIZE);
        q = pkg_default(); q.fl_size = 0x100001u;
        snprintf(nm, sizeof nm, "%s: flash.bin size 1 MiB + 1", m);
        refused(nm, &q, fast, H_OK, RC_SIZE);
        q = pkg_default(); q.fl_size = 0xFFFFFFFFu;
        snprintf(nm, sizeof nm, "%s: flash.bin size 0xFFFFFFFF", m);
        refused(nm, &q, fast, H_OK, RC_SIZE);
        q = pkg_default(); q.fl_off = 0;
        snprintf(nm, sizeof nm, "%s: flash.bin offset 0", m);
        refused(nm, &q, fast, H_OK, -3);
        q = pkg_default(); q.fl_off = 0xFFFFF000u;
        snprintf(nm, sizeof nm, "%s: flash.bin offset 0xFFFFF000 (host reads wrap)", m);
        either(nm, &q, fast);
        q = pkg_default(); q.fl_off = 0x30000400u;
        snprintf(nm, sizeof nm, "%s: flash.bin offset 0x30000400 (table at 0x400)", m);
        either(nm, &q, fast);
        q = pkg_default(); q.fl_off = 0xF0000000u - 0x4000u;
        snprintf(nm, sizeof nm, "%s: flash.bin offset: its app area at 0xF0000000", m);
        either(nm, &q, fast);
        q = pkg_default(); q.fl_size = NOR_SIZE; q.head_zero = 1; q.above_zero = 1;
        snprintf(nm, sizeof nm, "%s: valid 1 MiB flash.bin, zero head + zeros above", m);
#if LDR_LAYOUT
        refused(nm, &q, fast, H_OK, -15);                /* a board's: only its own app area's size */
#else
        install(nm, &q, same_len, APP_HI, fast, 0, 0);
#endif
        q = pkg_default(); q.fl_size = APP_HI + 0x123u;
        snprintf(nm, sizeof nm, "%s: flash.bin not whole sectors", m);
#if LDR_LAYOUT
        refused(nm, &q, fast, H_OK, -15);
#else
        install(nm, &q, same_len, APP_HI, fast, 0, 0);
#endif
#if LDR_LAYOUT
        /* another board's package, or one not laid out for this board: nothing erased */
        q = pkg_default(); q.fl_size = 0x93000u; q.new_len = 0x93000u - 0x4000u - 0x100u;
        snprintf(nm, sizeof nm, "%s: an FM-1 package (flash.bin 0x93000)", m);
        refused(nm, &q, fast, H_OK, RC_SIZE);
        q = pkg_default(); q.fl_size = APP_HI + 0x1000u;
        snprintf(nm, sizeof nm, "%s: flash.bin a sector longer than the app area", m);
        refused(nm, &q, fast, H_OK, -15);
        q = pkg_default(); q.slot = 0x8DFBCu;
        snprintf(nm, sizeof nm, "%s: app.bin in the FM-1's slot", m);
        refused(nm, &q, fast, H_OK, -16);
        q = pkg_default(); q.vm = 0x93000u;
        snprintf(nm, sizeof nm, "%s: its VM where the FM-1's would be", m);
        refused(nm, &q, fast, H_OK, -17);
        q = pkg_default(); q.vm = 0;
        snprintf(nm, sizeof nm, "%s: no VM descriptor", m);
        refused(nm, &q, fast, H_OK, -17);
#endif
        /* hostile hosts */
        snprintf(nm, sizeof nm, "%s: host answers another address", m);
        refused(nm, &p, fast, H_WRONG_ADDR, -1);
        snprintf(nm, sizeof nm, "%s: host answers another length", m);
        refused(nm, &p, fast, H_WRONG_LEN, -1);
        snprintf(nm, sizeof nm, "%s: host answers garbage", m);
        refused(nm, &p, fast, H_GARBAGE, -2);
        snprintf(nm, sizeof nm, "%s: host silent after %u reads (checking)", m, fast ? 3u : 40u);
        bad_host_then_resume(nm, &p, fast, H_SILENT_AFTER, fast ? 3u : 40u);
        snprintf(nm, sizeof nm, "%s: host silent after %u reads (writing)", m, fast ? 20u : 1400u);
        bad_host_then_resume(nm, &p, fast, H_SILENT_AFTER, fast ? 20u : 1400u);
        snprintf(nm, sizeof nm, "%s: host never says success", m);
        begin(nm);
        dev_init(same_len, APP_HI);
        pkg_build(&p);
        h_mode = H_NO_SUCCESS;
        { int rc = run(fast); end(rc, 0); }
        check_final(0, 0);
    }
    for (fast = 0; fast < 2; fast++) {
        printf(" %s: the resource region\n", fast ? "fast" : "classic");
        res_cases(fast);
    }
    for (fast = 0; fast < 2; fast++) {
        printf(" %s: the extra regions\n", fast ? "fast" : "classic");
        xres_cases(fast);
    }
    printf(" classic only\n");
    bad_host_then_resume("classic: sector 0x10000 changes after the check pass", &p, 0, H_FLIP_LATER, 0x10000);
    printf(" fast only\n");
    q = pkg_default(); q.flip_t16 = 1;
    refused("fast: table CRC16 damaged", &q, 1, H_OK, -12);
    refused("fast: host answers the table short", &p, 1, H_TBL_LEN, -7);
    q = pkg_default(); q.flip_fl = 1;
    fetch_fails("fast: sector 7 damaged on the way (table right)", &q, 0x7000);
    q = pkg_default(); q.flip_t32 = 1;
    fetch_fails("fast: table CRC-32 wrong for sector 10", &q, 0xA000);
#if SWITCH
    printf(" slot switch\n");
    {
        uint32_t down_end = APP_HI + 0x8000u, up_end = APP_HI - 0x20000u;
#ifdef LDR_CLEAR_END
        const uint32_t up_lo = APP_HI, up_hi = LDR_CLEAR_END;
#else
        const uint32_t up_lo = 0, up_hi = 0;
#endif
        for (fast = 0; fast < 2; fast++) {
            char nm[96];
            const char *m = fast ? "fast" : "classic";
            snprintf(nm, sizeof nm, "%s: down (old app ends %#x)", m, down_end);
            install(nm, &p, down_end - 0x4000u - 0x80u, down_end, fast, APP_HI, down_end);
            snprintf(nm, sizeof nm, "%s: up (old app ends %#x)", m, up_end);
            install(nm, &p, up_end - 0x4000u - 0x80u, up_end, fast, up_lo, up_hi);
            snprintf(nm, sizeof nm, "%s: down, power cut, resumed", m);
            cut_sweep(nm, &p, down_end - 0x4000u - 0x80u, down_end, fast, APP_HI, down_end, 0);
            snprintf(nm, sizeof nm, "%s: up, power cut, resumed", m);
            cut_sweep(nm, &p, up_end - 0x4000u - 0x80u, up_end, fast, up_lo, up_hi, 0);
            /* installed heads with hostile lengths (read from the device's flash, not the package) */
            snprintf(nm, sizeof nm, "%s: installed head length 0xFFFFFFFF (wraps)", m);
            install(nm, &p, 0xFFFFFFFFu, APP_HI, fast, up_lo, up_hi);
            snprintf(nm, sizeof nm, "%s: installed head ends at 0xE0000", m);
            install(nm, &p, 0xE0000u - 0x4000u, APP_HI, fast, APP_HI, 0xE0000u);
            snprintf(nm, sizeof nm, "%s: installed head ends at 0xE1000 (staging)", m);
            install(nm, &p, 0xE1000u - 0x4000u, APP_HI, fast, 0, 0);
            snprintf(nm, sizeof nm, "%s: installed head ends at 0xFF000 (key_mac)", m);
            install(nm, &p, 0xFF000u - 0x4000u, APP_HI, fast, 0, 0);
            snprintf(nm, sizeof nm, "%s: installed head ends at 0x7FFFF000", m);
            install(nm, &p, 0x7FFFF000u - 0x4000u, APP_HI, fast, 0, 0);
        }
    }
#endif
    printf("%s: %d failures, %d out-of-bounds writes\n", fails || violations ? "LDR BOUNDS TEST FAILED"
                                                                           : "ldr bounds test passed",
           fails, violations);
    return fails || violations;
}
